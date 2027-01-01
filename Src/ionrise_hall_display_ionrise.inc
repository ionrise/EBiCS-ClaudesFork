/*
 * display_ionrise.c - IONRISE display protocol (iondisp), EBiCS Lishui port. See display_ionrise.h and
 * ionrise/IONRISE_PROTOCOL.md (section 9.1). The protocol logic is in ionrise/ionctrl.c; here are its hooks.
 *
 * Settings: the display owns the profile. It reads / writes a RAM copy of the 256 byte block (staging);
 * APPLY checks it with the boot check of settings.c, then LIVE copies it into RS, REBOOT hands it over in RAM
 * through a software reset. There is no PERSIST: no free flash page on the 32 KB chip.
 *
 * This file is part of EBiCS, GPL v3 or later.
 */

#include "config.h"
#include "main.h"
#include "stm32f1xx_hal.h"

#if (DISPLAY_TYPE == DISPLAY_TYPE_IONRISE)

#include <string.h>
#include "FOC.h"
#include "settings.h"
#include "ionctrl.h"
#include "display_ionrise.h"
#include "diag.h"
// the shared protocol code (ionrise/, also used by iondisp and the KT firmware) is compiled here, so only
// the IONRISE build contains it (the other display builds keep the RAM of its buffers)
#include "ionproto.c"
#include "ionctrl.c"

extern UART_HandleTypeDef huart1;
extern MotorState_t MS;
extern volatile uint8_t drive_fault;
extern MotorParams_t MP;
extern uint8_t brake_flag;
extern volatile uint8_t ui8_Push_Assist_flag;
extern uint32_t uint32_SPEEDx100_cumulated;
extern uint32_t uint32_PAS_counter;
extern uint32_t uint32_PAS;
extern uint32_t uint32_torque_cumulated;
extern uint16_t uint16_mapped_throttle;
extern volatile uint8_t ui8_motor_temp_sensor_ok;
extern volatile uint8_t ui8_overcurrent;
extern volatile uint8_t ui8_setup_cmd;
extern volatile uint8_t ui8_phase_fault;
extern volatile uint8_t ui8_setup_state, ui8_setup_progress;
#ifdef SENSORLESS
extern volatile uint8_t ui8_pid_state, ui8_pid_progress;
#endif
static uint8_t ui8_last_action;      // ION_ACT_* started last: its result goes into telemetry byte 21
extern volatile uint8_t ui8_throttle_fault;
extern volatile uint8_t ui8_limit_flags;
extern volatile uint8_t ui8_stall_limited;
extern volatile int32_t i32_fw_id;

ION_t ION;
ion_handoff_t ion_handoff __attribute__((section(".noinit")));

static uint8_t rx_ring[ION_RX_BUFF];
static uint8_t rx_tail;
// word aligned: settings_check() reads it as ebics_settings_t; byte aligned, LTO merged two int32 reads into one
// LDRD, which faults on an unaligned address on the Cortex-M3 (HardFault at every push of the display -> watchdog reset)
static uint8_t staging[EBICS_SETTINGS_SIZE] __attribute__((aligned(4)));

const ionc_info_t ionc_info = {
	ION_FW_EBICS_LISHUI, 0, ION_HALL_VERSION, ION_LAYOUT_EBICS_V1, 1, EBICS_SETTINGS_SIZE,
	ION_CAP_LIVE_APPLY | ION_CAP_HANDOFF | ION_CAP_LEARN_STOP | ION_CAP_FIELD_WEAK
#ifdef SENSORLESS
	| ION_CAP_SENSORLESS | ION_CAP_MOTOR_DETECT
#else
	| ION_CAP_HALL_DETECT                                  // no halls to detect in the sensorless build
#endif
	, (uint8_t *) &RS, staging
};

void ionc_port_send(const uint8_t *frame, uint8_t len)
{
	HAL_UART_Transmit_DMA(&huart1, (uint8_t *) frame, len);   // the frame buffer stays until the next request
}

uint32_t ionc_port_random(void)
{
	return SysTick->VAL ^ (TIM1->CNT << 16) ^ MS.i_q ^ (MS.Voltage << 8);
}

uint8_t ionc_port_source(void)
{
	return ui8_settings_source;   // 0 config.h, 1 flash block, 2 flash block rejected, 3 handed over by the display
}

uint8_t ionc_port_motor_stopped(void)
{
	extern volatile uint16_t adcData[9];
	extern uint16_t ui16_throttle_offset;
	return !MS.i_q_setpoint && !uint16_mapped_throttle && adcData[1] <= ui16_throttle_offset+20 &&
	       !READ_BIT(TIM1->BDTR, TIM_BDTR_MOE) && (uint32_SPEEDx100_cumulated >> SPEEDFILTER) < 100;
}

void ionc_port_control(const uint8_t *req)
{
	uint16_t limit = ion_get16(req + ION_TQ_SPEED_LIMIT);
	extern volatile uint16_t adcData[9];
    extern uint16_t ui16_throttle_offset;
    /* A settings save stops telemetry for more than 500 ms, so the link timeout sets ION.stop.
     * The display keeps sending the selected assist level. Waiting for assist 0 left the motor off.
     * Resume only with the throttle released. */
    if (!uint16_mapped_throttle && adcData[1]<=ui16_throttle_offset+20) ION.stop=0;
	MS.assist_level = ION.stop ? 0 : req[ION_TQ_ASSIST];       // 0..255, same path as KM5S
	ION.walk = !ION.stop && (req[ION_TQ_FLAGS] & ION_CF_WALK) ? 1 : 0;
	ui8_Push_Assist_flag = ION.walk;
	ION.walk_x10 = req[ION_TQ_WALK_SPEED];
	HAL_GPIO_WritePin(LIGHT_GPIO_Port, LIGHT_Pin, (req[ION_TQ_FLAGS] & ION_CF_LIGHT) ? GPIO_PIN_SET : GPIO_PIN_RESET);
	if (!limit) limit = RS.speed_limit;
	MP.speedLimit = limit > 255 ? 255 : limit;
	ION.power_pct = req[ION_TQ_POWER_PCT] > 100 ? 100 : req[ION_TQ_POWER_PCT];
}

static void stop_learning(void) {
    if(ui8_setup_cmd || ui8_setup_state==1 || ui8_setup_state==2) {
        CLEAR_BIT(TIM1->BDTR,TIM_BDTR_MOE);
        ui8_setup_cmd=0;
        ui8_setup_state=4;
        if(!drive_fault) drive_fault=4;
    }
}
void ionc_port_link_lost(void)
{
    stop_learning();
    ION.stop=1;
	MS.assist_level = 0;
	ION.walk = 0;
	ui8_Push_Assist_flag = 0;
}

// the TELEMETRY answer as it is on the wire (little endian like the Cortex-M3: filled in place, no packing code)
typedef struct __attribute__((packed)) {
	uint16_t speed, voltage;
	int16_t batt_current, phase_current;
	int8_t motor_temp, ctrl_temp;
	uint8_t cadence, throttle;
	uint16_t torque;
	uint8_t assist, duty;
	uint16_t status, errors;
	uint8_t code, reserved;
} ion_tr_t;
typedef char ion_tr_size_check[(sizeof(ion_tr_t) == ION_TR_LEN) ? 1 : -1];

void ionc_port_telemetry(uint8_t *r)
{
	ion_tr_t *t = (ion_tr_t *) r;
	uint32_t v = uint32_SPEEDx100_cumulated >> SPEEDFILTER;
	uint32_t pas = uint32_PAS_counter < RS.pas_timeout;
	uint32_t mv = MS.Voltage * CAL_V;
	uint32_t st = 0, er = 0;
	t->speed = v > 65534 ? 65534 : v;
	t->voltage = mv / 10;
	//PWM off (coasting, overcurrent trip): the current controllers don't run and keep their last values, the display
	//showed the power and current from before the trip until the next throttle
	if (READ_BIT(TIM1->BDTR, TIM_BDTR_MOE)) {
		t->batt_current = MS.Battery_Current / 100;
		t->phase_current = (MS.i_q * (int32_t) (CAL_I >> 8)) / 100;
	} else {
		t->batt_current = 0;
		t->phase_current = 0;
	}
	t->motor_temp = ui8_motor_temp_sensor_ok ? MS.Temperature : -128;
	t->ctrl_temp = MS.int_Temperature > 127 ? 127 : MS.int_Temperature < -127 ? -127 : MS.int_Temperature;
	v = pas ? 491400UL / (uint32_PAS * RS.pas_imp_per_turn + 1) : 0;  // 8190 ticks/s x 60 / (period x pulses)
	t->cadence = v > 254 ? 254 : v;
	t->throttle = RS_FLAG(SF_THROTTLE) ? (uint16_mapped_throttle * 100) / RS.ph_current_max : 255;
	t->torque = RS_FLAG(SF_TORQUE_SENSOR) ? (uint16_t) uint32_torque_cumulated : 0xFFFF;
	t->assist = MS.assist_level;
	t->duty = (MS.u_abs * 100) / _U_MAX;
	// action progress / result (ION_TR_PROGRESS)
	t->reserved = ION_PROG_NONE;
	if (ui8_last_action == ION_ACT_HALL_DETECT) {
		if (ui8_setup_state == 1 || ui8_setup_state == 2) { st |= ION_ST_BUSY; t->reserved = ui8_setup_progress > 100 ? 100 : ui8_setup_progress; }
		else if (ui8_setup_state == 3) t->reserved = ION_PROG_OK;
		else if (ui8_setup_state == 4) t->reserved = ION_PROG_FAILED;
	}
#ifdef SENSORLESS
	if (ui8_last_action == ION_ACT_MOTOR_DETECT) {
		if (ui8_pid_state >= 1 && ui8_pid_state <= 3) { st |= ION_ST_BUSY; t->reserved = ui8_pid_progress; }
		else if (ui8_pid_state == 4) t->reserved = ION_PROG_OK;
		else if (ui8_pid_state == 5) t->reserved = ION_PROG_FAILED;
	}
#endif

	if (READ_BIT(TIM1->BDTR, TIM_BDTR_MOE)) st |= ION_ST_MOTOR_ON;
	if (brake_flag) st |= ION_ST_BRAKE;
	if (uint16_mapped_throttle) st |= ION_ST_THROTTLE;
	if (pas) st |= ION_ST_PAS;
	if (ION.walk) st |= ION_ST_WALK;
	if (i32_fw_id) st |= ION_ST_FIELD_WEAK;
	if (ionc_linked()) st |= ION_ST_LINKED;
	if (ui8_settings_source == 3) st |= ION_ST_DISPLAY_SET;
#ifdef SENSORLESS
	st |= ION_ST_SENSORLESS;
#endif
	if (ui8_setup_cmd) st |= ION_ST_BUSY;
	if (ui8_limit_flags & LIM_SPEED) st |= ION_ST_SPEED_LIMIT;
	if (ui8_limit_flags & LIM_TEMP) st |= ION_ST_TEMP_DERATE;
	if (ui8_limit_flags & LIM_VOLTAGE) st |= ION_ST_LOW_VOLTAGE;
	if (ui8_limit_flags & LIM_STALL) st |= ION_ST_CURRENT_LIMIT;
	t->status = st;

	if (ui8_overcurrent) er |= ION_ER_OVERCURRENT;
	if (mv < (uint32_t) RS.battery_voltage_min) er |= ION_ER_UNDERVOLTAGE;
	if (ui8_motor_temp_sensor_ok && MS.Temperature >= RS.motor_temp_max) er |= ION_ER_MOTOR_TEMP;
	if (MS.int_Temperature > CONTROLLER_TEMPERATURE_MAX) er |= ION_ER_CTRL_TEMP;
	if (ui8_phase_fault) er |= ION_ER_PHASE;
	if (ui8_settings_source == 2) er |= ION_ER_SETTINGS;
	if (ui8_throttle_fault || drive_fault == 2) er |= ION_ER_THROTTLE;
	if (drive_fault==5) er |= ION_ER_LEARN_STOP;
    else if (ui8_stall_limited || drive_fault) er |= ION_ER_STALL;
	t->errors = er;
	t->code = ui8_overcurrent ? 0x21 : ui8_phase_fault ? 0x23 : ui8_throttle_fault ? 0x22 : 0;
}

uint8_t ionc_port_apply(uint8_t mode)
{
	if (drive_fault) return ION_E_BUSY;
	if(ui8_setup_state==1 || ui8_setup_state==2 || ui8_overcurrent) return ION_E_BUSY;
    if (mode & ION_APPLY_PERSIST) return ION_E_UNSUPPORTED;    // no free flash page
	if (!settings_check((const ebics_settings_t *) staging)) return ION_E_INVALID;
	// Display may lower the absolute max current, or leave it unset (0). It may not raise it.
	if (!abs_current_display_ok(((const ebics_settings_t *) staging)->abs_current_max_ma,
			((const ebics_settings_t *) staging)->ph_current_max)) return ION_E_RANGE;
	// Board ceilings, including display profiles and RAM handoff.
    ebics_settings_t *test = (ebics_settings_t *) staging;
    if (test->ph_current_max > ION_PHASE_MAX) test->ph_current_max=ION_PHASE_MAX;
    if(test->fw_current_max>315) test->fw_current_max=315;
    if(test->fw_battery_current_max>10000) test->fw_battery_current_max=10000;
    if(!test->fw_erpm) test->fw_erpm=10800;
    if(test->fw_erpm>30000) test->fw_erpm=30000;
    int16_t trip = current_trip(test);
    test->crc = settings_crc32(staging, EBICS_SETTINGS_SIZE - 4);
    if (mode & ION_APPLY_LIVE) {
		__disable_irq();
		memcpy(&RS, staging, EBICS_SETTINGS_SIZE);
		i16_oc_limit = trip;
		ui8_settings_source = 3;
		__enable_irq();
	}
	if (mode & ION_APPLY_REBOOT) {
		memcpy(ion_handoff.block, staging, EBICS_SETTINGS_SIZE);
		ion_handoff.crc = settings_crc32(staging, EBICS_SETTINGS_SIZE);
		ion_handoff.magic = ION_HANDOFF_MAGIC;
		ION.reset = 1;
	}
	return ION_OK;
}

uint8_t ionc_port_action(uint8_t action, const uint8_t *arg)
{
	(void) arg;
	if (drive_fault) return ION_E_BUSY;
	if(action==ION_ACT_MOTOR_STOP) {
        ionc_port_link_lost();
        if (drive_fault==4 && !ui8_overcurrent) drive_fault=5;
        return ION_OK;
    }
    if(ui8_setup_state==1 || ui8_setup_state==2 || ui8_overcurrent) return ION_E_BUSY;
    switch (action) {
	case ION_ACT_REBOOT:
		if (!ionc_port_motor_stopped()) return ION_E_BUSY;
		ION.reset = 1;
		return ION_OK;
	case ION_ACT_HALL_DETECT:
		if (!ionc_port_motor_stopped() || ui8_setup_cmd) return ION_E_BUSY;
		ui8_setup_cmd = 1;                                  // hall + KV autodetect of the main loop
		ui8_last_action = ION_ACT_HALL_DETECT;
		return ION_OK;
#ifdef SENSORLESS
	case ION_ACT_MOTOR_DETECT:
		if (!ionc_port_motor_stopped() || ui8_setup_cmd || (ui8_pid_state >= 1 && ui8_pid_state <= 3)) return ION_E_BUSY;
		ui8_setup_cmd = 2;                                  // pid_measure() of the main loop
		ui8_last_action = ION_ACT_MOTOR_DETECT;
		return ION_OK;
#endif
	case ION_ACT_CLEAR_ERRORS:
		return ION_E_UNSUPPORTED;

	}
	return ION_E_RANGE;
}

// at start up, and again after a UART error (noise on the line): then only the receiver restarts, the session
// with the display stays
extern volatile uint8_t ui8_uart_error;

void Ionrise_Init(void)
{
	static uint8_t started;
	if (!started) {
		started = 1;
		ION.power_pct = 100;
		ION.walk = ION.stop = ION.reset = 0;
		MS.assist_level = 0;
		ionc_init();
	}
	rx_tail = 0;
	if (HAL_UART_Receive_DMA(&huart1, rx_ring, ION_RX_BUFF) != HAL_OK) ui8_uart_error = 1;   // retry, never hang
}

void Ionrise_Service(void)
{
	uint8_t head = (uint8_t) (ION_RX_BUFF - DMA1_Channel5->CNDTR) & (ION_RX_BUFF - 1);
	while (rx_tail != head) {
		ionc_rx_byte(rx_ring[rx_tail]);
		rx_tail = (rx_tail + 1) & (ION_RX_BUFF - 1);
		ionc_service((uint16_t) HAL_GetTick());              // a complete frame is answered at once
	}
	ionc_service((uint16_t) HAL_GetTick());                  // link supervision
	if (ION.reset && huart1.gState == HAL_UART_STATE_READY && ionc_port_motor_stopped()) NVIC_SystemReset();   // the answer is out
}

#endif
