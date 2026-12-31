/*
 * settings.c - runtime settings block, see settings.h
 *
 * Part of EBiCS, GPL v3 or later.
 */

#include <string.h>
#include "config.h"
#include "main.h"
#include "settings.h"
#include "lishui_target.h"
#if (DISPLAY_TYPE == DISPLAY_TYPE_IONRISE)
#include "display_ionrise.h"
#endif

#ifndef ABS_CURRENT_MAX_MA
#define ABS_CURRENT_MAX_CFG 60000
#else
#define ABS_CURRENT_MAX_CFG ABS_CURRENT_MAX_MA
#endif

#ifndef OBS_ANGLE_OFFSET
#define OBS_ANGLE_OFFSET 238609294L
#endif
#ifndef INDUCTANCE
#define INDUCTANCE 2
#endif
#ifndef RESISTANCE
#define RESISTANCE 120
#endif
#ifndef FLUX_LINKAGE
#define FLUX_LINKAGE 2400
#endif
#ifndef GAMMA
#define GAMMA 13
#endif

typedef char settings_size_check[(sizeof(ebics_settings_t) == EBICS_SETTINGS_SIZE) ? 1 : -1];

// Placeholder in flash at EBICS_SETTINGS_ADDR (see the linker script). All zero = not valid, so a firmware
// installed from a desktop build always uses its config.h, even if a phone wrote a block there before.
__attribute__((section(".ebics_settings"), used))
const uint8_t ebics_settings_flash[EBICS_SETTINGS_SIZE] = {0};

ebics_settings_t RS;
volatile uint8_t ui8_settings_source = 0;

static const ebics_settings_t settings_default = {
#ifdef ION_MANUAL_PI
    .cur_gain_p = P_FACTOR_I_Q,
    .cur_gain_i = I_FACTOR_I_Q,
#endif
	.magic = EBICS_SETTINGS_MAGIC,
	.version = EBICS_SETTINGS_VERSION,
	.size = EBICS_SETTINGS_SIZE,
	.flags = 0
#ifdef THROTTLE_OVERRIDE
		| SF_THROTTLE
#endif
#ifdef LEGALFLAG
		| SF_LEGAL
#endif
#ifdef TS_MODE
		| SF_TORQUE_SENSOR
#endif
#ifdef TQONAD1
		| SF_TORQUE_ON_AD1
#endif
#ifdef DIRDET
		| SF_DIRDET
#endif
#ifdef ADC_BRAKE
		| SF_ADC_BRAKE
#endif
#if (SPEEDSOURCE == EXTERNAL)
		| SF_SPEED_EXTERNAL
#endif
#ifdef SPEED_FROM_ADC
		| SF_SPEED_FROM_WIRE
#endif
#if (R_TEMP_PULLUP)
		| SF_TEMP_FROM_WIRE
#endif
		,
	.ph_current_max = PH_CURRENT_MAX,
	.battery_current_max = BATTERYCURRENT_MAX,
	.regen_current = REGEN_CURRENT,
	.regen_current_max = REGEN_CURRENT_MAX,
	.battery_voltage_min = BATTERYVOLTAGE_MIN,
	.battery_voltage_max = BATTERYVOLTAGE_MAX,
	.voltage_ramp_mv = VOLTAGE_RAMP_MV,
	.battery_level = {BATTERY_LEVEL_1, BATTERY_LEVEL_2, BATTERY_LEVEL_3, BATTERY_LEVEL_4, BATTERY_LEVEL_5},
	.speed_limit = SPEEDLIMIT,
	.wheel_circumference = WHEEL_CIRCUMFERENCE,
	.gear_ratio = GEAR_RATIO,
	.pas_imp_per_turn = PAS_IMP_PER_TURN,
	.pulses_per_revolution = PULSES_PER_REVOLUTION,
	.pushassist_current = PUSHASSIST_CURRENT,
	.ts_coef = TS_COEF,
	.pas_timeout = PAS_TIMEOUT,
	.ramp_end = RAMP_END,
	.throttle_offset = THROTTLE_OFFSET,
	.throttle_max = THROTTLE_MAX,
	.motor_temp_threshold = MOTOR_TEMPERATURE_THRESHOLD,
	.motor_temp_max = MOTOR_TEMPERATURE_MAX,
	.frac_high = FRAC_HIGH,
	.frac_low = FRAC_LOW,
	.reverse = REVERSE,
	.speed_temp_adc = SPEED_TEMP_ADC,
	.speed_temp_threshold = SPEED_TEMP_THRESHOLD,
	.ntc_pullup_ohm = R_TEMP_PULLUP,
	.obs_inductance = INDUCTANCE,
	.obs_resistance = RESISTANCE,
	.obs_flux_linkage = FLUX_LINKAGE,
	.obs_gamma = GAMMA,
	.obs_angle_offset = (int32_t)(OBS_ANGLE_OFFSET),
	.current_ramp_ms = CURRENT_RAMP_MS,
	.fw_current_max = FW_CURRENT_MAX,
	.fw_battery_current_max = FW_BATTERY_CURRENT_MAX,
	.fw_ramp_ms = FW_RAMP_MS,
	.fw_voltage_pct = FW_VOLTAGE_PCT,
#ifdef FW_ERPM
	.fw_erpm = FW_ERPM,
#endif
	.melody_pct = MELODY_PCT,
	.assist_pct = {ASSIST_PCT_1, ASSIST_PCT_2, ASSIST_PCT_3, ASSIST_PCT_4, ASSIST_PCT_5},
	.abs_current_max_ma = ABS_CURRENT_MAX_CFG,
};

extern int16_t i16_oc_limit;

volatile int32_t i32_owner_abs_ma = ABS_CURRENT_SAFE_MA;
volatile int32_t i32_lim_phase_units = 1;
volatile int32_t i32_lim_battery_ma = ABS_CURRENT_SAFE_MA;
volatile int32_t i32_lim_abs_ma = ABS_CURRENT_SAFE_MA;

int32_t abs_current_board_max_ma(void)
{
	int32_t cal = (int32_t)(CAL_I >> 8);
	int32_t board = ABS_CURRENT_MAX_CFG;
	if (cal < 1) cal = 1;
#ifdef ION_HALL_BOARD
	// Profile ceiling of this board: 973 counts.
	if (board > 973 * cal) board = 973 * cal;
#endif
	if (board > ABS_CURRENT_MAX_CFG) board = ABS_CURRENT_MAX_CFG;
	if (board < ABS_CURRENT_MIN_MA) board = ABS_CURRENT_MIN_MA;
	return board;
}

// 0 = unset. Out of range falls back to the safe default, then to the board maximum.
int32_t abs_current_sanitize_owner(int32_t stored_ma)
{
	int32_t board = abs_current_board_max_ma();
	if (stored_ma == 0) return board;
	if (stored_ma < ABS_CURRENT_MIN_MA || stored_ma > ABS_CURRENT_MAX_MA) stored_ma = ABS_CURRENT_SAFE_MA;
	if (stored_ma > board) stored_ma = board;
	if (stored_ma < ABS_CURRENT_MIN_MA) stored_ma = ABS_CURRENT_MIN_MA;
	return stored_ma;
}

int32_t abs_current_effective_ma(int32_t stored_ma, int32_t owner_ma)
{
	int32_t v;
	if (owner_ma < ABS_CURRENT_MIN_MA) owner_ma = abs_current_sanitize_owner(owner_ma);
	if (stored_ma == 0) v = owner_ma;
	else if (stored_ma < ABS_CURRENT_MIN_MA || stored_ma > ABS_CURRENT_MAX_MA) v = ABS_CURRENT_SAFE_MA;
	else v = stored_ma;
	if (v > owner_ma) v = owner_ma;
	if (v < ABS_CURRENT_MIN_MA) v = ABS_CURRENT_MIN_MA;
	return v;
}

// Display may leave the field unset (0) or lower it. It may not raise it above the owner ceiling.
uint8_t abs_current_display_ok(int32_t stored_ma)
{
	if (stored_ma == 0) return 1;
	if (stored_ma < ABS_CURRENT_MIN_MA || stored_ma > ABS_CURRENT_MAX_MA) return 0;
	if (stored_ma > i32_owner_abs_ma) return 0;
	return 1;
}

void current_limits_apply(void)
{
	int32_t cal = (int32_t)(CAL_I >> 8);
	int32_t abs_ma, abs_phase, phase, bat, trip;
	if (cal < 1) cal = 1;
	abs_ma = abs_current_effective_ma(RS.abs_current_max_ma, i32_owner_abs_ma);
	abs_phase = abs_ma / cal;                 // floor: phase counts * mA/count never exceeds the mA ceiling
	if (abs_phase < 1) abs_phase = 1;
#ifdef ION_HALL_BOARD
	if (abs_phase > 973) abs_phase = 973;
#endif
	phase = RS.ph_current_max;
	if (phase > abs_phase) phase = abs_phase;
	if (phase < 1) phase = 1;
	bat = RS.battery_current_max;
	if (bat > abs_ma) bat = abs_ma;
	if (bat < 0) bat = 0;
	i32_lim_abs_ma = abs_ma;
	i32_lim_phase_units = phase;
	i32_lim_battery_ma = bat;

	trip = (phase * 3) / 2;
	if (trip < 500) trip = 500;
	// A low ceiling must still trip near that ceiling. The historical floor of 500 counts
	// stays when the effective phase limit is high enough for the usual 1.5x margin.
	if (trip > phase * 2) {
		trip = (phase * 3) / 2;
		if (trip < phase + 20) trip = phase + 20;
	}
#ifdef ION_HALL_BOARD
	if (trip > 989) trip = 989;
#else
	if (trip > 1950) trip = 1950;
#endif
	i16_oc_limit = (int16_t)trip;
}

uint32_t settings_crc32(const uint8_t *data, uint32_t len)
{
	uint32_t crc = 0xFFFFFFFFUL;
	while (len--) {
		crc ^= *data++;
		for (uint8_t b = 0; b < 8; b++) crc = (crc >> 1) ^ (0xEDB88320UL & (0UL - (crc & 1)));
	}
	return ~crc;
}

// RS changed in place (compiled defaults, measured observer values, clamps): the IONRISE display reads RS as the
// active block and pushes it back later; with a stale CRC the controller refused its own values (E_INVALID)
void settings_seal(void)
{
	RS.crc = settings_crc32((const uint8_t *) &RS, EBICS_SETTINGS_SIZE - 4);
}

// values that would divide by zero or make no sense: reject the whole block
static uint8_t settings_plausible(const ebics_settings_t *s)
{
	if (s->ph_current_max <= 0 || s->ph_current_max > 4000) return 0;
	if (s->cur_gain_p < 0 || s->cur_gain_p > 32767 || s->cur_gain_i < 0 || s->cur_gain_i > 32767) return 0;
	if (s->battery_current_max <= 0 || s->battery_current_max > 60000) return 0;
	if (s->regen_current < 0 || s->regen_current_max < 0) return 0;
	if (s->battery_voltage_min < 10000 || s->battery_voltage_max > 100000) return 0;
	if (s->battery_voltage_max <= s->battery_voltage_min + 1000) return 0;
	if (s->voltage_ramp_mv < 100 || s->voltage_ramp_mv * 2 >= s->battery_voltage_max - s->battery_voltage_min) return 0;
	if (s->speed_limit < 1 || s->speed_limit > 100) return 0;
	if (s->wheel_circumference < 500 || s->wheel_circumference > 3500) return 0;
	if (s->gear_ratio < 1 || s->gear_ratio > 1000) return 0;
	if (s->pas_imp_per_turn < 1 || s->pas_imp_per_turn > 64) return 0;
	if (s->pulses_per_revolution < 1 || s->pulses_per_revolution > 64) return 0;
	if (s->pas_timeout <= s->ramp_end || s->ramp_end < 1) return 0;
	if (s->throttle_max <= 0 || s->throttle_max > 4095) return 0;
	if (s->motor_temp_max <= s->motor_temp_threshold) return 0;
	if (s->reverse != 1 && s->reverse != -1) return 0;
	if ((s->flags & (SF_SPEED_FROM_WIRE | SF_TEMP_FROM_WIRE)) && s->speed_temp_adc != 5 && s->speed_temp_adc != 6) return 0;
	if ((s->flags & SF_TEMP_FROM_WIRE) && s->ntc_pullup_ohm < 1) return 0;
	if (s->obs_gamma < 0 || s->obs_gamma > 30) return 0;
	if (s->current_ramp_ms < 0 || s->current_ramp_ms > 10000) return 0;
	// field weakening: 0 everywhere in blocks written before it existed (= off, defaults)
	if (s->fw_current_max < 0 || s->fw_current_max > 4000 || s->fw_battery_current_max < 0) return 0;
	if (s->fw_ramp_ms < 0 || s->fw_ramp_ms > 10000) return 0;
	if (s->fw_erpm > 60000) return 0;
	if (s->fw_voltage_pct != 0 && (s->fw_voltage_pct < 50 || s->fw_voltage_pct > 98)) return 0;
	if (s->melody_pct < 0 || s->melody_pct > 100) return 0;
	return 1;
}

// the whole boot check: magic, version, size, CRC, plausible values
uint8_t settings_check(const ebics_settings_t *f)
{
	return f->magic == EBICS_SETTINGS_MAGIC && f->version == EBICS_SETTINGS_VERSION && f->size == EBICS_SETTINGS_SIZE &&
			f->crc == settings_crc32((const uint8_t *) f, EBICS_SETTINGS_SIZE - 4) && settings_plausible(f);
}

void settings_load(void)
{
	const ebics_settings_t *f = (const ebics_settings_t *) EBICS_SETTINGS_ADDR;
	RS = settings_default;
	ui8_settings_source = 0;
	// Owner ceiling comes from the flashed block or config.h, never from a later display hand-off.
	{
		const ebics_settings_t *flash = (const ebics_settings_t *) EBICS_SETTINGS_ADDR;
		int32_t owner_stored = settings_default.abs_current_max_ma;
		if (flash->magic == EBICS_SETTINGS_MAGIC && settings_check(flash))
			owner_stored = flash->abs_current_max_ma;
		i32_owner_abs_ma = abs_current_sanitize_owner(owner_stored);
	}
#if (DISPLAY_TYPE == DISPLAY_TYPE_IONRISE)
	// a block the IONRISE display handed over through a software reset (RAM kept): used once, a power cycle
	// falls back to the flash block (the display pushes its profile again)
	if (ion_handoff.magic == ION_HANDOFF_MAGIC) {
		ion_handoff.magic = 0;
		if (ion_handoff.crc == settings_crc32(ion_handoff.block, EBICS_SETTINGS_SIZE) &&
				settings_check((const ebics_settings_t *) ion_handoff.block)) {
			memcpy(&RS, ion_handoff.block, sizeof(RS));
			ui8_settings_source = 3;
			if (RS.abs_current_max_ma != 0 && !abs_current_display_ok(RS.abs_current_max_ma))
				RS.abs_current_max_ma = i32_owner_abs_ma;
			current_limits_apply();
			return;
		}
	}
#endif
	if (f->magic != EBICS_SETTINGS_MAGIC) return;   // no block (erased flash or desktop build)
	if (settings_check(f)) {
		memcpy(&RS, f, sizeof(RS));
		ui8_settings_source = 1;
	}
	else ui8_settings_source = 2;
	if (RS.abs_current_max_ma != 0 &&
			(RS.abs_current_max_ma < ABS_CURRENT_MIN_MA || RS.abs_current_max_ma > ABS_CURRENT_MAX_MA))
		RS.abs_current_max_ma = ABS_CURRENT_SAFE_MA;
	current_limits_apply();
}

// assist level of the display (1..5, higher = level 5) -> 0..255 share of the phase current (RS.assist_pct).
// 0 % = the old 20 % steps (a settings block of an older app has 0 there), more than 100 % = 100 %.
uint8_t assist_from_level(uint8_t ui8_level)
{
	uint32_t p;
	if (!ui8_level) return 0;
	if (ui8_level > 5) ui8_level = 5;
	p = RS.assist_pct[ui8_level - 1];
	if (!p) p = ui8_level * 20U;
	if (p > 100) p = 100;
	return (uint8_t) ((p * 255U) / 100U);
}
