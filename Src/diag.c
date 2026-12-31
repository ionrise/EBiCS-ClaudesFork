#include "lishui_target.h"
/*
 * diag.c - fault log, extremes, stack use and a scope buffer (see Inc/diag.h).
 *
 * Everything is plain RAM, read and controlled over SWD. The variables are marked "used" so that the
 * link time optimisation keeps them even where nothing in the firmware reads them.
 *
 * This file is part of EBiCS, GPL v3 or later.
 */
#include "diag.h"
#include "config.h"
#include "stm32f1xx_hal.h"

__attribute__((used, section(".noinit"))) diag_log_t diag_log;
__attribute__((used)) diag_max_t diag_max;
#if ION_DIAG_POLL
__attribute__((used)) volatile uint16_t ui16_stack_used = 0;
#endif
#if ION_SCOPE
#ifdef ION_HALL_BOARD
__attribute__((used,section(".noinit"))) int16_t i16_scope[SCOPE_N][4];
#else
__attribute__((used)) int16_t i16_scope[SCOPE_N][4];
#endif
__attribute__((used)) volatile uint8_t ui8_scope_cmd = 0;
__attribute__((used)) volatile uint8_t ui8_scope_state = SCOPE_OFF;
#if !defined(SENSORLESS) && !defined(NO_HYBRID)
#define SCOPE_DECIM 8   // 256 samples at 15779 / 8 Hz: 130 ms
#else
#define SCOPE_DECIM 1
#endif
__attribute__((used)) volatile uint8_t ui8_scope_decim = SCOPE_DECIM;
__attribute__((used)) volatile uint8_t ui8_scope_cause = 0;
#ifdef ION_HALL_BOARD
__attribute__((used,section(".noinit"))) volatile uint16_t ui16_scope_pos;
#else
__attribute__((used)) volatile uint16_t ui16_scope_pos = 0;
#endif

static uint16_t ui16_scope_post;          // samples still to take after the trigger
static uint8_t ui8_scope_div;
#endif

#if ION_DIAG_POLL
#define STACK_FILL 0x5A5A5A5AUL
extern uint32_t _end;                     // linker: start of the heap / stack area
extern uint32_t _estack;                  // linker: end of RAM
#endif

void diag_init(uint8_t reset_cause)
{
	if (diag_log.magic != DIAG_MAGIC || !reset_cause) {        // power-up: start a new log
		uint8_t *p = (uint8_t *) &diag_log;
		for (unsigned i = 0; i < sizeof diag_log; i++) p[i] = 0;
		diag_log.magic = DIAG_MAGIC;
		diag_event(DIAG_EV_POWER_ON, 0);
	}
	else {
		diag_log.boot++;
		diag_event(DIAG_EV_RESET, reset_cause);
	}
	diag_max.mv_min = 0xFFFFFFFFUL;
	diag_max.motor_temp_max = -128;
	diag_max.ctrl_temp_max = -128;
#if ION_SCOPE
#ifdef ION_HALL_BOARD
	// Keep the unsynchronised ring and its write cursor through watchdog resets.
	// Do not label it as a triggered trace with a fictitious trigger at index 64.
	if (reset_cause == 1) ui8_scope_state = SCOPE_OFF;
	else { ui16_scope_pos = 0; ui8_scope_state = SCOPE_ARMED; }
#else
	ui8_scope_state = SCOPE_ARMED;                             // the first fault of the ride is captured
#endif
#endif
}

void diag_event(uint8_t code, int16_t value)
{
	if (code >= DIAG_EV_COUNT) return;
	__disable_irq();
	diag_event_t *e = &diag_log.ev[diag_log.head];
	e->ms = HAL_GetTick();
	e->code = code;
	e->boot = (uint8_t) diag_log.boot;
	e->value = value;
	diag_log.head = (uint8_t) ((diag_log.head + 1) % DIAG_LOG_LEN);
	if (diag_log.n < DIAG_LOG_LEN) diag_log.n++;
	if (diag_log.count[code] < 0xFFFF) diag_log.count[code]++;
	__enable_irq();
}

#if ION_DIAG_POLL
// fill the free RAM between the heap start and the current stack with a pattern; diag_poll() looks how far
// down the stack has overwritten it
void diag_stack_paint(void)
{
	uint32_t *p = &_end, *sp = (uint32_t *) __get_MSP() - 16;
	while (p < sp) *p++ = STACK_FILL;
}

static void stack_check(void)
{
	uint32_t *p = &_end;
	while (p < &_estack && *p == STACK_FILL) p++;
	uint32_t used = (uint32_t) ((uint8_t *) &_estack - (uint8_t *) p);
	if (used > ui16_stack_used) ui16_stack_used = (uint16_t) used;
	diag_max.stack_used = ui16_stack_used;
}
#endif

#if ION_SCOPE
void scope_trigger(uint8_t cause)
{
	if (ui8_scope_state != SCOPE_ARMED) return;
	ui8_scope_cause = cause;
	ui16_scope_post = SCOPE_N - SCOPE_N / 4;
	ui8_scope_state = SCOPE_TRIGGERED;
}

void scope_sample(int16_t a, int16_t b, int16_t c, int16_t d)
{
	if (ui8_scope_state != SCOPE_ARMED && ui8_scope_state != SCOPE_TRIGGERED) return;
	if (++ui8_scope_div < ui8_scope_decim) return;
	ui8_scope_div = 0;
	int16_t *s = i16_scope[ui16_scope_pos];
	s[0] = a; s[1] = b; s[2] = c; s[3] = d;
	ui16_scope_pos = (ui16_scope_pos + 1) & (SCOPE_N - 1);
	if (ui8_scope_state == SCOPE_TRIGGERED && !--ui16_scope_post) ui8_scope_state = SCOPE_DONE;
}
#endif

void diag_poll(void)
{
#if ION_SCOPE
	uint8_t cmd = ui8_scope_cmd;
	if (cmd) {
		ui8_scope_cmd = 0;
		if (cmd == 1) { ui8_scope_state = SCOPE_OFF; ui16_scope_pos = 0; ui8_scope_cause = 0; ui8_scope_state = SCOPE_ARMED; }
		else if (cmd == 2) scope_trigger(0xFF);
		else if (cmd == 3) ui8_scope_state = SCOPE_OFF;
	}
#endif
#if ION_DIAG_POLL
	static uint32_t ui32_last_check;
	if (HAL_GetTick() - ui32_last_check >= 1000) {
		ui32_last_check = HAL_GetTick();
		stack_check();
	}
#endif
}
