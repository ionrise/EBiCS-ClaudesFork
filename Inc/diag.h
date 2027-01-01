/*
 * diag.h - diagnostics of the Lishui firmware, read over SWD (setup_app/diag_dump.py, the setup apps):
 *
 *   diag_log    the last 16 events (faults, limits, resets) with time and a value, plus a counter per event.
 *               In .noinit: survives watchdog and software resets, cleared at a power-up.
 *   diag_max    extremes of this power-up: battery current, regen current, phase current, voltage, temperatures,
 *               speed.
 *   ui16_stack_used   deepest stack use seen (bytes): the free RAM below the stack is painted at start up.
 *   scope       256 samples of i_q, i_d, u_q and the rotor angle from the FOC interrupt, frozen 3/4 of the
 *               buffer after a trigger (overcurrent, stall, throttle fault, sensorless sync lost, or SWD).
 *               Armed at power-up, so the first fault of a ride is captured.
 *               Hybrid: channel 3 holds mode [13:12], Hall [10:8], weight/2 [7:0]; default decimation 8.
 *
 * This file is part of EBiCS, GPL v3 or later.
 */
#ifndef DIAG_H_
#define DIAG_H_

#include <stdint.h>
#include "lishui_target.h"

enum {
	DIAG_EV_POWER_ON = 1,     // value: 0
	DIAG_EV_RESET,            // value: 1 watchdog, 2 software reset (settings hand-off, setup app)
	DIAG_EV_OVERCURRENT,      // value: trips since power-up
	DIAG_EV_STALL,            // value: current setpoint (internal units)
	DIAG_EV_UNDERVOLTAGE,     // value: battery voltage 0.1 V
	DIAG_EV_THROTTLE,         // value: throttle ADC reading
	DIAG_EV_MOTOR_TEMP,       // value: deg C (motor derating started)
	DIAG_EV_CTRL_TEMP,        // value: deg C (controller derating started)
	DIAG_EV_PHASE,            // value: phase test bits (startup melody)
	DIAG_EV_SENSORLESS_LOST,  // value: speed 0.01 km/h
	DIAG_EV_COUNT
};

// ui8_limit_flags (main.c): what reduces the motor current right now (IONRISE status bits in the telemetry)
#define LIM_SPEED   0x01      // legal mode speed limit
#define LIM_TEMP    0x02      // motor or controller temperature
#define LIM_VOLTAGE 0x04      // battery near the cutoff voltage
#define LIM_STALL   0x08      // stall protection (motor does not turn)

#define DIAG_LOG_LEN 16
#define DIAG_MAGIC   0x44494147UL   // "DIAG"

typedef struct {
	uint32_t ms;              // HAL_GetTick() at the event
	uint8_t code;             // DIAG_EV_*
	uint8_t boot;             // boot number (low 8 bits): which run the event belongs to
	int16_t value;
} diag_event_t;

typedef struct {
	uint32_t magic;
	uint16_t boot;            // resets since the last power-up
	uint8_t head;             // next entry to write
	uint8_t n;                // entries in use (up to DIAG_LOG_LEN)
	uint16_t count[DIAG_EV_COUNT];
	diag_event_t ev[DIAG_LOG_LEN];
} diag_log_t;

typedef struct {
	int32_t batt_ma_max;      // highest battery current (mA)
	int32_t batt_ma_regen;    // highest regen current (mA, negative)
	int32_t iq_max;           // highest |i_q| (internal units)
	uint32_t mv_min;          // lowest battery voltage (mV), while the motor runs or not
	uint32_t mv_max;
	int16_t motor_temp_max;   // deg C, -128 = no sensor
	int16_t ctrl_temp_max;
	uint16_t speed_max;       // 0.01 km/h
	uint16_t stack_used;      // = ui16_stack_used
} diag_max_t;

#define SCOPE_N 256           // power of 2
enum { SCOPE_OFF, SCOPE_ARMED, SCOPE_TRIGGERED, SCOPE_DONE };

extern diag_log_t diag_log;
extern diag_max_t diag_max;
#if ION_DIAG_POLL
extern volatile uint16_t ui16_stack_used;
#endif
#if ION_SCOPE
extern int16_t i16_scope[SCOPE_N][4];
extern volatile uint8_t ui8_scope_cmd;    // SWD: 1 = arm, 2 = trigger now, 3 = stop
extern volatile uint8_t ui8_scope_state;  // SCOPE_*
extern volatile uint8_t ui8_scope_decim;  // SWD: sample every n-th FOC cycle (1 = 16 ms for the buffer, 16 = 0.26 s)
extern volatile uint8_t ui8_scope_cause;  // DIAG_EV_* of the trigger, 0xFF = SWD
extern volatile uint16_t ui16_scope_pos;  // oldest sample when done; the trigger is SCOPE_N / 4 after it
#endif

void diag_init(uint8_t reset_cause);      // 0 power-up / pin reset, 1 watchdog, 2 software reset
void diag_event(uint8_t code, int16_t value);
void diag_poll(void);                     // main loop: scope commands, stack check (1 s)
#if ION_DIAG_POLL
void diag_stack_paint(void);              // first thing in main()
#else
static inline void diag_stack_paint(void) {}
#endif
#if ION_SCOPE
void scope_sample(int16_t a, int16_t b, int16_t c, int16_t d);   // FOC interrupt
void scope_trigger(uint8_t cause);
#else
static inline void scope_sample(int16_t a, int16_t b, int16_t c, int16_t d)
{
	(void) a; (void) b; (void) c; (void) d;
}
static inline void scope_trigger(uint8_t cause) { (void) cause; }
#endif

#endif /* DIAG_H_ */
