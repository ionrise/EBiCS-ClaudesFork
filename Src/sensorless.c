/*
 * sensorless.c
 *
 * Sensorless rotor angle estimation, ported from the EBiCS Sensorless_VESC branch.
 * - flux observer (fixed point, from observer_update() of the branch)
 * - open loop start: the voltage vector is rotated until the observer can take over
 * - electrical speed from the observer angle, fed into the existing speed variables so
 *   display speed, speed limit and standstill detection keep working without hall sensors
 *
 * This file is part of EBiCS, GPL v3 or later.
 */

#include "config.h"
#include "main.h"
#include "stm32f1xx_hal.h"
#include <arm_math.h>
#include "FOC.h"

#include "sensorless.h"

#if defined(SENSORLESS) || defined(HYBRID)

// voltage scaling for the observer: phase volts = u * Vbat / 3511 (svpwm gain), Vbat = adc * CAL_V mV,
// observer units mV<<8 per count of u*adc>>11 -> CAL_V * 256 * 2048 / 3511 = CAL_V * 149.3 (25 mV -> 3733).
// The branch used 15<<8 = 3840: 2.9 % too much voltage, the angle error at low speed / high current doubled.
#ifndef OBS_CAL_V
#define OBS_CAL_V ((long long)CAL_V * 1493 / 10)
#endif
// angle correction for the current filter delay
#ifndef FILTER_DELAY
#define FILTER_DELAY (59652323L<<4)
#endif
// total angle offset between observer and rotor (branch: atan offset 1550960412 + SPEC_ANGLE -1312351118)
#ifndef OBS_ANGLE_OFFSET
#define OBS_ANGLE_OFFSET 238609294L
#endif
#define STARTUP_ACCEL    671         // open loop: angle step increase per FOC cycle (frequency ramp)
#define STARTUP_CYCLES   4000        // FOC cycles of the frequency ramp = earliest hand-over to the observer
#define STARTUP_STEP     (STARTUP_ACCEL * STARTUP_CYCLES)  // open loop angle step per FOC cycle after the ramp (9.9 Hz el)
#define STARTUP_RAMP     1000        // FOC cycles to ramp the open loop current up
// Direction safety. The observer can lock onto a wrong angle at low speed (R / flux of the settings not matching the
// motor: the R*i error looks like a back-EMF): the current vector then turns backwards and drags the rotor with it,
// for ever (simulation: tools/sensorless_dir_sim.py). Three things keep the motor from ever running backwards:
// 1. hand-over only when the observer has followed the open loop field (or the rotor already turns forwards faster)
// 2. closed loop: if the observer angle goes back 360 deg el (from the furthest point reached), the current is
//    switched off until the rotor has stopped; after REVERSE_TRIPS of these no new start until the throttle is released
// 3. the open loop only turns the field in the set motor direction (a regen request at standstill used to turn it
//    backwards)
#define CHECK_CYCLES     1024        // FOC cycles per hand-over check
#define CHECK_RETRY      3           // failed checks after the ramp: the rotor did not follow, the frequency ramp restarts
#define CHECK_DELTA      (715827883L >> 12)   // mean open loop - observer angle must be within +-60 deg (angle >> 12)
#define REVERSE_LIMIT    (1L << 28)  // backward travel of the observer angle that stops the motor: 360 deg el (angle >> 4)
#define HOLD_CYCLES      4000        // FOC cycles without current after a reverse stop (0.25 s) ...
#define SLOW_CYCLES      1600        // ... and until the observer has seen no electric turn for 0.1 s
#define REVERSE_TRIPS    2           // reverse stops in a row before the motor stays off until the throttle is released
#define HANDOVER_CYCLES  1000        // FOC cycles to fade from open loop current to the requested current
#define STALL_CYCLES     10000       // FOC cycles without a full electric revolution = stalled
// observer time step = one FOC period: x += x_dot * Ts, Ts = 1/15779 s = OBS_DT_K / 2^28
// (the branch used x_dot>>13 = 1/8192 s, 1.93x too long: the angle was 45..95 deg off and got worse with current)
#define OBS_DT_K         17012LL

extern volatile uint16_t adcData[];
static q31_t sin_delay = 0, cos_delay = 2147483647;
static long long x1 = 0, x2 = 0;

#ifdef SENSORLESS
extern uint16_t uint16_full_rotation_counter;
extern uint16_t uint16_half_rotation_counter;
extern uint32_t uint32_tics_filtered;
extern uint16_t ui16_timertics;
extern volatile uint8_t ui8_SPEED_control_flag;
extern PI_control_t PI_iq;
extern PI_control_t PI_id;
extern q31_t q31_i_q_fil;
extern q31_t q31_i_d_fil;
extern int8_t i8_direction, i8_reverse_flag;
extern volatile uint8_t ui8_pid_state;

q31_t q31_teta_obs = 0;
volatile uint8_t ui8_sensorless_running = 0;
volatile q31_t q31_erps_filtered = STALL_CYCLES;

static q31_t startup_counter = 0;
static q31_t handover_counter = HANDOVER_CYCLES;
static int32_t i_start = 0;                 // open loop current (PI units)
static int32_t handover_d0 = 0, handover_q0 = 0; // current setpoints at the hand-over, in the observer frame
static q31_t q31_obs_angle = 0;             // observer angle, computed every cycle (also during the open loop)
static q31_t erps_counter = 0;
static q31_t erps_cumulated = STALL_CYCLES << 4;
static q31_t angle_old = 0;
static int8_t run_dir = 1;                  // set motor direction (+-1); the reverse guard watches against it
static q31_t obs_old = 0;                   // observer angle of the last cycle
static int32_t obs_fwd = 0;                 // observer angle change of the last cycle in run_dir (angle >> 4)
static int32_t back = 0;                    // backward travel of the observer angle from its furthest point (angle >> 4)
static q31_t freq_counter = 0;              // FOC cycles of the open loop frequency ramp
static int32_t chk_prog = 0, chk_ol = 0, chk_delta = 0;   // hand-over check: observer / open loop progress, angle sum
static uint16_t chk_n = 0;
static uint8_t chk_fail = 0;
static uint16_t hold = 0;                   // > 0: no current after a reverse stop
static uint8_t trips = 0;                   // reverse stops since the throttle was last released
volatile uint8_t ui8_sensorless_reverse = 0; // reverse stops since power-up (diagnostics)

#endif

// atan(num/den) for num <= den < 2^16, 45 deg = 16384: atan(x) = pi/4 x + 0.273 x (1 - x), error < 0.22 deg
// (was a 101 entry table, 200 bytes more flash)
static int32_t lut_atan_ratio(uint32_t num, uint32_t den)
{
	uint32_t r = den ? (num << 15) / den : 0;   // 0..32768
	return (int32_t) ((r >> 1) + ((((r * (32768U - r)) >> 15) * 5694U) >> 15));
}

// robust atan2 (the branch version overflowed for large inputs), result: +-2^31 = +-180 deg
static q31_t atan2_q31(long long y, long long x)
{
	long long ax = x < 0 ? -x : x;
	long long ay = y < 0 ? -y : y;
	while (ax >= (1LL << 16) || ay >= (1LL << 16)) { ax >>= 1; ay >>= 1; }
	if (!ax && !ay) return 0;

	int32_t ang;   // 0..65536 = 0..180 deg
	if (ay <= ax) ang = lut_atan_ratio((uint32_t)ay, (uint32_t)ax);
	else          ang = 32768 - lut_atan_ratio((uint32_t)ax, (uint32_t)ay);
	if (x < 0) ang = 65536 - ang;

	uint32_t q = (uint32_t)ang << 15;       // 65536<<15 wraps to -180 deg, which is the same angle
	return (q31_t)(y < 0 ? 0u - q : q);
}

// observer parameters: from the settings (sensorless) or learned (hybrid)
static int32_t obs_l = 0, obs_r = 0, obs_lam = 0, obs_gamma = 31;

static int truncate_abs(long long *number, long long max)
{
	if (*number > max)  { *number = max;  return 1; }
	if (*number < -max) { *number = -max; return 1; }
	return 0;
}

// See http://cas.ensmp.fr/~praly/Telechargement/Journaux/2010-IEEE_TPEL-Lee-Hong-Nam-Ortega-Praly-Astolfi.pdf
static void observer_update(long long v_alpha, long long v_beta, long long i_alpha, long long i_beta,
                            long long *e_alpha, long long *e_beta)
{
	const long long L = (3LL * obs_l) >> 1;
	const long long R = (3LL * obs_r) >> 1;
	const long long lambda = obs_lam;
	const long long lambda_2 = lambda * lambda;
	const long long dT = 13LL;

	const long long L_ia = (L * i_alpha) >> 16;
	const long long L_ib = (L * i_beta) >> 16;
	const long long R_ia = (R * i_alpha) >> 9;
	const long long R_ib = (R * i_beta) >> 9;

	*e_alpha = x1 - L_ia;
	*e_beta  = x2 - L_ib;
	long long err = lambda_2 - ((*e_alpha * *e_alpha) + (*e_beta * *e_beta));
	truncate_abs(&err, lambda_2);

	long long x1_dot = -R_ia + v_alpha + ((*e_alpha * err) >> obs_gamma);
	long long x2_dot = -R_ib + v_beta  + ((*e_beta * err) >> obs_gamma);
	(void)dT;
	x1 += (x1_dot * OBS_DT_K) >> 28;
	x2 += (x2_dot * OBS_DT_K) >> 28;

	*e_alpha = x1 - L_ia;
	*e_beta  = x2 - L_ib;
}

#ifdef HYBRID
volatile int32_t i32_hyb_l = 0, i32_hyb_r = 0, i32_hyb_flux = 0;
volatile q31_t q31_hyb_obs = 0;

void hybrid_set_flux(int32_t flux)
{
	// observer gain: lambda^2 >> gamma ~ 107. Simulation of the real motor (tools/hybrid_sim.py, 53 mOhm, 71 uH,
	// 0.0146 Wb): gamma 9..13 oscillated below ~100 Hz el, 17 (= this rule) is right within +-5 deg from 12 Hz el
	long long l2 = (long long) flux * flux;
	int32_t g = 0;
	while (g < 30 && (l2 >> g) > 107) g++;
	__disable_irq();
	obs_gamma = g;
	i32_hyb_flux = flux;
	__enable_irq();
}

// observer alongside the hall angle, every FOC cycle (FOC_calculation). u: the voltage at the angle now, i: Clarke
void hybrid_observe(q31_t u_alpha, q31_t u_beta, q31_t i_alpha, q31_t i_beta, int32_t dtheta)
{
	static q31_t ua_prev = 0, ub_prev = 0;
	static uint8_t div = 0;
	q31_t ia_c, ib_c;
	long long e_a, e_b;
	if (i32_hyb_flux <= 0 || i32_hyb_l <= 0 || i32_hyb_r <= 0) { x1 = x2 = 0; return; }
	obs_l = i32_hyb_l; obs_r = i32_hyb_r; obs_lam = i32_hyb_flux;
	// current filter delay correction, as sensorless_slow(): FILTER_DELAY / cycles per revolution = FILTER_DELAY * dtheta / 2^32
	if (!(div++ & 63)) {
		int32_t a = dtheta < 0 ? -dtheta : dtheta;
		sin_cos_q31((q31_t) (((long long) FILTER_DELAY * a) >> 32), &sin_delay, &cos_delay);
	}
	arm_park_q31(i_alpha, i_beta, &ia_c, &ib_c, sin_delay, cos_delay);
	long long vbat = adcData[0];
	observer_update(((long long)ua_prev * vbat * OBS_CAL_V) >> 11,
	                ((long long)(-ub_prev) * vbat * OBS_CAL_V) >> 11,
	                -(long long)ia_c * (CAL_I),
	                -(long long)ib_c * (CAL_I),
	                &e_a, &e_b);
	ua_prev = u_alpha;
	ub_prev = u_beta;
	q31_hyb_obs = atan2_q31(e_a, -e_b);
}
#endif

#ifdef SENSORLESS
void sensorless_reset(void)
{
	ui8_sensorless_running = 0;
	startup_counter = 0;
	handover_counter = HANDOVER_CYCLES;
	erps_counter = 0;              // was STALL_CYCLES: the first call then reported a stall at once
	x1 = 0;
	x2 = 0;
	freq_counter = 0;
	chk_n = 0; chk_prog = chk_ol = chk_delta = 0; chk_fail = 0;
	back = 0;
	hold = 0;
	trips = 0;
}

static void check_clear(void)
{
	chk_n = 0;
	chk_prog = chk_ol = chk_delta = 0;
}

// a vector given in the firmware dq frame at angle 'from' expressed in the frame at angle 'to'
// (same convention as the inverse Park call in FOC_calculation: alpha = d*c + q*s, beta = q*c - d*s)
static void change_frame(q31_t d, q31_t q, q31_t from, q31_t to, q31_t *d_new, q31_t *q_new)
{
	q31_t s1, c1, s2, c2;
	sin_cos_q31(from, &s1, &c1);
	sin_cos_q31(to, &s2, &c2);
	long long a = (((long long)d * c1) >> 31) + (((long long)q * s1) >> 31);
	long long b = (((long long)q * c1) >> 31) - (((long long)d * s1) >> 31);
	*d_new = (q31_t)(((a * c2) >> 31) - ((b * s2) >> 31));
	*q_new = (q31_t)(((a * s2) >> 31) + ((b * c2) >> 31));
}

void sensorless_startup(MotorState_t* MS_FOC, int16_t target)
{
	if (ui8_sensorless_running) {
		// fade from the open loop current to the requested current, see sensorless_q_setpoint()
		if (handover_counter < HANDOVER_CYCLES) {
			handover_counter++;
			MS_FOC->i_d_setpoint = (handover_d0 * (HANDOVER_CYCLES - handover_counter)) / HANDOVER_CYCLES;
		}
		else MS_FOC->i_d_setpoint = 0;
		return;
	}
	int8_t dir = (i8_direction * i8_reverse_flag) < 0 ? -1 : 1;
	int32_t t = (int32_t)target * dir;          // > 0: motoring in the set direction, < 0: regen
	if (t <= 20) {
		trips = 0;                               // released: the next request may start again
		if (startup_counter && !(ui8_pid_state >= 1 && ui8_pid_state <= 3)) {
			MS_FOC->i_d_setpoint = 0;            // an open loop start was interrupted: no current
			startup_counter = 0;
			freq_counter = 0;
			check_clear();
		}
		return;                                  // regen at standstill: never turn the field backwards
	}
	if (hold) {
		// after a reverse stop: no current while the rotor runs down (the observer is right without current)
		if (hold > 1) hold--;
		else if (erps_counter >= SLOW_CYCLES) hold = 0;
	}
	if (hold || trips >= REVERSE_TRIPS) {
		MS_FOC->i_d_setpoint = 0;
		startup_counter = 0;
		freq_counter = 0;
		check_clear();
		q31_teta_obs = q31_obs_angle;            // zero current in the rotor frame; the next start begins at the rotor
		return;
	}
	{
		// current controlled open loop (I/f, like the hall autodetect): rotate the angle, regulate i_d,
		// q current 0. The old fixed voltage ramp gave motor dependent currents.
		run_dir = dir;
		// open loop current at most half the phase current (at least ~4 A): with 18 A (20 A setting) the observer
		// missed the hand-over about every second start on the real motor, with 10 A every start worked
		int32_t cap = RS.ph_current_max >> 1;
		if (cap < 105) cap = RS.ph_current_max < 105 ? RS.ph_current_max : 105;
		i_start = t < cap ? t : cap;
		MS_FOC->i_d_setpoint = (startup_counter < STARTUP_RAMP) ? (i_start * startup_counter) / STARTUP_RAMP : i_start;
		// frequency ramp: the field starts slowly and speeds up, so a heavy rotor (rider, bike) can follow from
		// standstill (the field used to jump to 9.9 Hz el: the rotor slipped and the observer had no valid angle)
		int32_t step = (freq_counter < STARTUP_CYCLES) ? STARTUP_ACCEL * freq_counter : STARTUP_STEP;
		q31_teta_obs += (dir > 0) ? step : -step;
		if (startup_counter < STARTUP_CYCLES) startup_counter++;
		if (freq_counter < STARTUP_CYCLES) freq_counter++;
		// hand-over check every CHECK_CYCLES: after the ramp the observer must have followed the open loop angle (mean
		// difference within +-60 deg, at least half its travel); at any time a rotor that turns forwards 1.5x faster
		// than the field and at least one electric turn per check (15 Hz el, the observer is reliable) takes over at once
		uint8_t handover = 0;
		{
			if (chk_prog < (1L << 30) && chk_prog > -(1L << 30)) chk_prog += obs_fwd;
			chk_ol += step >> 4;
			chk_delta += (q31_t)((uint32_t)q31_teta_obs - (uint32_t)q31_obs_angle) >> 12;
			if (++chk_n >= CHECK_CYCLES) {
				int32_t mean = chk_delta >> 10;
				handover = (chk_prog > chk_ol + (chk_ol >> 1) && chk_prog > (1L << 28)) ||
				           (freq_counter >= STARTUP_CYCLES && chk_prog > (chk_ol >> 1) && mean < CHECK_DELTA && mean > -CHECK_DELTA);
				check_clear();
				if (!handover && freq_counter >= STARTUP_CYCLES && ++chk_fail >= CHECK_RETRY) {
					chk_fail = 0;
					freq_counter = 0;            // the rotor did not follow: start the frequency ramp again
				}
			}
		}
		if (handover) {
			// bumpless hand-over: express voltages, filtered currents and current setpoints in the observer
			// frame, so nothing jumps in the stator frame (without this: 100+ A current spike in the simulation)
			q31_t d, q;
			q31_t from = q31_teta_obs, to = q31_obs_angle;
			change_frame(MS_FOC->u_d, MS_FOC->u_q, from, to, &d, &q);
			PI_id.integral_part = PI_id.out = -(d << PI_id.shift);   // u_d = -PI_id output
			PI_iq.integral_part = PI_iq.out = q << PI_iq.shift;
			change_frame(q31_i_d_fil, q31_i_q_fil, from, to, &d, &q);
			q31_i_d_fil = d;
			q31_i_q_fil = q;
			change_frame(MS_FOC->i_d_setpoint, 0, from, to, &d, &q);
			handover_d0 = d;
			handover_q0 = q;
			handover_counter = 0;
			q31_teta_obs = to;
			ui8_sensorless_running = 1;
			startup_counter = 0;
			freq_counter = 0;
			chk_fail = 0;
			back = 0;
		}
	}
}

int32_t sensorless_q_setpoint(int32_t setpoint)
{
	if (!ui8_sensorless_running) return 0;                       // open loop: q current 0
	if (handover_counter < HANDOVER_CYCLES)
		return (handover_q0 * (HANDOVER_CYCLES - handover_counter) + setpoint * handover_counter) / HANDOVER_CYCLES;
	return setpoint;
}

void sensorless_observe(q31_t u_alpha, q31_t u_beta, q31_t i_alpha, q31_t i_beta, int16_t target)
{
	q31_t ia_c, ib_c;
	long long e_a, e_b;
	obs_l = RS.obs_inductance; obs_r = RS.obs_resistance; obs_lam = RS.obs_flux_linkage; obs_gamma = RS.obs_gamma;

	// correct the phase shift of the filtered currents (rotate by the delay angle)
	arm_park_q31(i_alpha, i_beta, &ia_c, &ib_c, sin_delay, cos_delay);

	// the current measured now was driven by the voltage applied during the last PWM period = the voltage
	// computed in the previous call (u_alpha/u_beta of this call are applied in the next period)
	static q31_t ua_prev = 0, ub_prev = 0;
	long long vbat = adcData[0];
	observer_update(((long long)ua_prev * vbat * OBS_CAL_V) >> 11,
	                ((long long)(-ub_prev) * vbat * OBS_CAL_V) >> 11,
	                -(long long)ia_c * (CAL_I),
	                -(long long)ib_c * (CAL_I),
	                &e_a, &e_b);

	ua_prev = u_alpha;
	ub_prev = u_beta;
	q31_obs_angle = atan2_q31(e_a, -e_b) + RS.obs_angle_offset;
	{
		int32_t d = (q31_t)((uint32_t)q31_obs_angle - (uint32_t)obs_old) >> 4;   // shortest way, +-180 deg
		obs_old = q31_obs_angle;
		obs_fwd = run_dir > 0 ? d : -d;
	}
	if (ui8_sensorless_running) {
		q31_teta_obs = q31_obs_angle;
		// reverse guard: backward travel since the furthest point reached; forward motion takes it back to 0
		back -= obs_fwd;
		if (back < 0) back = 0;
		if (back > REVERSE_LIMIT) {
			ui8_sensorless_running = 0;          // current off (q setpoint 0, d setpoint 0 in the hold)
			hold = HOLD_CYCLES;
			back = 0;
			startup_counter = 0;
			freq_counter = 0;
			check_clear();
			if (trips < 255) trips++;
			ui8_sensorless_reverse++;
		}
	}
	else if (hold) q31_teta_obs = q31_obs_angle;

	// electrical speed: count FOC cycles per electric revolution (angle crossing +-180 deg)
	if (erps_counter < STALL_CYCLES) erps_counter++;
	else {
		ui8_sensorless_running = 0;   // stalled: start again with the open loop
		q31_erps_filtered = STALL_CYCLES;
	}
	uint8_t wrapped = (angle_old > (1 << 25) && q31_teta_obs < -(1 << 25)) ||   // forward
	                  (angle_old < -(1 << 25) && q31_teta_obs > (1 << 25));     // backward
	if (wrapped && erps_counter > 15) {
		erps_cumulated -= erps_cumulated >> 4;
		erps_cumulated += erps_counter;
		q31_erps_filtered = erps_cumulated >> 4;
		erps_counter = 0;
		// feed the hall based speed variables: 6 hall events per electric revolution,
		// 500 kHz timer2 tics, FOC runs at about 15.78 kHz -> tics per hall event = cycles * 5.24
		ui16_timertics = (uint16_t)((q31_erps_filtered * 21) >> 2);
		uint32_tics_filtered = (uint32_t)ui16_timertics << 3;
		ui8_SPEED_control_flag = 1;
		uint16_full_rotation_counter = 0;   // motor is turning: no standstill switch-off
		uint16_half_rotation_counter = 0;
	}
	angle_old = q31_teta_obs;
	(void)target;
}

void sensorless_slow(void)
{
	sin_cos_q31(FILTER_DELAY / (q31_erps_filtered + 1), &sin_delay, &cos_delay);
}

#endif // SENSORLESS
#endif // SENSORLESS || HYBRID
