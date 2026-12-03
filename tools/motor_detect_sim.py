"""
Sensorless motor detect (pid_measure() in Src/main.c) against the PMSM model of tools/motor_sim.py.

Runs the measuring routine step by step with the same integer arithmetic as the firmware - the d current at a fixed
angle (resistance), the 1 kHz tone of the startup melody (inductance), the open loop I/f rotation and the back-EMF
with the current controlled to 0 (flux linkage) - and compares the result with the motor model's true values.
The motor sees the real PWM duty cycles and a 12 bit ADC (no dead time, no ADC noise).

Usage:  python tools/motor_detect_sim.py
Part of EBiCS, GPL v3 or later.
"""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import motor_sim as ms  # noqa: E402

F_FOC = ms.F_FOC
CYCLES_PER_MS = int(round(F_FOC * 1.5 / 1000))   # HAL_Delay(1) waits 1..2 ms
VBAT = 36.0
VBAT_RAW = 1440                                  # adcData[0]: 1440 x CAL_V 25 mV = 36 V


class Bench:
    """Firmware fast loop + motor, one FOC cycle per step()."""

    def __init__(self, motor, ph_current_max, sign):
        self.m = motor
        self.fw = ms.Firmware(ph_current_max, vbat_raw=VBAT_RAW)
        self.sign = sign
        self.theta = 0                 # q31_teta_obs
        self.rotate_step = 0           # i32_pid_step while ui8_pid_rotate
        self.tone_on = False
        self.tone_phase = 0
        self.tone_step = 0
        self.tone_amp = 0
        self.tone_peak = [0, 0, 0]

    def step(self):
        m, fw = self.m, self.fw
        ia, ib, ic = m.phase_currents()
        fw.dyn_adc_state()
        a, b = ms.adc_counts(ia, self.sign), ms.adc_counts(ib, self.sign)
        if self.rotate_step:
            self.theta = ((self.theta + self.rotate_step + 2 ** 31) % 2 ** 32) - 2 ** 31
        if self.tone_on:
            # startup melody branch of the ADC interrupt: u = amp * sin(tone) on the axis (ca, sa) = (1024, 0)
            self.tone_phase = (self.tone_phase + self.tone_step) & 0xFFFFFFFF
            s, _ = ms.sin_cos_q31(self.tone_phase - (1 << 32) if self.tone_phase >= 1 << 31 else self.tone_phase)
            u = (self.tone_amp * (s >> 16)) >> 15
            fw.svpwm((u * 1024) >> 10, 0)
            for k, x in enumerate((a, b, -a - b)):
                self.tone_peak[k] = max(self.tone_peak[k], abs(x))
        else:
            fw.foc(a, b, self.theta)
        legs = ms.leg_voltages(fw.switchtime, VBAT)
        mean = sum(legs) / 3
        va, vb, vc = (x - mean for x in legs)
        m.step((2 / 3) * (va - 0.5 * vb - 0.5 * vc), (2 / 3) * (math.sqrt(3) / 2) * (vb - vc), ms.TS)

    def wait(self, n_ms):
        for _ in range(n_ms * CYCLES_PER_MS):
            self.step()

    def mean_d(self, n_ms):
        su = si = 0
        for _ in range(n_ms):
            self.wait(1)
            su += self.fw.u_d
            si += self.fw.i_d
        return int(su / n_ms), int(si / n_ms)

    def tone(self, target):
        amp, sa, sp, n = 60, 0, 0, 0
        for t in range(500):
            self.tone_amp = amp
            self.wait(1)
            if (t & 3) == 3:
                peak = self.tone_peak[0]
                self.tone_peak = [0, 0, 0]
                if t >= 400:
                    sa += amp; sp += peak; n += 1
                elif peak < target:
                    amp += (amp >> 4) + 1
                else:
                    amp -= amp >> 4
                amp = min(amp, 1800)
        return sa // n, sp // n


def cdiv(a, b):
    """C integer division (truncation towards 0)."""
    q = abs(a) // abs(b)
    return q if (a >= 0) == (b > 0) else -q


def pid_measure(b, ph_current_max):
    """Port of pid_measure() (Src/main.c). Returns (R mOhm, L uH, flux uWb) or None (failed)."""
    vbat = VBAT_RAW * ms.CAL_V
    cal = ms.CAL_I
    div = (3511 * cal) // 100
    i1, i2 = max(40, ph_current_max >> 2), max(80, ph_current_max >> 1)
    fw = b.fw
    # 1. resistance
    b.theta = 0
    fw.i_q_setpoint = 0
    fw.i_d_setpoint = i1
    b.wait(600)
    u1, a1 = b.mean_d(200)
    fw.i_d_setpoint = i2
    b.wait(300)
    u2, a2 = b.mean_d(200)
    d = abs(a2 - a1)
    if d < 10:
        return None
    u2 = abs(u2 - u1)
    r_mohm = cdiv(cdiv(u2 * vbat, d) * 10, div)
    fw.i_d_setpoint = 0
    # 2. inductance (PWM off for 50 ms, then the tone)
    b.m.id = b.m.iq = 0.0
    b.tone_step, b.tone_amp, b.tone_on = 1000 * 272196, 0, True
    u1, a1 = b.tone(i1)
    u2, a2 = b.tone(i2)
    b.tone_on = False
    d = a2 - a1
    if d < 10 or u2 <= u1:
        return None
    z = cdiv(cdiv((u2 - u1) * vbat, d) * 10, div)
    x = math.isqrt(z * z - r_mohm * r_mohm) if z > r_mohm else 0
    l_uh = (x * 1000) // 6283
    b.wait(100)
    # 3. flux linkage
    b.theta = 0
    b.rotate_step = 0
    fw.i_d_setpoint = i2
    b.wait(400)
    for k in range(3000):
        b.rotate_step = (5443000 // 3000) * k
        b.wait(1)
    b.rotate_step = 5443000
    b.wait(500)
    fw.i_d_setpoint = 0
    b.wait(20)
    su = 0
    for _ in range(20):
        b.wait(1)
        su += math.isqrt(fw.u_d * fw.u_d + fw.u_q * fw.u_q)
    u1 = su // 20
    b.rotate_step = 0
    u1 = u1 * vbat // 3511
    if u1 < 100:
        return None
    f_x100 = ((5443000 >> 8) * 15779) // 167772
    flux_uwb = (u1 * 15915) // f_x100
    return r_mohm, l_uh, flux_uwb


def convention(motor_args, cur_max):
    """Current sign for which the current loop is stable (motor_sim.py section 0)."""
    for sign in (-1, 1):
        m = ms.Motor(*motor_args, w=0.0)
        fw = ms.Firmware(cur_max)
        rows = ms.run(m, fw, 0.15, lambda t: ms.amps_to_units(10), current_sign=sign, angle_offset=0.0)
        tail = [r["iq_true"] for r in rows if r["t"] > 0.1]
        if abs(abs(sum(tail) / len(tail)) - 10) < 1.5:
            return sign
    return None


def main():
    motors = [
        ("geared hub 36 V (motor_sim default)", 0.15, 0.25e-3, 0.010, 2e-5, 0.002),
        ("small geared hub", 0.35, 0.40e-3, 0.0065, 1e-5, 0.002),
        ("direct drive", 0.12, 0.30e-3, 0.030, 2e-4, 0.01),
    ]
    amps = 20
    cur_max = ms.amps_to_units(amps)
    print(f"phase current setting {amps} A, battery {VBAT} V, HAL_Delay(1) = {CYCLES_PER_MS} FOC cycles")
    worst = 0.0
    for name, R, L, lam, J, load in motors:
        ms.FINDINGS.clear()
        sign = convention((R, L, lam), cur_max)
        b = Bench(ms.Motor(R, L, lam, J=J, load=load, w=0.0, theta=0.4), cur_max, sign)
        res = pid_measure(b, cur_max)
        print(f"\n{name}: R {R * 1000:.0f} mOhm, L {L * 1e6:.0f} uH, flux {lam * 1e6:.0f} uWb  (current sign {sign:+d})")
        if res is None:
            print("  FAILED")
            worst = 1e9
            continue
        r, l, f = res
        er, el, ef = (r / (R * 1000) - 1) * 100, (l / (L * 1e6) - 1) * 100, (f / (lam * 1e6) - 1) * 100
        print(f"  measured R {r} mOhm ({er:+.1f} %), L {l} uH ({el:+.1f} %), flux {f} uWb ({ef:+.1f} %)")
        print(f"  observer units: L {(l * 437 + 5000) // 10000} (true {round(L * 2 ** 16 / 1.5)}), "
              f"R {(r * 512 + 750) // 1500} (true {round(R * 2 ** 9 / 1.5)}), "
              f"flux {(f * 256 + 500) // 1000} (true {round(lam * 256000)})")
        print(f"  findings: {dict(ms.FINDINGS) or '-'}")
        worst = max(worst, abs(er), abs(el), abs(ef))
    print(f"\nlargest error {worst:.1f} %")


if __name__ == "__main__":
    main()
