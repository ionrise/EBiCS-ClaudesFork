"""
Current controller tuning check: step response of the q current loop (bit-exact firmware PI, tools/motor_sim.py)
for several motors, with the fixed config.h gains and with gains computed from the motor's R and L (motor detect).

Tuning rule (internal model / pole-zero cancellation): the PI zero cancels the winding pole R/L, the loop then
behaves like a first order system with the bandwidth wc:
    Kp = L * wc,  Ki = R * wc        (V/A, V/(A*s))
in firmware units: current unit = CAL_I mA, voltage unit = Vbat / 3511 (phase peak), PI shift 10, Ts = 1 / F_FOC:
    gain_p = 1024 * L * wc * k,  gain_i = 1024 * R * wc * Ts * k,  k = (CAL_I / 1000) * 3511 / Vbat
Usage:  python tools/current_tune_sim.py [--quick]
"""
import math
import sys

sys.path.insert(0, __file__.rsplit("\\", 1)[0].rsplit("/", 1)[0])
import motor_sim as ms

VBAT = 36.0
TUNED = True   # gains from the motor detect: complex vector controller active (motor_sim.CVCR)
QUICK = "--quick" in sys.argv
# (anti windup, max_step): today's firmware, anti windup only, anti windup + current loop step limit
VARIANTS = [(False, 5000), (True, 5000), (True, 64000)]


def tuned_gains(R, L, vbat, f_bw):
    """the firmware formula (Src/main.c pid_current_gains), in floats for the check"""
    wc = 2 * math.pi * f_bw
    k = (ms.CAL_I / 1000.0) * 3511.0 / vbat
    return max(1, round(1024 * L * wc * k)), max(1, round(1024 * R * wc * ms.TS * k))


def convention(R, L, lam):
    for sign in (-1, 1):
        for off in (0.0, math.pi):
            m = ms.Motor(R, L, lam, w=0.0)
            fw = ms.Firmware(ms.amps_to_units(60))
            rows = ms.run(m, fw, 0.1, lambda t: ms.amps_to_units(10), current_sign=sign, angle_offset=off)
            s = ms.summary(rows, 0.07, ("iq_true", "id_true"))
            if abs(abs(s["iq_true"][1]) - 10) < 1.5 and abs(s["id_true"][1]) < 1.5:
                return sign, off, 1 if s["iq_true"][1] > 0 else -1
    raise SystemExit("no stable convention")


def step(R, L, lam, gains, amps, w, sign, off, dirn, seconds=0.03, max_step=5000):
    m = ms.Motor(R, L, lam, w=w)
    fw = ms.Firmware(ms.amps_to_units(60))
    fw.pi_iq.max_step = fw.pi_id.max_step = max_step
    if gains:
        fw.pi_iq.gp, fw.pi_iq.gi = gains
        fw.pi_id.gp, fw.pi_id.gi = gains
        fw.tuned = TUNED
    # the speed filter of the decoupling has settled long before (the run starts at speed): seed it
    fw.dth_acc = int(w * ms.TS / math.pi * 2 ** 31)
    t0 = 0.002
    rows = ms.run(m, fw, seconds, lambda t: ms.amps_to_units(amps) if t >= t0 else 0, vbat=VBAT,
                  current_sign=sign, angle_offset=off, log_every=ms.TS)
    iq = [(r["t"], dirn * r["iq_true"], r["id_true"]) for r in rows if r["t"] >= t0]
    peak = max(v for _, v, _ in iq)
    over = max(0.0, (peak - amps) / amps * 100)
    settle = None
    for t, v, _ in reversed(iq):
        if abs(v - amps) > 0.05 * amps:
            settle = t - t0
            break
    rise = next((t - t0 for t, v, _ in iq if v >= 0.9 * amps), None)
    end = [v for t, v, _ in iq if t > seconds - 0.005]
    ripple = max(end) - min(end)
    idpk = max(abs(d) for _, _, d in iq)
    return over, rise, settle, ripple, sum(end) / len(end), idpk


def main():
    motors = [  # name, R (ohm), L (H), flux (Vs)
        ("geared hub 36V", 0.30, 0.15e-3, 0.006),
        ("sim default", 0.15, 0.25e-3, 0.010),
        ("direct drive hub", 0.12, 0.45e-3, 0.025),
        ("mid drive", 0.06, 0.08e-3, 0.005),
    ]
    if QUICK:
        motors = motors[:2]
    bws = (300, 500, 800)
    for name, R, L, lam in motors:
        sign, off, dirn = convention(R, L, lam)
        w_base = (VBAT / math.sqrt(3)) / lam
        print(f"\n=== {name}: R {R * 1000:.0f} mOhm, L {L * 1e6:.0f} uH, pole R/L {R / L / 2 / math.pi:.0f} Hz")
        cases = [("config.h 500/20", (ms.P_IQ, ms.I_IQ))]
        for f in bws:
            g = tuned_gains(R, L, VBAT, f)
            cases.append((f"tuned {f} Hz {g[0]}/{g[1]}", g))
        # the motor detect measures R and L with an error: tune from wrong values, run on the true motor
        g = tuned_gains(R * 1.5, L * 0.6, VBAT, 500)
        cases.append((f"500 Hz, R x1.5 L x0.6 {g[0]}/{g[1]}", g))
        g = tuned_gains(R * 0.6, L * 1.6, VBAT, 500)
        cases.append((f"500 Hz, R x0.6 L x1.6 {g[0]}/{g[1]}", g))
        for label, gains in cases:
          for aw, mx in VARIANTS:
            ms.PI_ANTIWINDUP = aw
            for frac in (0.0, 0.5):
                over, rise, settle, ripple, mean, idpk = step(R, L, lam, gains, 20, dirn * frac * w_base, sign, off, dirn,
                                                              max_step=mx)
                print(f"  {label:32s} aw {int(aw)} step {mx:6d} speed {frac:.1f}: overshoot {over:5.1f} %  rise {rise * 1000 if rise else -1:5.2f} ms  "
                      f"settle {settle * 1000 if settle else 0:5.2f} ms  end {mean:5.1f} A ripple {ripple:4.1f} A  |id| {idpk:4.1f} A")



def gains2(R, L, vbat, f_p, zr):
    """gain_p from L and the bandwidth f_p, integral zero at zr * R/L"""
    wc = 2 * math.pi * f_p
    k = (ms.CAL_I / 1000.0) * 3511.0 / vbat
    gp = 1024 * L * wc * k
    return max(1, round(gp)), max(1, round(gp * zr * (R / L) * ms.TS))


def grid2():
    """aw + fast step limit: worst overshoot and worst settle (5 %) over motors, speeds, +-40 % R/L errors"""
    motors = [("geared", 0.30, 0.15e-3, 0.006), ("default", 0.15, 0.25e-3, 0.010),
              ("dd hub", 0.12, 0.45e-3, 0.025), ("mid", 0.06, 0.08e-3, 0.005)]
    errs = [(1.0, 1.0), (1.4, 0.6), (0.6, 1.4)]
    ms.PI_ANTIWINDUP = True
    conv = {n: convention(R, L, lam) for n, R, L, lam in motors}
    for f_p in (300, 450, 650):
        for zr in (0.12, 0.2, 0.3):
            wo, ws, wcase = 0, 0, ""
            for n, R, L, lam in motors:
                sign, off, dirn = conv[n]
                w_base = (VBAT / math.sqrt(3)) / lam
                for er, el in errs:
                    g = gains2(R * er, L * el, VBAT, f_p, zr)
                    for frac in (0.0, 0.5):
                        o, rise, st, rip, mean, idpk = step(R, L, lam, g, 20, dirn * frac * w_base, sign, off, dirn,
                                                            max_step=64000)
                        if o > wo: wo, wcase = o, f"{n} R x{er} L x{el} speed {frac}"
                        ws = max(ws, (st or 0) * 1000)
            print(f"f_p {f_p:4d} Hz zero {zr:4.2f} R/L: worst overshoot {wo:5.1f} % ({wcase}), worst settle {ws:5.2f} ms", flush=True)


def grid():
    """search f_p / zero ratio: worst overshoot over motors, speeds and +-40 % R/L detect errors"""
    motors = [("geared", 0.30, 0.15e-3, 0.006), ("default", 0.15, 0.25e-3, 0.010),
              ("dd hub", 0.12, 0.45e-3, 0.025), ("mid", 0.06, 0.08e-3, 0.005)]
    errs = [(1.0, 1.0), (1.4, 0.6), (0.6, 1.4)]
    ms.PI_ANTIWINDUP = True
    conv = {n: convention(R, L, lam) for n, R, L, lam in motors}
    for f_p in (150, 250, 400, 600):
        for zr in (0.25, 0.5, 1.0):
            worst_o, worst_r, worst_case = 0, 0, ""
            for n, R, L, lam in motors:
                sign, off, dirn = conv[n]
                w_base = (VBAT / math.sqrt(3)) / lam
                for er, el in errs:
                    g = gains2(R * er, L * el, VBAT, f_p, zr)
                    for frac in (0.0, 0.5):
                        o, rise, st, rip, mean, idpk = step(R, L, lam, g, 20, dirn * frac * w_base, sign, off, dirn,
                                                            max_step=64000)
                        if o > worst_o: worst_o, worst_case = o, f"{n} R x{er} L x{el} speed {frac}"
                        worst_r = max(worst_r, (rise or 1) * 1000)
            print(f"f_p {f_p:4d} Hz zero {zr:4.2f} R/L: worst overshoot {worst_o:5.1f} % ({worst_case}), slowest rise {worst_r:5.2f} ms", flush=True)





def mo_gains(R, L, vbat=VBAT):
    """Src/main.c pid_current_tune(): modulus optimum, integers like the firmware"""
    r, l, v = round(R * 1000), round(L * 1e6), round(vbat * 1000)
    p = max(20, min(20000, (1024 * ms.CAL_I * 3511 * 32 * l) // (v * 34 * ms.T_PWM)))
    return p, max(1, min(2000, (p * r * ms.T_PWM) // (l * 32000)))


def at_speed(R, L, lam, g, w, sign, off, amps, t0=0.008, seconds=0.05, tuned=True):
    """controller in steady state at speed with 0 A (q integrator holds the back-EMF voltage, like the firmware's
    start value after coasting), throttle step to amps at t0. Returns rows."""
    best = None
    u0 = round(abs(w) * lam * 3511 / VBAT)
    for su in (1, -1):
        m = ms.Motor(R, L, lam, w=w)
        fw = ms.Firmware(ms.amps_to_units(60))
        fw.pi_iq.gp, fw.pi_iq.gi = g
        fw.pi_id.gp, fw.pi_id.gi = g
        fw.tuned = tuned
        fw.dth_acc = int(w * ms.TS / math.pi * 2 ** 31)
        fw.pi_iq.integral = (su * u0) << fw.pi_iq.shift
        fw.pi_iq.out = (su * u0) << fw.pi_iq.shift
        rows = ms.run(m, fw, 0.001, lambda t: 0, vbat=VBAT, current_sign=sign, angle_offset=off, log_every=ms.TS)
        err = max(abs(r["iq_true"]) for r in rows)
        if best is None or err < best[0]:
            best = (err, su)
    su = best[1]
    m = ms.Motor(R, L, lam, w=w)
    fw = ms.Firmware(ms.amps_to_units(60))
    fw.pi_iq.gp, fw.pi_iq.gi = g
    fw.pi_id.gp, fw.pi_id.gi = g
    fw.tuned = tuned
    fw.dth_acc = int(w * ms.TS / math.pi * 2 ** 31)
    fw.pi_iq.integral = (su * u0) << fw.pi_iq.shift
    fw.pi_iq.out = (su * u0) << fw.pi_iq.shift
    return ms.run(m, fw, seconds, lambda t: ms.amps_to_units(amps) if t >= t0 else 0, vbat=VBAT,
                  current_sign=sign, angle_offset=off, log_every=ms.TS)


def speeds(motor, variants, fracs=(0.0, 0.25, 0.5, 0.65, 0.75, 0.85), amps=20, gains=None):
    """one motor from standstill towards the no load speed: overshoot over the final current, final current,
    lowest current after the step (regen dip), current before the step (should be 0)"""
    n, R, L, lam = motor
    sign, off, dirn = convention(R, L, lam)
    w_base = (VBAT / math.sqrt(3)) / lam
    g = gains or mo_gains(R, L)
    res = []
    for label, cfg in variants:
        for k, v in cfg.items():
            setattr(ms, k, v)
        out = []
        for frac in fracs:
            t0 = 0.008
            rows = at_speed(R, L, lam, g, dirn * frac * w_base, sign, off, amps, t0=t0)
            pre = [dirn * r["iq_true"] for r in rows if t0 - 0.002 < r["t"] < t0]
            iq = [dirn * r["iq_true"] for r in rows if r["t"] >= t0]
            end = [dirn * r["iq_true"] for r in rows if r["t"] > 0.045]
            e = sum(end) / len(end)
            over = max(0.0, (max(iq) - amps) / amps * 100)
            res.append((label, frac, over, e, min(iq[20:]), max(abs(x) for x in pre)))
            out.append(f"{frac:4.2f}: {over:5.1f}% end {e:5.1f} dip {min(iq[20:]):6.1f} pre {max(abs(x) for x in pre):4.1f}")
        print(f"{n} {label:26s} | " + " | ".join(out), flush=True)
    return res


def mid():
    motor = ("mid", 0.06, 0.08e-3, 0.005)
    if "--cvcr" in sys.argv:
        speeds(motor, [
            ("comp, cvcr q+ d-", dict(PWM_DELAY=True, DELAY_COMP=6, CVCR=(1, -1))),
            ("comp, cvcr q- d+", dict(PWM_DELAY=True, DELAY_COMP=6, CVCR=(-1, 1))),
        ])
        return
    speeds(motor, [
        ("no delay (old sim)", dict(PWM_DELAY=False, DELAY_COMP=0, CVCR=0)),
        ("pwm delay, no comp", dict(PWM_DELAY=True, DELAY_COMP=0, CVCR=0)),
        ("pwm delay, comp 1.5", dict(PWM_DELAY=True, DELAY_COMP=6, CVCR=0)),
    ])


if "--mid" in sys.argv:
    mid()
    sys.exit()




NEW = dict(PI_ANTIWINDUP=True, PWM_DELAY=True, DELAY_COMP=5, CVCR=(1, -1))   # = the firmware
TODAY = dict(PI_ANTIWINDUP=False, PWM_DELAY=True, DELAY_COMP=0, CVCR=0)
MOTORS = [("geared", 0.30, 0.15e-3, 0.006), ("default", 0.15, 0.25e-3, 0.010),
          ("dd hub", 0.12, 0.45e-3, 0.025), ("mid", 0.06, 0.08e-3, 0.005)]


def all_motors():
    """today's firmware (500/20, no anti windup, no compensation) vs auto-tune + anti windup + delay compensation
    + complex vector regulator, standstill to beyond what 20 A can reach"""
    fracs = (0.0, 0.25, 0.5, 0.75, 0.9, 0.97)
    for m in MOTORS:
        if "--today" in sys.argv:
            speeds(m, [("today 500/20", TODAY)], fracs=fracs, gains=(500, 20))
        speeds(m, [("new", NEW)], fracs=fracs)


def robust():
    """the real delay is 1.0 or 1.5 FOC cycles (center aligned PWM, preload at each half period): compensation
    for 1.0 / 1.25 / 1.5 against both"""
    fracs = (0.25, 0.5, 0.75, 0.9)
    for m in (MOTORS[3], MOTORS[2]):
        for real, comps in ((1.0, (4, 6)), (True, (4, 6))):
            for comp in comps:
                if "--missing" in sys.argv and not (real is True and comp == 4):
                    continue
                speeds(m, [(f"delay {1.0 if real == 1.0 else 1.5} comp {comp / 4}", dict(NEW, PWM_DELAY=real, DELAY_COMP=comp))],
                       fracs=fracs)


if "--robust" in sys.argv:
    robust()
    sys.exit()
if "--all" in sys.argv:
    all_motors()
    sys.exit()


if __name__ == "__main__":
    main()
