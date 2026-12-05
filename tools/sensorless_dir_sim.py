"""
Sensorless start direction test (host side): does the motor ever turn against the requested direction?

Runs the firmware port of tools/motor_sim.py (open loop start, observer, hand-over) from standstill against a
motor with friction and inertia, sweeping the rotor's start angle, the load, the inertia, the current and wrong
observer parameters (motor detect / settings not matching the motor). Records the largest backward travel of the
rotor (electrical degrees) and the direction it ends up turning.

Usage:  python tools/sensorless_dir_sim.py [--quick] [--legacy-start]
Part of EBiCS, GPL v3 or later.
"""

import math
import sys
import itertools
from multiprocessing import Pool

import motor_sim as ms

R, L, LAM = 0.15, 0.25e-3, 0.010
W_NOLOAD = (36.0 / math.sqrt(3)) / LAM
OFF = math.pi          # firmware frame = rotor + 180 deg (see motor_sim section 7)
SIGN = None            # current sign, from the convention check


class TrackedMotor(ms.Motor):
    """Motor that also keeps the unwrapped rotor position (electrical radians)."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.pos = 0.0
        self.back_max = 0.0     # largest backward travel from the furthest point reached forward

    def step(self, v_alpha, v_beta, dt, n=8):
        w0 = self.w
        super().step(v_alpha, v_beta, dt, n)
        self.pos += 0.5 * (w0 + self.w) * dt


def convention():
    for sign in (-1, 1):
        for off in (0.0, math.pi):
            m = ms.Motor(R, L, LAM, w=0.0)
            fw = ms.Firmware(ms.amps_to_units(60))
            rows = ms.run(m, fw, 0.15, lambda t: ms.amps_to_units(10), current_sign=sign, angle_offset=off)
            s = ms.summary(rows, 0.1, ("iq_true", "id_true"))
            if abs(abs(s["iq_true"][1]) - 10) < 1.5 and abs(s["id_true"][1]) < 1.5 and s["iq_true"][2] - s["iq_true"][0] < 2:
                return sign
    raise SystemExit("no stable convention")


def one(case):
    sign, theta0_deg, load, J, amps, mis, direction, seconds, safe = case
    ms.FINDINGS.clear()
    obs = dict(L=round(L * 2 ** 16 / 1.5 * mis[0]), R=round(R * 2 ** 9 / 1.5 * mis[1]),
               lam=round(LAM * 256000 * mis[2]), gamma=13, offset=2 ** 30,
               motor_dir=direction, safe=safe)
    m = TrackedMotor(R, L, LAM, J=J, load=load, w=0.0, theta=math.radians(theta0_deg))
    fw = ms.Firmware(ms.amps_to_units(30), sensorless=True, obs=obs)
    sp = direction * ms.amps_to_units(amps)
    n = int(seconds / ms.TS)
    peak = 0.0          # furthest travel in the requested direction
    back = 0.0          # largest backward travel from that point
    first_back = 0.0    # backward travel before the rotor first got 360 deg forward
    handovers = 0
    was_running = 0
    pos_tail = None
    driven = 0.0        # backward travel while the motor pushes the rotor backwards (current, torque along the motion)
    for k in range(n):
        fw.i_q_setpoint = sp
        ia, ib, ic = m.phase_currents()
        fw.dyn_adc_state()
        fw.foc(ms.adc_counts(ia, sign), ms.adc_counts(ib, sign), fw.obs.teta)
        legs = ms.leg_voltages(fw.switchtime, 36.0)
        mean = sum(legs) / 3
        va, vb, vc = (x - mean for x in legs)
        p0 = direction * m.pos
        m.step((2 / 3) * (va - 0.5 * vb - 0.5 * vc), (2 / 3) * (math.sqrt(3) / 2) * (vb - vc), ms.TS)
        p = direction * m.pos
        if p < p0 and m.iq * m.w > 0 and abs(m.iq) > 0.05:
            driven += p0 - p
        if p > peak:
            peak = p
        back = max(back, peak - p)
        if peak < 2 * math.pi:
            first_back = max(first_back, -p)
        if pos_tail is None and k * ms.TS >= seconds - 0.3:
            pos_tail = direction * m.pos
        if fw.obs.running and not was_running:
            handovers += 1
        was_running = fw.obs.running
    return dict(case=case, back_deg=math.degrees(back), driven_deg=math.degrees(driven), first_back_deg=math.degrees(first_back),
                end_speed=direction * m.w / W_NOLOAD, tail_deg=math.degrees(direction * m.pos - pos_tail), travel_deg=math.degrees(direction * m.pos),
                running=fw.obs.running, handovers=handovers,
                guard=getattr(fw.obs, "guard_trips", 0), findings=dict(ms.FINDINGS))


def main():
    quick = "--quick" in sys.argv
    sign = convention()
    thetas = range(0, 360, 45 if quick else 30)
    loads = ((0.002, 2e-5), (0.08, 2e-5), (0.08, 1e-3), (0.2, 1e-3), (0.3, 1e-3))  # (friction, inertia)
    amps = (8, 20)
    mism = ((1, 1, 1), (1, 1.5, 0.8), (1, 0.6, 1.2), (2, 1, 1), (0.5, 1.3, 0.7))   # observer L, R, flux factors
    safe = "--legacy-start" not in sys.argv
    print("firmware:", "direction safety" if safe else "legacy start (fixed hand-over time, no reverse guard)")
    cases = [(sign, th, ld, J, a, mi, d, 1.2, safe) for th, (ld, J), a, mi, d in
             itertools.product(thetas, loads, amps, mism, (1, -1))]
    if quick:
        cases = [c for c in cases if c[5] in mism[:3]]
    with Pool() as pool:
        res = pool.map(one, cases, chunksize=2)
    rev = lambda r: r["back_deg"] > 450 or r["tail_deg"] < -90
    bad = [r for r in res if rev(r)]
    print(f"{len(res)} starts, backward travel > 450 deg el or still moving backwards in the last 0.3 s: {len(bad)}")
    print(f"motor driving the rotor backwards: largest {max(r['driven_deg'] for r in res):.0f} deg el, "
          f"over 360 deg el in {sum(r['driven_deg'] > 360 for r in res)} starts")
    print(f"largest backward travel: {max(r['back_deg'] for r in res):.0f} deg el, "
          f"before the first forward turn: {max(r['first_back_deg'] for r in res):.0f} deg el")
    groups = {}
    for r in res:
        _, th, ld, J, a, mi, d, _s, _f = r["case"]
        key = (ld, J, a, mi)
        g = groups.setdefault(key, [0, 0, 0.0, 0.0, 0, 0])
        g[0] += 1
        g[1] += rev(r)
        g[2] = max(g[2], r["back_deg"])
        g[3] += r["end_speed"]
        g[4] += r["running"]
        g[5] += r["guard"]
    print(f"{'friction':>8} {'inertia':>8} {'A':>3} {'obs L/R/flux':>14}  starts  reverse  max back  mean end speed  running  guard stops")
    for (ld, J, a, mi), g in sorted(groups.items()):
        print(f"{ld:8.3f} {J:8.0e} {a:3d} {'/'.join(f'{x:g}' for x in mi):>14}  {g[0]:6d}  {g[1]:7d}  {g[2]:7.0f}d  "
              f"{g[3] / g[0] * 100:+13.1f}%  {g[4]:7d}  {g[5]:5d}")
    for r in bad[:12]:
        _, th, ld, J, a, mi, d, _s, _f = r["case"]
        print(f"  REVERSE: start {th:3d} deg, friction {ld}, J {J:g}, {a} A, obs {mi}, dir {d:+d}: back {r['back_deg']:.0f} deg, "
              f"last 0.3 s {r['tail_deg']:+.0f} deg, motor driven {r['driven_deg']:.0f} deg, guard stops {r['guard']}, handovers {r['handovers']}")
    f = {}
    for r in res:
        for k, v in r["findings"].items():
            f[k] = f.get(k, 0) + v
    print("findings:", f or "-")


if __name__ == "__main__":
    main()
