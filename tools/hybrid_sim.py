"""Hall + observer hybrid (Src/main.c hybrid_angle / hybrid_slow, Src/sensorless.c hybrid_observe) on the motor simulation.

The user's motor: 53 mOhm, 71 uH (motor learning), flux ~0.0146 Wb (scope capture: 16 V back-EMF at 175 Hz el).
  --acc g1,g2   accuracy of the observer running alongside the halls (passive), by speed and current, per gamma
  --lam g       the same with 0.8x / 1.25x flux
  --hyb         hybrid: flux + offset learning on the halls, switching, hall loss at speed and at low speed
"""
import math
import sys

import motor_sim as ms

R, L, LAM = 0.053, 71e-6, 0.0146
VBAT = 38.0
OFF, DIR, SIGN = math.pi, 1, -1
SECONDS = 0.3
F_FOC = ms.F_FOC


def obs_params(gamma, lam=LAM, offset=2 ** 30):
    return dict(L=round(L * 2 ** 16 / 1.5), R=round(R * 2 ** 9 / 1.5), lam=round(lam * 256000), gamma=gamma, offset=offset)


def w_noload(lam=LAM):
    return (VBAT / math.sqrt(3)) / lam


def accuracy(gammas=(9, 11, 13), fracs=(0.05, 0.1, 0.2, 0.4, 0.7), amps_list=(5, 20, 30), lam_err=1.0):
    for g in gammas:
        for frac in fracs:
            out = []
            for amps in amps_list:
                m = ms.Motor(R, L, LAM, w=DIR * frac * w_noload())
                fw = ms.Firmware(ms.amps_to_units(60), sensorless=True, obs=dict(obs_params(g, LAM * lam_err), passive=True))
                fw.pi_iq.gp, fw.pi_iq.gi = 133, 6
                fw.pi_id.gp, fw.pi_id.gi = 133, 6
                rows = ms.run(m, fw, SECONDS, lambda t, a=amps: ms.amps_to_units(a), vbat=VBAT, current_sign=SIGN,
                              angle_offset=OFF)
                e = [r["obs_err"] for r in rows if r["t"] > SECONDS - 0.06]
                out.append(f"{amps:2d}A {sum(e) / len(e):6.1f} [{min(e):6.1f}..{max(e):6.1f}]")
            print(f"gamma {g:2d} speed {frac:4.2f} ({frac * w_noload() / 2 / math.pi:4.0f} Hz el) | " + " | ".join(out), flush=True)


# ------------------------------------------------------------------------------------------- port of the firmware
def hz(f):
    return int(f * 4294967296 // 15779)


HYB_ON, HYB_OFF, HYB_LOSS_MIN, HYB_LEARN = hz(50), hz(35), hz(25), hz(40)
DEG = 2 ** 32 / 360
HYB_AGREE, HYB_DISAGREE = int(20 * DEG), int(45 * DEG)
FLUX_K = 11090163           # 256 * 2^32 / (2 pi F_FOC): flux (observer units) = E_mV * FLUX_K / angle advance


def wrap(x):
    return ((int(x) + 2 ** 31) % 2 ** 32) - 2 ** 31


def set_gamma(flux):
    l2, g = flux * flux, 0
    while g < 30 and (l2 >> g) > 107:
        g += 1
    return g


class Hybrid:
    """main.c hybrid_angle() every FOC cycle, hybrid_slow() at 16 Hz. The observer is fw.obs (passive, offset 0)."""

    def __init__(self, fw, halls, r_obs, flux=0):
        self.fw, self.halls = fw, halls
        self.r_obs = r_obs
        self.flux = 0
        self.set_flux(flux)
        self.mode = 0
        self.off = 0
        self.learned = 0
        self.dth = 0
        self.obs_old = 0
        self.w = self.agree = self.bad = self.invalid = 0
        self.since_edge = 0
        self.ev_old = 0
        self.edges = 0
        self.prev = self.direction = None
        self.losses = 0
        self.slow_div = 0
        self.est = 0
        self.n = 0
        self.log = []
        self.lost_at = None        # simulated hall loss: from this time on the hall lines read 7, no edges

    def set_flux(self, f):
        self.flux = f
        o = self.fw.obs
        o.lam = f if f > 0 else 1
        o.gamma = set_gamma(f) if f > 0 else 30

    def hall_state(self, t):
        if self.lost_at is not None and t >= self.lost_at:
            return 7
        return 1 + self.halls.sector % 6 if self.halls.sector is not None else 1

    def angle(self, h, motor, fw, t, request=0):
        hl = self.halls
        moe = fw.moe
        obs = fw.obs.obs_angle if self.flux > 0 else 0
        o = wrap(obs + self.off)
        d = wrap(o - h)
        self.dth += (wrap(obs - self.obs_old) >> 8) - (self.dth >> 8)
        self.obs_old = obs
        ready = self.flux > 0 and self.learned >= 8192
        s = abs(self.dth) if (ready and moe) else 0
        st = self.hall_state(t)
        ev = hl.events
        if ev != self.ev_old:
            self.ev_old = ev
            self.since_edge = 0
            if self.mode >= 2:
                step = (st - self.prev) % 6 if self.prev else None
                self.edges = self.edges + 1 if step in (1, 5) and step == self.direction else 0
                self.prev, self.direction = st, step
        else:
            self.since_edge += 1
        if st in (0, 7):
            self.invalid += 1
            self.edges = 0
        else:
            self.invalid = 0
        if self.mode < 2:
            lost = self.invalid > 32 or (self.mode == 1 and s > HYB_OFF and self.since_edge * s > 2 ** 31)
            if lost:
                self.mode = 2 if self.mode == 1 and self.w == 256 and s > HYB_LOSS_MIN else 3
                self.edges = 0
                self.losses += 1
                self.log.append((t, "lost", self.mode))
        if self.mode == 0:
            self.agree = min(self.agree + 1, 65535) if (s > HYB_ON and not self.invalid and abs(d) < HYB_AGREE) else 0
            if self.agree >= 512:
                self.mode = 1
                self.bad = 0
                self.log.append((t, "observer", round(motor.w / 2 / math.pi)))
        elif self.mode == 1:
            self.bad = self.bad + 1 if abs(d) > HYB_DISAGREE else 0
            if s < HYB_OFF or self.bad > 512:
                self.mode = 0
                self.agree = self.bad = 0
                self.log.append((t, "halls", round(motor.w / 2 / math.pi)))
        elif self.mode == 2:
            if s < HYB_LOSS_MIN:
                self.mode = 3
                self.edges = 0
                self.log.append((t, "lost, stop", round(motor.w / 2 / math.pi)))
            elif self.edges >= 12 and self.invalid == 0:
                self.mode = 1
                self.bad = 0
                self.log.append((t, "halls back", round(motor.w / 2 / math.pi)))
        if self.mode == 3:
            fw.moe = False
            moe = False
            if self.edges >= 12 and not request and not self.since_edge:
                self.mode = 0
                self.agree = 0
                self.log.append((t, "halls valid again", 0))
        if self.mode == 2:
            self.w = 256
        elif self.mode == 1:
            self.w = min(self.w + 1, 256)
        elif self.w:
            self.w -= 1
        if not moe:
            self.w = 0
            if self.mode == 1:
                self.mode, self.agree = 0, 0
            if self.mode == 2:
                self.mode = 3
        # offset learning on the halls
        if (self.mode < 2 and moe and self.flux > 0 and abs(self.dth) > HYB_LEARN and abs(fw.dth) > HYB_LEARN
                and not hl.overflow and self.invalid == 0):
            self.off = wrap(self.off + (wrap(h - o) >> 11))
            self.learned = min(self.learned + 1, 65535)
        self.slow_div += 1
        if self.slow_div >= 986:                          # 16 Hz loop
            self.slow_div = 0
            self.slow(fw)
        return o if self.w == 256 else wrap(h + (d >> 8) * self.w)

    def slow(self, fw):
        dth = abs(fw.dth)
        if not fw.moe or self.mode >= 2 or dth < HYB_LEARN or self.halls.overflow:
            return
        uq, iq = fw.u_q, fw.i_q
        if uq < 0:
            uq, iq = -uq, -iq
        r_mohm = self.r_obs * 1500 // 512
        e = (uq * fw.vbat_raw * ms.CAL_V) // 3511 - (r_mohm * iq * ms.CAL_I) // 1000
        if e <= 0:
            return
        f = (e * FLUX_K) // dth
        f -= f >> 4
        self.est = f if not self.n else self.est + ((f - self.est) >> 3)
        self.n = min(self.n + 1, 255)
        if self.n >= 16 and abs(self.est - self.flux) > (self.flux >> 5):
            self.set_flux(self.est)
            self.log.append((None, "flux", self.est))


class LossHalls(ms.Halls):
    """hall model with an edge counter; after lost_at no more edges (connector pulled: all lines high)"""

    def __init__(self, off):
        super().__init__(off)
        self.events = 0
        self.lost_at = None
        self.t = 0.0

    def update(self, theta, dt):
        self.t += dt
        if self.lost_at is not None and self.t >= self.lost_at:
            self.t_since += dt
            return
        old = self.sector
        super().update(theta, dt)
        if self.sector != old:
            self.events += 1


def hybrid_run(profile, amps_fn, seconds, lost_at=None, flux0=0, label=""):
    """profile(t) -> electrical speed in Hz (motor speed forced), amps_fn(t) -> q current request"""
    m = ms.Motor(R, L, LAM, w=DIR * profile(0) * 2 * math.pi)
    obs = obs_params(30, lam=0, offset=0)
    obs["lam"] = 1
    fw = ms.Firmware(ms.amps_to_units(60), sensorless=True, obs=dict(obs, passive=True))
    fw.pi_iq.gp, fw.pi_iq.gi = 133, 6
    fw.pi_id.gp, fw.pi_id.gi = 133, 6
    fw.tuned = True
    halls = LossHalls(int(OFF / math.pi * 2 ** 31))
    halls.lost_at = lost_at
    hyb = Hybrid(fw, halls, obs["R"], flux0)
    hyb.lost_at = lost_at
    stats = []

    def hook(theta, motor, fw_, t):
        motor.w = DIR * profile(t) * 2 * math.pi
        a = hyb.angle(theta, motor, fw_, t, amps_fn(t))
        true = wrap(int(motor.theta / math.pi * 2 ** 31) + int(OFF / math.pi * 2 ** 31))
        stats.append((t, hyb.mode, wrap(a - true) / DEG, wrap(theta - true) / DEG, motor.iq, motor.id))
        return a

    ms.run(m, fw, seconds, lambda t: ms.amps_to_units(amps_fn(t)), vbat=VBAT, current_sign=SIGN, angle_offset=OFF,
           angle_mode="halls", halls=halls, angle_hook=hook, log_every=1.0)
    print(f"--- {label}: true flux {round(LAM * 256000)}, learned {hyb.flux}, gamma {fw.obs.gamma}, offset "
          f"{hyb.off / DEG:.1f} deg, losses {hyb.losses}")
    for e in hyb.log:
        if e[1] != "flux":
            print(f"    t {e[0]:.3f} s  {e[1]}  ({e[2]})")
    # error / current per 50 ms window
    win = 0.05
    k = 0
    while k * win < seconds:
        seg = [x for x in stats if k * win <= x[0] < (k + 1) * win]
        k += 1
        if not seg:
            continue
        modes = sorted(set(x[1] for x in seg))
        ae = [abs(x[2]) for x in seg]
        iq = [x[4] for x in seg]
        idd = [abs(x[5]) for x in seg]
        print(f"    {seg[0][0]:5.2f}s {profile(seg[0][0]):5.0f} Hz el mode {modes}  angle err max {max(ae):5.1f} mean "
              f"{sum(ae) / len(ae):5.1f} deg  iq {min(iq):6.1f}..{max(iq):6.1f} A  |id| max {max(idd):5.1f} A")
    return hyb


def hyb_tests():
    ramp = lambda t: min(150, 5 + 300 * t)          # 5 .. 150 Hz el in 0.5 s
    hybrid_run(ramp, lambda t: 20, 1.2, label="accelerate 5 -> 150 Hz el, 20 A, nothing learned yet")
    f0 = round(LAM * 256000 * 15 / 16)
    hybrid_run(lambda t: 120, lambda t: 20, 0.8, lost_at=0.6, flux0=f0, label="120 Hz el, halls lost at 0.6 s")
    dec = lambda t: 120 if t < 0.6 else max(0, 120 - 400 * (t - 0.6))
    hybrid_run(dec, lambda t: 20, 1.0, lost_at=0.6, flux0=f0, label="halls lost at 0.6 s, slowing down to 0")
    hybrid_run(lambda t: 30, lambda t: 20, 0.8, lost_at=0.6, flux0=f0, label="30 Hz el (halls only), halls lost")
    dec2 = lambda t: 150 if t < 0.6 else max(10, 150 - 300 * (t - 0.6))
    hybrid_run(dec2, lambda t: 25, 1.1, flux0=f0, label="150 -> 10 Hz el, halls ok (back to the halls)")


if __name__ == "__main__":
    if "--acc" in sys.argv:
        accuracy(gammas=[int(g) for g in sys.argv[sys.argv.index("--acc") + 1].split(",")])
    if "--lam" in sys.argv:
        for k in (0.8, 1.25):
            print("flux error x", k)
            accuracy(gammas=(int(sys.argv[-1]),), lam_err=k)
    if "--hyb" in sys.argv:
        hyb_tests()
