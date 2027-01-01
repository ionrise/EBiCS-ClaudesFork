"""Lishui scope transport, capture format and offline PI bench."""
import csv
import math
import struct
import sys
import tempfile
import time
from pathlib import Path

import ebics_core as core
from diag_dump import EVENTS, SCOPE_STATES

if not getattr(sys, 'frozen', False):
    sys.path.insert(0, str(core.REPO / "tools"))
import motor_sim as ms
from current_tune_sim import mo_gains

FIELDS = ["sample", "i_q", "i_d", "mode", "hall", "weight_pct", "angle_deg"]
CLASSIC = ["sample", "i_q", "i_d", "u_q", "angle_deg"]


def decode(data, pos, hybrid, count=256):
    if len(data) != 2048 or not 0 <= pos < 256:
        raise ValueError("Invalid scope buffer")
    rows = []
    for k in range(count):
        q, d, z, angle = struct.unpack_from("<hhhh", data, ((pos+k) % 256)*8)
        aux = [z >> 12, (z >> 8) & 7, (z & 255)*100/128] if hybrid else [z]
        rows.append(dict(zip(FIELDS if hybrid else CLASSIC, [k-64, q, d, *aux, angle*180/32768])))
    return rows


def save_csv(path, rows):
    with open(path, "w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def read_csv(path, decim, cal):
    with open(path, encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if not any(set(fields) <= set(reader.fieldnames or []) for fields in (FIELDS, CLASSIC)):
            raise ValueError("Expected a Lishui diag_dump or scope CSV.")
        rows = []
        for i, row in enumerate(reader):
            r = {k:float(v) for k,v in row.items()}
            if i >= 256 or r['sample'] != i-64 or not all(math.isfinite(x) and abs(x)<1e7 for x in r.values()):
                raise ValueError("Invalid scope sample")
            rows.append(r)
    if len(rows) < 2:
        raise ValueError("Empty capture")
    decim, cal = rows[0].get('decim', decim), rows[0].get('mA_count', cal)
    return scaled(rows, decim, cal)


def scaled(rows, decim, cal):
    if not 1 <= decim <= 255 or not 0 < cal <= 1000:
        raise ValueError("Check sample interval and current scale")
    return [dict(r, decim=decim, mA_count=cal, ms=r["sample"]*decim*ms.TS*1000,
                 Iq=r["i_q"]*cal/1000, Id=r["i_d"]*cal/1000) for r in rows]


def verify(st, elf):
    # Never use addresses from a different build for SWD commands.
    b = elf.read_bytes()
    if b[:6] != b'\x7fELF\x01\x01':
        raise ValueError("Expected a 32-bit ARM ELF")
    ph = struct.unpack_from('<I', b, 28)[0]
    size, n = struct.unpack_from('<HH', b, 42)
    for k in range(n):
        typ, off, va, pa, length = struct.unpack_from('<5I', b, ph+k*size)
        if typ == 1 and va == pa == 0x08000000 and 1024 <= length <= 30464:
            with tempfile.TemporaryDirectory() as d:
                out = Path(d)/'read.bin'
                rc, _ = st._cube(["-c", "port=SWD", "mode=HOTPLUG", st.LIVE_FREQ,
                                  "-u", hex(pa), str(length), str(out)], timeout=25)
                if rc or not out.exists():
                    raise OSError(st.last_error or "Cannot read controller flash")
                if out.read_bytes() != b[off:off+length]:
                    raise ValueError("Firmware mismatch. Select the matching last_flashed.elf.")
                return
    raise ValueError("Missing Lishui flash segment")


def acquire(st, cmd, decim, cal):
    sy = core.read_symbols(core.FLASHED_ELF)
    keys = dict(ui8_scope_state=1, ui8_scope_cause=1, ui8_scope_decim=1, ui8_scope_cmd=1,
                ui16_scope_pos=2, i16_scope=2048)
    for name, length in keys.items():
        a, n = sy.get(name, (0,0))
        if n != length or not 0x20000000 <= a <= 0x20002800-n:
            return "Oscilloscope is not in this firmware", decim, None, []
    verify(st, core.FLASHED_ELF)
    hybrid = "ui8_hyb_dbg" in sy
    def read(names):
        mem = st.read([sy[k] for k in names])
        if not mem:
            raise OSError(st.last_error or "ST-Link read failed")
        try:
            return {k:bytes(mem[sy[k][0]+j] for j in range(sy[k][1])) for k in names}
        except KeyError:
            raise OSError("Incomplete ST-Link data")
    def header():
        h = read(list(keys)[:-1])
        return tuple(int.from_bytes(x,"little") for x in h.values())
    state, cause, rate, pending, pos = header()
    if state > 3 or rate == 0 or pos >= 256:
        raise ValueError("Invalid scope header")
    if cmd:
        if pending or state == 2 or (cmd == 2 and state != 1):
            raise ValueError("Read status first. Manual trigger requires an armed scope.")
        if cmd == 1 and rate != decim:
            # Stop before changing decimation so a frame never mixes rates.
            st.write8(sy["ui8_scope_cmd"][0], 3)
            time.sleep(.08)
            if header()[0] != 0:
                raise OSError("Scope did not stop")
            if not st.write8(sy["ui8_scope_decim"][0], decim) or header()[2] != decim:
                raise OSError("Sample interval change failed")
        st.write8(sy["ui8_scope_cmd"][0], cmd)
        time.sleep(.1)
        state, cause, rate, pending, pos = header()
        if pending or (cmd == 1 and state not in (1,2,3)) or (cmd == 2 and state not in (2,3)):
            raise OSError("Scope command not confirmed")
    why = "Hall loss" if hybrid and cause == 10 else EVENTS.get(cause, str(cause))
    label = f"{SCOPE_STATES[state].upper()}   /   {256*rate*ms.TS*1000:.1f} ms"
    rows = None
    if state >= 2:
        label += "   /   " + why
        remaining = 0
        if state == 2:
            if sy.get("ui16_scope_post", (0,0))[1] != 2:
                return label+"   /   Awaiting samples", rate, None, []
            remaining = int.from_bytes(read(["ui16_scope_post"])["ui16_scope_post"], "little")
            if not 1 <= remaining <= 192:
                raise OSError("Capture advancing. Read again.")
            label += f"   /   Partial, {256-remaining} samples"
        data = read(["i16_scope"])["i16_scope"]
        if header() != (state,cause,rate,pending,pos):
            raise OSError("Capture changed during read. Read again.")
        rows = scaled(decode(data, (pos+remaining)%256, hybrid, 256-remaining), rate, cal)
    trips = []
    if sy.get("i16_oc_input",(0,0))[1] == 36 and "ui8_oc_trips" in sy:
        d = read(["ui8_oc_trips","i16_oc_input"])
        for j in range(min(3,d["ui8_oc_trips"][0])):
            raw, filt, mapped, iq, cycles, idle = struct.unpack_from('<HHHhHH', d['i16_oc_input'], j*12)
            trips.append(f"#{j+1}   ADC {raw}   filtered {filt}   idle {idle}   throttle {mapped*cal/1000:.2f} A   PI {iq*cal/1000:.2f} A   PWM {cycles}")
    return label, rate, rows, trips


def operating_point(v):
    """Steady-state phase peak voltage at requested Iq, Id=0. Electrical Hz."""
    ri = v["R"]*.001*v["A"]
    li = v["L"]*1e-6*v["A"]
    flux = v["Flux"]*.001
    w = 2*math.pi*v["Hz"]
    available = ms.U_MAX*v["V"]/3511
    needed = math.hypot(w*li,ri+w*flux)
    a = li*li+flux*flux
    b = ri*flux
    c = ri*ri-available*available
    fmax = 0 if c>=0 else (-c/(math.sqrt(b*b-a*c)+b))/(2*math.pi)
    return needed,available,fmax


class AngleTracker:
    """Predict in wrapped Q31 and correct phase and speed each FOC period."""
    def __init__(self, phase, speed):
        self.phase, self.speed = phase, speed

    def update(self, raw):
        pred = ms.wrap32(self.phase + self.speed)
        err = ms.wrap32(raw - pred)
        self.speed = max(-268435456, min(268435456, self.speed + (err >> 11)))
        self.phase = ms.wrap32(pred + (err >> 5))
        return self.phase


TRIP107 = dict(V=33.8, R=55, L=71, Flux=11.06, Kp=107, Ki=6, Ramp=300, A=15.2, Hz=306, Angle=0)


def trip_ripple():
    """Estimated angle ripple, not a measured rotor error. 64 pre-trip samples."""
    rows = read_csv(Path(__file__).with_name("trip107.csv"), 8, 38)
    angles = [0]
    for a,b in zip(rows, rows[1:]):
        angles.append(angles[-1] + (b["angle_deg"]-a["angle_deg"]) % 360)
    # Remove local rotation with a centered 7-point average. Interpolate
    # to FOC rate and fade in over 14 scope intervals to avoid an angle step.
    res = [angles[j]-sum(angles[j-3:j+4])/7 for j in range(3,len(angles)-3)]
    return [round((a+(b-a)*i/8)*min(1,(8*j+i)/112)*2**32/360)
            for j,(a,b) in enumerate(zip(res,res[1:])) for i in range(8)]


# Idle calibration from the saved 38 mA/count Lishui board.
OFFSETS = (1011,1040,1061)

def board_sample(currents, switches, offsets=OFFSETS):
    a,b,c = switches
    state = 1 if c>=max(a,b) else (2 if a>b else 3)
    pair = ((0,1),(2,1),(0,2))[state-1]
    raw = [max(0,min(4095,offsets[i]-round(currents[i]*1000/38))) for i in pair]
    x,y = (v-offsets[i] for v,i in zip(raw,pair))
    return (-x-y if state==2 else x, -x-y if state==3 else y,
            min(raw)<17 or max(raw)>4078, state)

def oc_step(peak,rail,limit,count,trip=989):
    # Hall 1.8 raw hardware rails and peak current are immediate.
    return 0,"ADC rail" if rail else "Peak" if peak>min(989,trip) else ""

def board_options(s):
    if not core.hall_ion(s):
        return None
    _,values=core.settings_block_values(s)
    return dict(trip=min(989,round((s.get("abs_current_a") or 48)*1000)//38),fw_current_max=values["fw_current_max"],fw_battery_ma=values["fw_battery_current_max"],
                fw_pct=values["fw_voltage_pct"],fw_ramp_ms=values["fw_ramp_ms"],
                fw_erpm=int(s.get("fw_erpm",0)) or 10800)

def setup_model(limit,battery,volts,options):
    opts=dict(options or {})
    trip=opts.pop("trip",989)
    cap=opts.pop("fw_erpm",0)
    fw=ms.Firmware(limit,round(battery*1000),vbat_raw=round(volts*1000/ms.CAL_V),**opts)
    fw.trip=trip
    if options is not None:
        fw.configure_hall(opts.get("fw_pct",90))
    fw.fw_erpm=cap
    return fw

def simulate(v, phase, battery, auto=False, full_voltage=None, replay=False, legacy=False, options=None):
    """Fixed electrical speed, optional angle step, no hardware access."""
    r, l, flux = v['R']/1000, v['L']/1e6, v['Flux']/1000
    volts, hz = v['V'], v['Hz']
    if r*ms.TS/(8*l) > .5:
        raise ValueError("R/L is too high for the model integration step")
    p, i = mo_gains(r,l,max(volts,full_voltage or volts)) if auto else (int(v['Kp']),int(v['Ki']))
    limit = ms.amps_to_units(phase)
    if options is not None:
        limit=min(973,limit)
    if v['A'] > phase:
        raise ValueError("Current request exceeds profile phase limit")
    fw = setup_model(limit,battery,volts,options)
    oc=fw.trip
    fw.tuned = True
    fw.vector_aw = not legacy
    fw.guard = not legacy
    motor = ms.Motor(r,l,flux,w=2*math.pi*hz)
    for pi in [fw.pi_iq, fw.pi_id]:
        pi.gp, pi.gi = p,i
    start = min(fw.u_max,round(motor.w*flux*3511/volts))
    fw.pi_iq.integral = fw.pi_iq.out = start << fw.pi_iq.shift
    fw.dth_acc = round(hz*ms.TS*2**32)
    # The model starts already spinning. Seed the previous PWM vector as
    # well as the PI integral. An all-neutral first PWM period brakes the motor.
    sine,cosine = ms.sin_cos_q31(ms.wrap32(2**31+(fw.dth_acc>>2)))
    fw.svpwm(*ms.inv_park_q31(0,start,-sine,cosine))
    fw.u_q = start
    fw.u_abs = start
    ramp = int(v['Ramp'])
    step = max(1,(limit<<16)//(ramp*16)) if ramp else limit<<16
    target = ms.amps_to_units(v['A'])
    results = []
    count = 0
    trip = None
    # Pre-roll at zero torque, then a current request and optional rotor angle error.
    ripple = trip_ripple() if replay else []
    start_k = round((.05+ramp*.001)/ms.TS)
    end_k = start_k+len(ripple) if replay else round((.09+ramp*.001)/ms.TS)
    tracker = AngleTracker(ms.wrap32(2**31-fw.dth_acc), fw.dth_acc)
    ramp16=0
    for k in range(-round(.035/ms.TS), end_k):
        t = k*ms.TS*1000
        request = min(target,(step*(k+1))>>16) if k >= 0 else 0
        currents = motor.phase_currents()
        a,b,rail,channel = board_sample(currents,fw.switchtime)
        fw.hall_rpm=round(abs(motor.w)*30/math.pi)
        peak = max(abs(a),abs(b),abs(a+b))
        count,cause=oc_step(peak,rail,limit,count,fw.trip)
        if fw.hall_board and k>=0 and step:
            ramp16=min(target<<16,ramp16+step)
            request=ramp16>>16
        if k >= -round(.035/ms.TS):
            results.append(dict(ms=t, request=request*.038, Iq=fw.i_q*.038, Id=fw.i_d*.038,
                                phase=max(map(abs,currents)), ADC=peak*.038, limit=oc*.038,cause=cause,pair=channel,weakening=-fw.fw_id*.038,command=fw.pi_iq.setpoint*.038,
                                battery=fw.battery_current/1000, duty=100*fw.u_abs/fw.u_max))
        if cause:
            trip = t
            break
        theta = ms.wrap32(int(motor.theta/math.pi*2**31)+2**31)
        if replay:
            if k >= start_k:
                theta = ms.wrap32(theta+ripple[k-start_k])
            if not legacy:
                theta = tracker.update(theta)
        if k >= 0:
            theta = ms.wrap32(theta+round(v['Angle']/180*2**31))
        fw.i_q_setpoint = request
        prev = fw.switchtime[:]
        fw.foc(a,b,theta)
        if fw.hall_board and request!=fw.pi_iq.setpoint:
            ramp16=fw.pi_iq.setpoint<<16
        x,y,z = ms.leg_voltages(prev,volts)
        motor.step((2*x-y-z)/3,(y-z)/math.sqrt(3),ms.TS)
    # Preserve the pre-trigger history even for trips before the step.
    if replay:
        if k >= start_k:
            results = results[-(k-start_k+1):]
        for row in results:
            row["ms"] -= start_k*ms.TS*1000
        if trip is not None:
            trip -= start_k*ms.TS*1000
    elif trip is None or trip >= 0:
        results = [r for r in results if r["ms"] >= -5]
    return results, (p,i), trip

TRIP376 = dict(V=36, R=55, L=71, Flux=11.06, Kp=107, Ki=6, Ramp=300, A=28, Hz=376, Angle=0)


def scope376():
    """Average electrical speed in the first and last 16 samples before OC."""
    rows = read_csv(Path(__file__).with_name("trip376.csv"), 8, 38)
    def rate(group):
        delta = sum((b["angle_deg"]-a["angle_deg"]) % 360 for a,b in zip(group,group[1:]))
        return delta*1000/(360*(group[-1]["ms"]-group[0]["ms"]))
    return rate(rows[:16]), rate(rows[-16:])


def run376(free=False, guard=True, bus=36, flux=11.06, inertia=4.8e-5, fw_settings=None, profile=None, inputs=None, reapply=False):
    """Hybrid 107/6, 28/18 A. Fit only the end of the imposed ramp to the scope.
    Free wheel uses estimated electrical inertia, no external load or imposed final speed.
    Hall angle is ideal during spin-up. Observer blend timing and offset are estimates.
    """
    v=inputs or TRIP376
    phase,bat,gains=737,18000,(107,6)
    if profile is not None:
        phase=min(973,ms.amps_to_units(profile["phase_current_a"]))
        bat=round(profile["battery_current_a"]*1000)
        gains=int(v["Kp"]),int(v["Ki"])
        bus,flux=v["V"],v["Flux"]
        if fw_settings is None:
            fw_settings=board_options(profile)
    fw=setup_model(phase,bat/1000,bus,fw_settings)
    fw.guard, fw.vector_aw, fw.tuned = guard, True, True
    for pi in (fw.pi_iq,fw.pi_id):
        pi.gp,pi.gi = gains
    motor = ms.Motor(v["R"]/1000,v["L"]/1e6,flux*.001,w=80*2*math.pi)
    if motor.R*ms.TS/(8*motor.L)>.5:
        raise ValueError("R/L is too high for the model integration step")
    ramp=int(v["Ramp"])
    step=max(1,(phase<<16)//(ramp*16)) if ramp else phase<<16
    ramp16=0
    start = min(fw.u_max,round(motor.w*motor.lam*3511/bus))
    fw.pi_iq.integral = fw.pi_iq.out = start << 10
    fw.dth_acc = round(80*ms.TS*2**32)
    sine,cosine = ms.sin_cos_q31(ms.wrap32(2**31+(fw.dth_acc>>2)))
    fw.svpwm(*ms.inv_park_q31(0,start,-sine,cosine))
    obs = ms.Sensorless(dict(L=3,R=19,lam=2832,gamma=17,offset=0,passive=True))
    track = AngleTracker(0,0)
    first,last = scope376()
    # Averages are 48 scope intervals apart. Extend the fitted slope to 376 Hz.
    ua = ub = th = oc = 0
    results = []
    trip = None
    duration=15000 if free else 10600
    if profile is not None and free:
        duration=max(duration,round((.6+(ramp+fw.fw_ticks/16)/1000)/ms.TS))
    for k in range(duration):
        if free:
            if k == 1600:
                motor.J = inertia
                # Reapply scenario has explicit drag equivalent to 1 A q current.
                # A frictionless motor at the voltage ceiling may never slow.
                if reapply:
                    motor.load=1.5*motor.lam
        else:
            t = max(0,k-1600)*ms.TS
            hz = 80+(first-80)*t/.368 if t < .368 else first+(last-first)*(t-.368)/(48*8*ms.TS)
            motor.w = 2*math.pi*min(376,hz)
        currents = motor.phase_currents()
        a,b,rail,channel = board_sample(currents,fw.switchtime)
        fw.hall_rpm=round(abs(motor.w)*30/math.pi)
        peak = max(abs(a),abs(b),abs(a+b))
        oc,cause=oc_step(peak,rail,phase,oc,fw.trip)
        stamp = (k-1500)*ms.TS*1000
        results.append(dict(ms=stamp, Hz=motor.w/(2*math.pi), request=fw.i_q_setpoint*.038,
                            command=fw.pi_iq.setpoint*.038, Iq=fw.i_q*.038, Id=fw.i_d*.038,
                            vector=.038*math.hypot(fw.i_d,fw.i_q), phase=max(map(abs,currents)),
                            ADC=peak*.038, limit=fw.trip*.038,cause=cause,pair=channel,weakening=-fw.fw_id*.038, battery=fw.battery_current/1000, duty=100*fw.u_abs/fw.u_max))
        if cause:
            trip = stamp
            break
        ideal = ms.wrap32(int(motor.theta/math.pi*2**31)+2**31)
        weight = max(0,min(256,k-1000))
        theta = ms.wrap32(ideal+((ms.wrap32(th-ideal)>>8)*weight))
        if profile is None:
            fw.i_q_setpoint = max(0,min(737,((k-1500)*10062)>>16))
        else:
            released=reapply and duration//2<=k<duration//2+round(.12/ms.TS)
            target=0 if k<1500 or released else min(phase,ms.amps_to_units(v["A"]))
            ramp16=min(target<<16,ramp16+step)
            fw.i_q_setpoint=ramp16>>16
        prev = fw.switchtime[:]
        fw.tracker_rate = track.speed if weight == 256 else 0
        fw.foc(a,b,theta)
        if profile is not None and fw.i_q_setpoint!=fw.pi_iq.setpoint:
            ramp16=fw.pi_iq.setpoint<<16
        if k%64==0:
            obs.sin_delay,obs.cos_delay = ms.sin_cos_q31((59652323*16*abs(fw.dth))>>32)
        ac,bc = ms.park_q31(*ms.clarke_q31(a,b),obs.sin_delay,obs.cos_delay)
        ea,eb = obs.observer((ua*fw.vbat_raw*obs.obs_cal_v)>>11,(-ub*fw.vbat_raw*obs.obs_cal_v)>>11,
                             -ac*38*256,-bc*38*256)
        th = ms.wrap32(track.update(ms.atan2_q31(ea,-eb))+round(92.05/360*2**32))
        s,c = ms.sin_cos_q31(theta)
        ua,ub = ms.inv_park_q31(fw.u_d,fw.u_q,-s,c)
        x,y,z = ms.leg_voltages(prev,bus)
        motor.step((2*x-y-z)/3,(y-z)/math.sqrt(3),ms.TS)
    return results,gains,trip
