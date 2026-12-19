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
            raise ValueError("Missing scope or last_flashed.elf")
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


def simulate(v, phase, battery, auto=False, full_voltage=None):
    """Fixed electrical speed, optional angle step, no hardware access."""
    r, l, flux = v['R']/1000, v['L']/1e6, v['Flux']/1000
    volts, hz = v['V'], v['Hz']
    if r*ms.TS/(8*l) > .5:
        raise ValueError("R/L is too high for the model integration step")
    p, i = mo_gains(r,l,max(volts,full_voltage or volts)) if auto else (int(v['Kp']),int(v['Ki']))
    limit = ms.amps_to_units(phase)
    oc = max(500,min(1950,limit*3//2))
    if v['A'] > phase:
        raise ValueError("Current request exceeds profile phase limit")
    fw = ms.Firmware(limit, round(battery*1000), vbat_raw=round(volts*1000/ms.CAL_V))
    fw.tuned = True
    motor = ms.Motor(r,l,flux,w=2*math.pi*hz)
    for pi in [fw.pi_iq, fw.pi_id]:
        pi.gp, pi.gi = p,i
    start = min(ms.U_MAX,round(motor.w*flux*3511/volts))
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
    for k in range(-round(.035/ms.TS), round((.09+ramp*.001)/ms.TS)):
        t = k*ms.TS*1000
        request = min(target,(step*(k+1))>>16) if k >= 0 else 0
        currents = motor.phase_currents()
        a,b = (ms.adc_counts(x,-1) for x in currents[:2])
        peak = max(abs(a),abs(b),abs(a+b))
        count = count+1 if peak > oc else 0
        if k >= -round(.035/ms.TS):
            results.append(dict(ms=t, request=request*.038, Iq=fw.i_q*.038, Id=fw.i_d*.038,
                                phase=max(map(abs,currents)), ADC=peak*.038, limit=oc*.038,
                                battery=fw.battery_current/1000, duty=fw.u_abs/20))
        if count >= 4:
            trip = t
            break
        theta = ms.wrap32(int(motor.theta/math.pi*2**31)+2**31+
                          (round(v['Angle']/180*2**31) if k>=0 else 0))
        fw.i_q_setpoint = request
        prev = fw.switchtime[:]
        fw.foc(a,b,theta)
        x,y,z = ms.leg_voltages(prev,volts)
        motor.step((2*x-y-z)/3,(y-z)/math.sqrt(3),ms.TS)
    # Preserve the pre-trigger history even for trips before the step.
    if trip is None or trip >= 0:
        results = [r for r in results if r["ms"] >= -5]
    return results, (p,i), trip
