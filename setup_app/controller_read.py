"""Read active Lishui settings without resetting or changing the controller."""
import struct
import zlib
import ebics_core as core
from ion_lab import verify


def unpack(block, base, cal, sensorless):
    if len(block) != 256 or struct.unpack_from("<IHH",block) != (core.SETTINGS_MAGIC,1,256):
        raise ValueError("Unsupported controller settings format")
    if zlib.crc32(block[:252]) != int.from_bytes(block[252:],"little"):
        raise ValueError("Controller settings CRC failed. Read again.")
    if not 1 <= cal <= 1000:
        raise ValueError("Invalid shunt scale")
    bits = struct.unpack_from("<I",block,8)[0]
    flags = {k:bool(bits & (1<<j)) for j,k in enumerate(core.SETTINGS_FLAGS)}
    v = dict(zip(core.SETTINGS_FIELDS,struct.unpack_from("<44i",block,12)))
    if not (1<=v["ph_current_max"]<=4000 and 1<=v["battery_current_max"]<=60000
            and 1<=v["speed_limit"]<=100 and 500<=v["wheel_circumference"]<=3500
            and v["reverse"] in (-1,1) and 0<=v["obs_gamma"]<=30):
        raise ValueError("Invalid controller limits")
    s = base.copy()
    p, i = struct.unpack_from("<ii", block, 188)
    s["manual_current_pi"] = bool(p and i and not sensorless and s.get("display") == "IONRISE")
    if s["manual_current_pi"]:
        s.update(p_iq=str(p), p_id=str(p), i_iq=str(i), i_id=str(i))
    for key in ("throttle","torque_sensor","torque_on_ad1","dirdet","speed_from_wire","temp_from_wire"):
        s[{"speed_from_wire":"speed_on_wire","temp_from_wire":"temp_on_wire"}.get(key,key)] = flags[key]
    s.update(sensorless=sensorless, legal_mode=flags["legal"], linear_regen=flags["adc_brake"],
             speed_sensor_external=flags["speed_external"], cal_i=f"{cal}LL<<8",
             speed_temp_input=v["speed_temp_adc"] if flags["speed_from_wire"] or flags["temp_from_wire"] else 0,
             voltage_min_v=v["battery_voltage_min"]/1000, full_voltage_v=v["battery_voltage_max"]/1000,
             voltage_ramp_v=v["voltage_ramp_mv"]/1000, reverse=v["reverse"]<0,
             wheel_mm=v["wheel_circumference"], pas_magnets=v["pas_imp_per_turn"],
             pulses_per_rev=v["pulses_per_revolution"], motor_temp_derate=v["motor_temp_threshold"],
             fw_erpm=struct.unpack_from("<I",block,196)[0],
             abs_current_a=((struct.unpack_from("<i",block,200)[0] or int(round(core.phase_trip_default_a(dict(base, sensorless=sensorless))*1000)))/1000),
             fw_ramp_ms=v["fw_ramp_ms"] or 500,fw_voltage_pct=v["fw_voltage_pct"] or 90,
             obs_angle_deg=v["obs_angle_offset"]*180/2**31)
    s["wheel"] = next((name for name,mm in core.WHEELS if mm==s["wheel_mm"]), "custom")
    if s["battery"]*4200 != v["battery_voltage_max"]:
        s["battery"] = next((cells for _,cells in core.BATTERIES if cells*4200==v["battery_voltage_max"]),0)
    if flags["temp_from_wire"]:
        s["ntc_pullup_ohm"] = v["ntc_pullup_ohm"]
    for key in ("speed_limit","gear_ratio","ts_coef","pas_timeout","ramp_end","throttle_offset",
                "throttle_max","motor_temp_max","frac_high","frac_low","speed_temp_threshold",
                "current_ramp_ms","melody_pct"):
        s[key] = v[key]
    for key in ("inductance","resistance","flux_linkage","gamma"):
        s[key] = str(v["obs_"+key])
    for key,source in (("phase_current_a","ph_current_max"),("regen_current_a","regen_current"),
                       ("walk_current_a","pushassist_current"),("fw_current_a","fw_current_max")):
        s[key] = v[source]*cal/1000
    for key,source in (("battery_current_a","battery_current_max"),("regen_max_a","regen_current_max"),
                       ("fw_battery_a","fw_battery_current_max")):
        s[key] = v[source]/1000
    for j in range(1,6):
        s[f"assist_{j}_pct"] = block[179+j] or 20*j
    errors = core.check_settings(s)
    if errors:
        raise ValueError("\n".join(errors))
    return s


def read(st, base):
    sy = core.read_symbols(core.FLASHED_ELF)
    if sy.get("RS",(0,0))[1] != 256:
        raise ValueError("Missing RS or matching last_flashed.elf")
    verify(st,core.FLASHED_ELF)
    plan = {"RS":256,"ui16_setup_cal_ma":2,"PI_iq":4,"PI_id":4,"ui8_settings_source":1}
    regions = [(sy[k][0],n) for k,n in plan.items() if k in sy]
    mem = st.read(regions)
    if not mem:
        raise OSError(st.last_error or "ST-Link unavailable")
    def raw(k):
        try:
            return bytes(mem[sy[k][0]+j] for j in range(plan[k]))
        except KeyError:
            raise OSError("Incomplete read. Retry.")
    known = "ui16_setup_cal_ma" in sy
    cal = int.from_bytes(raw("ui16_setup_cal_ma"),"little") if known else core.cal_i_ma(base["cal_i"])
    sensorless = "ui8_sensorless_running" in sy
    s = unpack(raw("RS"),base,cal,sensorless)
    pi = []
    for key,axis in [("PI_iq","iq"),("PI_id","id")]:
        if key in sy:
            p,i = struct.unpack("<hh",raw(key))
            if min(p,i) <= 0:
                raise ValueError("Invalid effective gains")
            s["p_"+axis],s["i_"+axis] = str(p),str(i)
            pi.append(f"{axis} {p}/{i}")
    mode = "Sensorless" if sensorless else "Hall + observer" if "ui8_hyb_dbg" in sy else "Hall"
    desc = (f"{mode}    {s['phase_current_a']:g} A phase    {s['battery_current_a']:g} A battery\n"
            f"{s['speed_limit']} km/h    {s['wheel_mm']} mm    {'    '.join(pi)}\n"
            f"Current scale {cal} mA/count ({'controller' if known else 'from profile, check shunt calibration'}).\n"
            "Display and other compile-only options stay from the active profile.")
    return s,desc


def learn_reason(s):
    if s.get("ui8_overcurrent"):
        return "Overcurrent during calibration"
    if s.get("drive_fault")==5:
        return "Calibration cancelled by STOP"
    if s.get("ui8_phase_fault"):
        return "Motor phase fault"
    if s.get("brake_flag"):
        return "Calibration interrupted by brake"
    if s.get("ui8_stall_limited"):
        return "Motor stall detected"
    return ""

def scan_finished(progress):
    # Generic Hall firmware ends the second sweep at 99. IONRISE Hall ends it at 74.
    # A finished no-Hall scan also publishes 99.
    return progress in (74, 99)

def no_halls(s):
    return (not learn_reason(s) and s.get("ui8_setup_state")==4 and scan_finished(s.get("ui8_setup_progress"))
            and s.get("ui8_setup_no_halls")==1 and all(s.get(k)==0 for k in (
                "ui8_setup_halls_found","ui8_setup_halls_found_bwd","ui8_overcurrent",
                "ui8_phase_fault","ui8_throttle_fault","ui8_oc_trips","ui8_pid_state",
                "brake_flag","MS.i_q_setpoint")))
