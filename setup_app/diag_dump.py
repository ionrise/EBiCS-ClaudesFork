"""
Read the diagnostics of a running Lishui controller over the ST-Link (Inc/diag.h): fault log, extremes since
power-up, stack use, current limits, and the scope buffer.

    python setup_app/diag_dump.py                 log, extremes, scope state (scope saved to diag_scope.csv when done)
    python setup_app/diag_dump.py --arm           re-arm the scope (records until the next fault)
    python setup_app/diag_dump.py --trigger       freeze the scope now
    python setup_app/diag_dump.py --decim 16      sample every 16th FOC cycle (buffer = 0.26 s instead of 16 ms)
    python setup_app/diag_dump.py --elf build.elf the ELF of the flashed firmware (default: setup_app/last_flashed.elf)

Needs STM32CubeProgrammer (as the setup app) and the ELF of the firmware on the controller (for the addresses).

Part of EBiCS, GPL v3 or later.
"""

import argparse
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ebics_core as core  # noqa: E402

EVENTS = {1: "power on", 2: "reset", 3: "overcurrent", 4: "stall", 5: "undervoltage", 6: "throttle fault",
          7: "motor temperature", 8: "controller temperature", 9: "phase test", 10: "sensorless sync lost",
          0xFF: "SWD"}
EV_VALUE = {2: lambda v: {1: "watchdog", 2: "software"}.get(v, str(v)), 3: lambda v: f"trip {v}",
            5: lambda v: f"{v / 10:.1f} V", 6: lambda v: f"ADC {v}", 7: lambda v: f"{v} C", 8: lambda v: f"{v} C",
            10: lambda v: "reverse rotation stopped" if v < 0 else f"{v / 100:.1f} km/h"}
LIMITS = {1: "speed limit", 2: "temperature", 4: "low battery", 8: "stall"}
SCOPE_STATES = ["off", "armed", "triggered", "done"]
SCOPE_N = 256
LOG_LEN, EV_COUNT = 16, 11


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--elf")
    ap.add_argument("--arm", action="store_true")
    ap.add_argument("--trigger", action="store_true")
    ap.add_argument("--decim", type=int)
    ap.add_argument("--csv", default="diag_scope.csv")
    a = ap.parse_args()

    syms = core.read_symbols(a.elf)
    need = ["diag_log", "diag_max", "ui16_stack_used", "i16_scope", "ui8_scope_state", "ui8_scope_cmd",
            "ui8_scope_decim", "ui8_scope_cause", "ui16_scope_pos", "ui8_limit_flags", "ui8_throttle_fault",
            "ui8_int_temp_calibrated"]
    missing = [n for n in need if n not in syms]
    if missing:
        sys.exit("firmware without diagnostics or wrong ELF (missing: " + ", ".join(missing) + ")")
    st = core.StLink()

    if a.decim:
        st.write8(syms["ui8_scope_decim"][0], max(1, min(255, a.decim)))
    if a.arm or a.decim:
        st.write8(syms["ui8_scope_cmd"][0], 1)
    if a.trigger:
        st.write8(syms["ui8_scope_cmd"][0], 2)

    regions = [syms[n][:2] for n in need if n not in ("i16_scope", "ui8_scope_cmd")]
    mem = st.read(regions)
    if mem is None:
        sys.exit("no connection: " + st.last_error)

    def raw(name):
        addr, size = syms[name]
        return bytes(mem[addr + i] for i in range(size))

    # fault log: magic u32, boot u16, head u8, n u8, count u16[EV_COUNT], events {ms u32, code u8, boot u8, value i16}
    log = raw("diag_log")
    magic, boot, head, n = struct.unpack_from("<IHBB", log, 0)
    counts = struct.unpack_from(f"<{EV_COUNT}H", log, 8)
    off = 8 + 2 * EV_COUNT
    off += -off % 4
    print(f"resets since power-up: {boot}" + ("" if magic == 0x44494147 else "  (log not valid)"))
    print("events, oldest first:")
    for i in range(n):
        ms, code, b, val = struct.unpack_from("<IBBh", log, off + 8 * ((head - n + i) % LOG_LEN))
        v = EV_VALUE.get(code, lambda x: str(x))(val)
        print(f"  run {b:3d}  {ms / 1000:9.1f} s  {EVENTS.get(code, code):24s} {v}")
    print("counts: " + ", ".join(f"{EVENTS[c]} {counts[c]}" for c in range(1, EV_COUNT) if counts[c]))

    mx = struct.unpack("<iiiIIhhHH", raw("diag_max"))
    print(f"since power-up: battery {mx[0] / 1000:.1f} A, regen {mx[1] / 1000:.1f} A, |iq| {mx[2]}, "
          f"voltage {mx[3] / 1000:.1f} ... {mx[4] / 1000:.1f} V, motor {mx[5]} C, controller {mx[6]} C, "
          f"speed {mx[7] / 100:.1f} km/h")
    stack = struct.unpack("<H", raw("ui16_stack_used"))[0]
    print(f"stack used: {stack} bytes (reserved 1024)")
    lim = raw("ui8_limit_flags")[0]
    print("limits now: " + (", ".join(t for b, t in LIMITS.items() if lim & b) or "none")
          + ("  THROTTLE FAULT" if raw("ui8_throttle_fault")[0] else "")
          + ("" if raw("ui8_int_temp_calibrated")[0] else "  (controller temperature not calibrated)"))

    state = raw("ui8_scope_state")[0]
    cause = raw("ui8_scope_cause")[0]
    print(f"scope: {SCOPE_STATES[state] if state < 4 else state}, every {raw('ui8_scope_decim')[0]}. FOC cycle"
          + (f", trigger: {EVENTS.get(cause, cause)}" if state >= 2 else ""))
    if state == 3:
        addr, size = syms["i16_scope"]
        smem = st.read([(addr, size)])
        if smem is None:
            sys.exit("scope read failed: " + st.last_error)
        data = bytes(smem[addr + i] for i in range(size))
        pos = struct.unpack("<H", raw("ui16_scope_pos"))[0]
        with open(a.csv, "w") as f:
            f.write("sample,i_q,i_d,u_q,angle_deg\n")
            for k in range(SCOPE_N):
                iq, idd, uq, ang = struct.unpack_from("<hhhh", data, 8 * ((pos + k) % SCOPE_N))
                f.write(f"{k - SCOPE_N // 4},{iq},{idd},{uq},{ang * 180 / 32768:.1f}\n")
        print(f"scope saved to {a.csv} (sample 0 = trigger)")


if __name__ == "__main__":
    main()
