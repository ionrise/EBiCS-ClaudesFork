# Absolute maximum current

The controller has one owner-set ceiling, **absolute max current**, stored in the EBiCS settings block and enforced in the FOC current loop. It caps phase current and battery current, including regen. Configured limits, assist levels, throttle, walk assist, field weakening and display requests cannot raise the effective current above it.

## Settings block (layout 0x01, version 1, 256 bytes, little endian)

| Offset | Type | Field | Unit |
|---|---|---|---|
| 200 | int32 | `abs_current_max_ma` | mA |
| 252 | uint32 | CRC-32 of bytes 0..251 | |

The layout id and version stay 1. Bytes 204..251 remain reserved and must be written as 0 by a tool that rebuilds the block. A display that copies the block and edits known fields must preserve bytes 200..203.

| Stored value | Meaning |
|---|---|
| 0 | Unset. Old blocks and displays that leave reserved bytes at 0. Effective ceiling = owner ceiling. |
| 5000..60000 | Absolute max current in mA (5.0 A .. 60.0 A). |
| any other value | Corrupt. Firmware uses the safe default **20000 mA**. |

CRC-32 at offset 252 covers bytes 0..251, so a change at offset 200 changes the CRC. IONRISE frames still use CRC-16/CCITT-FALSE over the frame; there is no new command and no change to TELEMETRY length.

Phase current uses the board scale `CAL_I >> 8` mA per count (38 on the IONRISE Hall board). The phase ceiling in counts is `abs_ma / (CAL_I >> 8)`, rounded down, so the phase ceiling never exceeds the mA value.

## Owner ceiling and the display

The **owner ceiling** is the absolute max current loaded at boot from the flashed settings block, or from `ABS_CURRENT_MAX_MA` in `config.h` when the block is empty. A display hand-off does not replace the owner ceiling.

IONRISE access, same as every other setting:

- Read: `SET_READ` (`0x20`), space 0 = active block, offset **200**, count **4**. The int32 is little endian, unit mA.
- Write: `SET_WRITE` (`0x21`) offset **200**, 4 data bytes, then `SET_APPLY` (`0x22`).
- The display must recompute the block CRC-32 at offset 252 before APPLY.

Rule: the display may leave the field at 0, or set a value from 5000 mA up to the owner ceiling. `SET_APPLY` answers `RANGE` (`0x02`) and changes nothing if the value is outside 5000..60000, or above the owner ceiling. The display must never raise the effective limit above the value set in the setup app.

A display that does not know this field stays compatible: it reads and writes the same 256-byte block. If it preserves offset 200, the ceiling stays. If it writes 0, the controller treats the field as unset and keeps the owner ceiling.

## Safety behaviour

- The FOC ISR clamps Iq and Id to the effective phase ceiling, and caps the battery/regen current used to limit Iq.
- The main loop also clamps the current request, so a display, throttle or assist level cannot park a higher request in the ramp.
- Measured phase current above the trip level for 4 FOC cycles switches PWM off. The trip stays 1.5× the effective phase limit, with the existing board caps (1950 counts, or 989 on the IONRISE Hall board). If that historical 500-count floor would sit above twice a low ceiling, the trip follows the ceiling instead.
- Exceeding the ceiling in normal control is a clamp. A measured overcurrent is still a trip, with the existing release rules.
