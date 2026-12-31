# Max phase current (trip)

This is the one hard phase-current protection. It is the overcurrent **trip** threshold, not a second clamp on top of the old 1.5× trip.

This follows VESC Absolute Maximum Current. The motor-current and battery-current limits regulate. This setting is the fault threshold: the first measured phase-current sample above it switches PWM off and sets the overcurrent fault. VESC does the same with the instantaneous current, not a multi-cycle debounce. The existing release rules stay: the request must be released before PWM can start again, and repeated trips stay off until restart. The IONRISE Hall board still trips immediately if an ADC reading hits the rail guard. This setting does not clamp the current request and does not cap battery current.

## Settings block

Layout `0x01`, version `1`, 256 bytes, little endian. The field stays at the same offset.

| Offset | Type | Field |
|---|---|---|
| 200 | int32 | `abs_current_max_ma`, max phase current trip in mA |
| 252 | uint32 | CRC-32 of bytes 0..251 |

| Stored value | Meaning |
|---|---|
| 0 | Unset. Old blocks. Firmware uses the 48 A default, capped to the board maximum. |
| otherwise | Trip threshold in mA. |
| above the board count cap | Firmware limits the applied trip to the board count cap. The setup app refuses to write a value above that cap. |

The trip must be at least the configured phase current limit. A lower trip would switch PWM off during normal riding, so the setup app and `SET_APPLY` refuse it.

## Bounds

| Board | Measurable cap | Why |
|---|---|---|
| IONRISE Hall | 989 counts | Lowest accepted phase offset is 1006 counts, rail guard is 17 counts, so 1006 − 17 = 989. At 38 mA/count that is 37.582 A. |
| Other Lishui builds | 1950 counts | Existing ADC-range cap in this firmware. At 38 mA/count that is 74.100 A. |
| Both | also ≤ 110 A | MOSFET rating given by the owner. |

The ampere cap is `min(count_cap × CAL_I, 110 A)`. At the default 38 mA/count, 110 A is 2895 counts, above both ADC caps, so the ADC is the limit.

Default requested by the owner: **48 A**. On other Lishui builds 48 A is inside the 74.1 A cap. On the IONRISE Hall board 48 A is not measurable, so the default and the maximum are 37.582 A.

## Display

IONRISE, same block:

- Read: `SET_READ` `0x20`, space 0 or 1, offset **200**, count **4**. int32 little endian, mA.
- Write: `SET_WRITE` `0x21` offset **200**, then `SET_APPLY` `0x22`. Recompute CRC-32 at offset 252 first. Changing byte 200 changes that CRC. Frame CRC-16 is unchanged. TELEMETRY is unchanged.

The owner value is the trip loaded at boot from a valid flashed block, or `PHASE_TRIP_MA` in `config.h`. The display may leave the field at 0, or set a value from the configured phase current limit up to the owner value. `SET_APPLY` returns `RANGE` (`0x02`) if the display raises the trip above the owner value, or sets it below the phase current limit in the same block. The applied trip is then limited to the board count cap.

A display that does not know the field stays compatible if it preserves bytes 200..203. A written 0 is treated as unset.

## Extending the ADC range

The short side of the measurement is set by the zero-current offset, not by the 12-bit converter. On the IONRISE Hall board that offset is about 1012 counts, so negative phase current reaches the rail near 38 A. Positive current has far more counts available, but the trip uses the absolute phase current, so the short side is the limit.

Firmware cannot invent counts the amplifier never produces. The 17-count rail guard only keeps the trip away from a saturated reading. Removing it recovers well under 1 A.

The range grows if the analog bias moves toward mid-scale, about 2048 counts. The firmware already subtracts the measured offset, so it would follow that bias. With the same 38 mA/count, mid-scale gives about 77 A on both polarities. Reaching 110 A after that needs a smaller shunt or a lower amplifier gain, about 54 mA/count, which makes each count coarser. Changing `CAL_I` alone only relabels the same counts.

## Measuring range and assumptions

The firmware measures phase current in ADC counts after subtracting the measured zero-current offset. `CAL_I` is `38LL<<8`, so 1 count = 38 mA. The setup app labels this “Depends on the shunt resistor.”

The repository does **not** contain the shunt resistance, the current-sense amplifier gain, or a named ADC reference voltage. Those cannot be separated from `CAL_I`. The trip bound is therefore taken from the ADC count limits already used by this firmware, converted with `CAL_I`.

STM32F103 ADC readings are 12-bit, 0..4095. The IONRISE Hall path rejects a raw sample within 17 counts of either rail. Phase offsets on that board are accepted from 1006 to 3089. The short polarity is the negative side, about 1011 counts in the board notes, and 989 counts at the lowest accepted offset. That is why 48 A and 110 A cannot be measured on that board.

Other Lishui builds keep the previous 1950-count trip cap. The firmware comments mention raw offset readings near 1024 and near 2048 depending on whether the injected offset has been applied. The 1950 cap is the existing margin used by this firmware, not a newly measured shunt calculation.
