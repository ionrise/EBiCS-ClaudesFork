# Max phase current (trip)

> Hall 1.8 board override. The effective phase trip is capped at 989 counts (37.582 A). Higher profile values never raise this ceiling. The generic range below describes the protocol.


This is the one hard phase-current protection. It is the overcurrent **trip** threshold, not a second clamp on top of the old 1.5× trip.

This follows VESC Absolute Maximum Current. The motor-current and battery-current limits regulate. This setting is the fault threshold: the first measured phase-current sample above it switches PWM off and sets the overcurrent fault. VESC does the same with the instantaneous current, not a multi-cycle debounce. The existing release rules stay: the request must be released before PWM can start again, and repeated trips stay off until restart. This setting does not clamp the current request and does not cap battery current.

## Settings block

Layout `0x01`, version `1`, 256 bytes, little endian. The field stays at the same offset.

| Offset | Type | Field |
|---|---|---|
| 200 | int32 | `abs_current_max_ma`, max phase current trip in mA |
| 252 | uint32 | CRC-32 of bytes 0..251 |

| Stored value | Meaning |
|---|---|
| 0 | Unset. Old blocks. Firmware uses the owner trip. |
| 5000..110000 | Trip threshold in mA. |
| outside 5000..110000 | Firmware falls back to the 48 A default. |

The trip must be at least the configured phase current limit. A lower trip would switch PWM off during normal riding, so the setup app and `SET_APPLY` refuse it. The apps accept 5..110 A. 110 A is the MOSFET rating. A trip above the current the ADC can measure is allowed. The apps warn and state the effective saturation trip. They do not refuse it.

The 48 A default is kept when 48 A is inside the measurable range. When 48 A is above that range, the default written for that build is lowered to the measurable range. A user value up to 110 A is kept.

## What the ADCs actually sample

The controller has two ADCs. In injected simultaneous mode they convert **two** phase channels on the same TIM1 trigger. Each ADC converts one injected rank. The third phase is computed as `-(Ia+Ib)`, which is the existing reconstruction. The regular ADC scan also visits the phase channels, but those conversions are later ranks in a scan, not the same instant as the injected pair. `Ia+Ib+Ic=0` does not hold across those different instants, so a regular sample is not used to rebuild a saturated phase.

If one of the two sampled phases is inside the 17-count rail guard, that sample is not a current measurement, and the missing third sample cannot replace it. The firmware trips immediately. The same trip happens if both sampled phases are at the rail. Protection does not depend on the configured trip being inside the ADC range.

The trip check already uses the reconstructed third phase. When the large phase is the unsampled one, and both sampled phases are still in range, the trip can follow that reconstructed current above the unsampled phase's own ADC range. That reconstruction is already in the control path. It does not extend the range once a sampled phase saturates.

## Measurable range

The short side is set by the zero-current offset. Usable counts are `min(offset - 17, 4095 - 17 - offset)`. The firmware rail check uses the runtime offset in `JOFR`, so after a hardware bias change the saturation trip follows the new offset. Only `CAL_I` has to be updated for the ampere scale.

| Build | Offset used before a measurement | Short-side counts | At 38 mA/count |
|---|---|---|---|
| IONRISE Hall | lowest accepted offset 1006, board notes about 1012 | 989 at offset 1006; 995 at offset 1012 | 37.582 A; 37.810 A |
| Other Lishui builds | raw zero reading about 1024, from the startup comment in `main.c` | 1007 | 38.266 A |

When the peak phase is the unsampled one, the two sampled phases are near half the peak. They reach the short-side rail at about twice that current: about 75.6 A on the Hall board at offset 1012, and about 76.5 A on a build whose offset is 1024. That extended figure holds only while both sampled phases stay in range. If a sampled phase saturates first, the trip is the short-side saturation above. The app warning uses the short-side figure, because duty-based sample selection does not guarantee that the peak-current phase is the unsampled one.

110 A at 38 mA/count is 2895 counts. The count math uses 32-bit values. The ISR trip limit is clamped to 32767 so it cannot wrap a signed 16-bit compare. A trip above the measurable counts does not disable protection: the rail guard still trips.

## Display

IONRISE, same block:

- Read: `SET_READ` `0x20`, space 0 or 1, offset **200**, count **4**. int32 little endian, mA.
- Write: `SET_WRITE` `0x21` offset **200**, then `SET_APPLY` `0x22`. Recompute CRC-32 at offset 252 first. Changing byte 200 changes that CRC. Frame CRC-16 is unchanged. TELEMETRY is unchanged.

The owner value is the trip loaded at boot from a valid flashed block, or `PHASE_TRIP_MA` in `config.h`. The display may leave the field at 0, or set 5000..110000 mA, at least the configured phase current limit, and not above the owner value. `SET_APPLY` returns `RANGE` (`0x02`) if the display raises the trip above the owner value, sets it outside 5000..110000, or sets it below the phase current limit in the same block.

A display that does not know the field stays compatible if it preserves bytes 200..203. A written 0 is treated as unset.

## Extending the ADC range

Firmware cannot invent a third simultaneous sample. Moving the current-sense bias toward mid-scale, about 2048 counts, increases the short-side range. The rail check already uses the measured offset, so it follows that bias. Reaching 110 A also needs a smaller shunt or a lower amplifier gain, and `CAL_I` must match. Changing `CAL_I` alone only relabels the same counts.

## Assumptions

`CAL_I` is `38LL<<8`, so 1 count = 38 mA, until the owner changes it. The repository does not contain the shunt resistance, the amplifier gain, or a named ADC reference. STM32F103 ADC readings are 12-bit, 0..4095. The rail guard is 17 counts.
