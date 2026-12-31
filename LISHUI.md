# Lishui STM32F103C6 with IONRISE and Hall sensors

## 1.4 bench release

The display HELLO response carries version 1.4. This version extends the 1.3 coast changes. It has only been tested offline.

- On a telemetry timeout after connection, a new handshake during a session, or STOP, the controller blocks positive drive demands including the throttle and walk mode. Restore telemetry, set assistance to zero, cancel walk and release the throttle before requesting power again. The timeout remains 500 ms. A controller started without a display can still accept local throttle input.
- After Hall loss, the observer must already have full control to continue. Recovery now needs 12 consistent Hall transitions and angular agreement within 20 degrees. The bridge turns off if the observer becomes too slow during fallback.
- A separate six-sector Hall period check suppresses positive drive near the bench ceiling. It runs in the same MCU and shares the current limiter. It cannot provide independent hardware shutdown. The current ramp tracks the limited command to avoid a stored demand when a limit clears.
- **Advanced → Current & speed PI → Keep manual PI (IONRISE)** writes a shared Iq and Id gain pair. When this option is off and there is no runtime override, successful Hall and KV learning updates EEPROM gains from measured R and L at the larger of measured voltage and configured full charge. Failed learning does not reach that save step. At 52 mOhm, 77 uH and 42 V the calculation gives P 116 and I 4. In the 1.2 logs the 104/4 pair came from earlier EEPROM data. The manual 107/6 pair was active during that test.
- The released PC build checks the 2028 timer period, 2020 ADC trigger and 38 mA/count scale for this target. It rejects nonzero FW current, fixed ADC sampling and speed throttle. The bench limiter is active even with FW off. The simulator models a subset of the controller and does not reproduce all protection timing.

## Target selection and coast behavior

The desktop app and variant builder use the same target selector in `Inc/lishui_target.h`. Select IONRISE with Hall sensors for the board-specific ADC interrupt, DMA, drive loop and display protocol. Other displays and sensorless builds keep their original code. The controller reports its version in HELLO. The settings layout stays at version 1. The desktop executable requires the matching source tree.

This experimental target is for the tested 38 mA/count board. The 1.2 hardware trace showed an overcurrent 32 PWM cycles after re-engaging a spinning motor. Version 1.3 keeps the controller synchronized with a zero torque request during coast. The bridge can remain energized at zero throttle. If already off, a rolling start is refused and requires release and a stationary rotor. Road use and field weakening have not been validated.

## Setup and diagnostics

1. Open Settings. Basic contains battery, wheel, current, pedal and assist settings. Advanced contains sensors, PI, sampling and field weakening. Save changes only the local profile. Read imports a connected controller into a separate profile. Enter selects the primary action.
2. The board limits the requested phase current to 789 counts (about 30 A). The immediate software trip is at more than 989 counts. The settings ceiling is 973 counts. Field weakening stays off even after a display handoff. The bench torque limit tapers to zero at an estimated 10800 electrical RPM or a lower profile limit. This is not a mechanical brake. KV learning uses its own endpoint and bypasses the drive taper.
3. Auto-learning checks Hall transitions both ways, measures R and L and estimates KV on Hall feedback. STOP or the brake aborts learning. Settings gains take precedence over EEPROM gains and compile-time defaults. Recheck active gains after a power cycle.
4. The IONRISE Hall build leaves the oscilloscope, the stack high-water check and the startup melody out. Define `ION_SCOPE`, `ION_DIAG_POLL` or `ION_STARTUP_MELODY` to 1 in `Inc/config.h` to restore one of them. The open-phase test still runs at power-up, without the notes. Other Lishui builds keep the scope: it samples every eighth PWM period, and a full ring spans about 130 ms. A trip can leave only about 32 ms of pre-trigger samples if PWM stops. An armed ring has no fixed trigger time. Save a trace before restarting. The setup apps show that the scope or stack reading is absent when those symbols are not in the firmware. The simulator is an estimate and cannot certify a motor speed rating.

## Offline drive tests

Run `python tests/lishui/run.py` with Zig on PATH. The runner compiles code extracted from the board sources in a temporary directory, using mocked timers, ADC inputs and EEPROM. It covers the 32-cycle re-engagement fault sequence, current sampling and trip boundaries, Hall transitions, observer recovery, PI selection, link loss and learning aborts. These are logic tests. A repeat measurement on the actual motor is still needed.

## Source and verification

The Windows app is packaged by `python setup_app/build_windows.py`. The app self-test uses `IonRiseSetApp.exe --self-test` without controller access. Run `python -m unittest discover -s setup_app` for offline tests. Build variants in a scratch directory with `python setup_app/build_variants.py --only ionrise_hall --out build/check`. The application needs matching sources when compiling. Android and ESP32 bundles have their own release process.
