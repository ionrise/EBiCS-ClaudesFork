# Lishui STM32F103C6 with IONRISE and Hall sensors

## 1.3 bench release

The desktop app and variant builder use the same target selector in `Inc/lishui_target.h`. Select IONRISE with Hall sensors for the board-specific ADC interrupt, DMA, drive loop and display protocol. Other displays and sensorless builds keep their original code. The controller reports its version in HELLO. The settings layout stays at version 1. The desktop executable requires the matching source tree.

This experimental target is for the tested 38 mA/count board. The 1.2 hardware trace showed an overcurrent 32 PWM cycles after re-engaging a spinning motor. Version 1.3 keeps the controller synchronized with a zero torque request during coast. The bridge can remain energized at zero throttle. If already off, a rolling start is refused and requires release and a stationary rotor. Road use and field weakening have not been validated.

## Setup and diagnostics

1. Open Settings. Basic contains battery, wheel, current, pedal and assist settings. Advanced contains sensors, PI, sampling and field weakening. Save changes only the local profile. Read imports a connected controller into a separate profile. Enter selects the primary action.
2. The board limits the requested phase current to 789 counts (about 30 A). The immediate software trip is at more than 989 counts. The settings ceiling is 973 counts. Field weakening stays off even after a display handoff. The bench torque limit tapers to zero at an estimated 10800 electrical RPM or a lower profile limit. This is not a mechanical brake. KV learning uses its own endpoint and bypasses the drive taper.
3. Auto-learning checks Hall transitions both ways, measures R and L and estimates KV on Hall feedback. STOP or the brake aborts learning. Settings gains take precedence over EEPROM gains and compile-time defaults. Recheck active gains after a power cycle.
4. The scope samples every eighth PWM period. A full ring spans about 130 ms. A trip can leave only about 32 ms of pre-trigger samples if PWM stops. An armed ring has no fixed trigger time. Save a trace before restarting. The simulator is an estimate and cannot certify a motor speed rating.

## Source and verification

The Windows app is packaged by `python setup_app/build_windows.py`. The app self-test uses `IonRiseSetApp.exe --self-test` without controller access. Run `python -m unittest discover -s setup_app` for offline tests. Build variants in a scratch directory with `python setup_app/build_variants.py --only ionrise_hall --out build/check`. The application needs matching sources when compiling. Android and ESP32 bundles have their own release process.
