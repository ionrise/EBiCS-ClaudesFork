# Lishui STM32F103C6 with IONRISE and Hall sensors

## 1.8 experimental DPWMMIN

[Traction simulations and handoff](CURSOR_HANDOFF.md)

This branch integrates the controller changes from PRs 2, 3 and 4 with the local 1.7 Hall controls. The 30 KiB [test image](firmware/lishui-1.8/Lishui-1.8-DPWMMIN.bin) includes a 256-byte profile at offset 30464. It targets the STM32F103C6 Hall board with the measured ADC offsets. Back up the controller and check board compatibility before programming. Keep the matching repository with IonRiseSetApp.exe. Import the [profile](firmware/lishui-1.8/profile.json) in setup. Build with Arm GNU 14.2. The display can supply a different active profile at boot.

The 0.95 duty ceiling is reduced when needed to preserve 250 timer ticks of sampling clearance on the two measured legs. The voltage scale feeds the PI and observer. Normal drive uses a 789-count vector cap. The profile ceiling is 973 counts. The trip field at byte 200 can lower protection thresholds. The Hall build caps the effective threshold at 989 counts (37.582 A at 38 mA/count), independent of the stored value. A saturated physical channel still disables PWM immediately. Only the regular channel B calibration uses a three-sample median and trimmed startup average.

Run **python tools/dpwm_bench.py firmware/lishui-1.8** for the simulations. The 36 V model uses 55 milliohms, 71 microhenries and 11.06 mWb. The wheel model estimates inertia and angle tracking. The fixed-speed runs can impose unattainable speeds before torque is requested. The hypothetical regen test allows 10 A battery return. The 50/75 A table is a measurement geometry study ignoring drive and power limits. A low clipping count does not establish a safe current rating.

ADC-probe.csv contains idle software-triggered tests with outputs disconnected by firmware. ADC-final18.csv compares asynchronous SWD reads of the raw regular frame and filtered calibration channel. They are not paired conversions. Noise on B persists. No driven current or RPM rating has been established on hardware.

## 1.7 experimental Hall build

Use the separate profile Lishui 1.7 Hybrid 30k 12A 10A and LCD8H 1.4-sync. This version prevents increasing the weakening request while coasting at zero torque. User STOP during identification removes PWM and latches drive fault 5 until restart. Check the cause of an interruption before restarting. The existing overcurrent, Hall and thermal checks stay enabled.

The PC simulator samples two physical phases according to the PWM pattern and reconstructs the third, using the saved board offsets 1012, 1039, 1061. Its protection decisions are checked against the C interrupt offline. The motor, observer, effective inertia and Hall speed are estimates. Compare PI imposes electrical speed. Free wheel uses estimated inertia. Reapply adds 120 ms of release and an assumed load equivalent to 1 A q current. Forced 376 Hz imposes a speed ramp. Original 36 V preserves historical inputs. Profile runs compare weakening off with profile values. The absolute current limits in this UI are requests. They cannot guarantee the measured current never overshoots. No physical validation of this build.

## 1.6 experimental Hall build

Advanced > Field weakening in the PC app and on LCD8H 1.3. Set electrical speed up to 30,000 eRPM (zero selects 10,800), weakening current up to 12 A (315 counts = 11.97 A, zero switches weakening off), and battery current during weakening up to 10 A (zero uses the normal limit capped at 10 A). Ramp 500 to 10,000 ms, voltage threshold 50 to 98 percent. The battery current is estimated, not measured by an independent protection circuit. Torque taper does not brake the motor. No on-motor validation yet. Build with Arm GNU 14.2 on PATH for -Oz.

Controller 1.5 has a fixed 10 A battery ceiling. 1.4 keeps weakening off. LCD8H hides unsupported controls.


## 1.4 bench release

The display HELLO response carries version 1.4. This version extends the 1.3 coast changes. It has only been tested offline.

- On a telemetry timeout after connection, a new handshake during a session, or STOP, the controller blocks positive drive demands including the throttle and walk mode. Restore telemetry, set assistance to zero, cancel walk and release the throttle before requesting power again. The timeout remains 500 ms. A controller started without a display can still accept local throttle input.
- After Hall loss, the observer must already have full control to continue. Recovery now needs 12 consistent Hall transitions and angular agreement within 20 degrees. The bridge turns off if the observer becomes too slow during fallback.
- A separate six-sector Hall period check suppresses positive drive near the bench ceiling. It runs in the same MCU and shares the current limiter. It cannot provide independent hardware shutdown. The current ramp tracks the limited command to avoid a stored demand when a limit clears.
- **Advanced → Current & speed PI → Keep manual PI (IONRISE)** writes a shared Iq and Id gain pair. When this option is off and there is no runtime override, successful Hall and KV learning updates EEPROM gains from measured R and L at the larger of measured voltage and configured full charge. Failed learning does not reach that save step. At 52 mOhm, 77 uH and 42 V the calculation gives P 116 and I 4. In the 1.2 logs the 104/4 pair came from earlier EEPROM data. The manual 107/6 pair was active during that test.
- The released PC build checks the 2028 timer period, 2020 ADC trigger and 38 mA/count scale for this target. It rejects nonzero FW current, fixed ADC sampling and speed throttle. The RPM limit and bench ceiling stay active with field weakening off. The battery ADC window follows the configured full-charge voltage so 48 V and 52 V packs are accepted. The simulator models a subset of the controller and does not reproduce all protection timing.

## Target selection and coast behavior

The desktop app and variant builder use the same target selector in `Inc/lishui_target.h`. Select IONRISE with Hall sensors for the board-specific ADC interrupt, DMA, drive loop and display protocol. Other displays and sensorless builds keep their original code. The controller reports its version in HELLO. The settings layout stays at version 1. The desktop executable requires the matching source tree.

This experimental target is for the tested 38 mA/count board. The 1.2 hardware trace showed an overcurrent 32 PWM cycles after re-engaging a spinning motor. Version 1.3 keeps the controller synchronized with a zero torque request during coast. The bridge can remain energized at zero throttle. Version 1.9 starts again while the wheel is turning, including backwards, from the live Hall sector. Current and voltage still start at zero. A Hall capture that has not been handled yet delays that start by one control pass. KV measurement still starts from a stopped rotor. Road use and field weakening have not been validated.

## Setup and diagnostics

1. Open Settings. Basic contains battery, wheel, current, pedal and assist settings. Advanced contains sensors, PI, sampling and field weakening. Save changes only the local profile. Read imports a connected controller into a separate profile. Enter selects the primary action.
2. Hall 1.8 bench uses a 789-count drive vector cap, a 973-count profile ceiling and a hard trip at most 989 counts. The electrical speed cap applies with and without weakening. See ionrise/ABS_CURRENT.md for the trip field.
3. Auto-learning checks Hall transitions both ways, measures R and L and estimates KV on Hall feedback. STOP or the brake aborts learning. Settings gains take precedence over EEPROM gains and compile-time defaults. Recheck active gains after a power cycle.
4. The IONRISE Hall build leaves the oscilloscope, the stack high-water check and the startup melody out. Define `ION_SCOPE`, `ION_DIAG_POLL` or `ION_STARTUP_MELODY` to 1 in `Inc/config.h` to restore one of them. The open-phase test still runs at power-up, without the notes. Other Lishui builds keep the scope: it samples every eighth PWM period, and a full ring spans about 130 ms. A trip can leave only about 32 ms of pre-trigger samples if PWM stops. An armed ring has no fixed trigger time. Save a trace before restarting. The setup apps show that the scope or stack reading is absent when those symbols are not in the firmware. The simulator is an estimate and cannot certify a motor speed rating.

## Offline drive tests

Run `python tests/lishui/run.py` with Zig on PATH. The runner compiles code extracted from the board sources in a temporary directory, using mocked timers, ADC inputs and EEPROM. It covers the 32-cycle re-engagement fault sequence, current sampling and trip boundaries, Hall transitions, observer recovery, PI selection, link loss and learning aborts. These are logic tests. A repeat measurement on the actual motor is still needed.

## Source and verification

The Windows app is packaged by `python setup_app/build_windows.py`. The app self-test uses `IonRiseSetApp.exe --self-test` without controller access. Run `python -m unittest discover -s setup_app` for offline tests. Build variants in a scratch directory with `python setup_app/build_variants.py --only ionrise_hall --out build/check`. The application needs matching sources when compiling. Android and ESP32 bundles have their own release process.
