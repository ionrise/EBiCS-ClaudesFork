# Lishui traction handoff

Continue on **bench/dpwmmin-95** in ionrise/EBiCS-ClaudesFork. Local worktree is Lishui-Cursor-d707119, separate from the original EBiCS_Firmware checkout. The published baseline includes controller PRs 2, 3 and 4 and local 1.7 work. The matching [LCD8H branch](https://github.com/ionrise/iondisp-LCD8H/tree/bench/lcd8h-1.6) is bench/lcd8h-1.6. Push completed changes to the corresponding branch. No merge to master or main yet.

## Installed hardware

* Controller bab01d5, Hall 1.8 DPWMMIN. The 30 KiB image and [profile](firmware/lishui-1.8/profile.json) were verified by readback. The active block matched the LCD8H stored block. Battery 17.5 A, PI 102/5, ramp 200 ms, gear 50, electrical speed cap 30000 eRPM. Weakening disabled, threshold 75%, weakening battery cap 10 A. Regen disabled.
* Display acf22c6, 1.6-trip. Application verified over SWD, profile page unchanged. Running version after a full power cycle has not been independently checked.
* Neither device has been flashed again for the 50 A study. No placeholder editor. No loaded validation of 1.8. The PC executable matches the 1.8 baseline. The new study is a separate Python CLI.
* The Hall request cap is 973 counts (36.974 A), drive vector cap 789 (29.982 A), absolute trip 989 (37.582 A), raw rail guard 17..4078. Source files are Src/ionrise_hall_main.inc, Src/ionrise_hall_display_ionrise.inc, Src/settings.c. LCD checks are in src/ion_desc.c, src/menu.c and src/ionlink.c.
* At idle the raw B channel still spikes. Median filtering is confined to regular calibration readings. Instantaneous injected protection is unfiltered. No proof under drive that this is the root cause of trips.

## Traction only, no regen

The goal is 50 A phase at launch with a 75 A trip, with weakening both disabled and enabled. Both values are hypothetical in this study. Keep current sensing valid in all sectors and preserve raw ADC protection. The owner declined an editor that only previews unsupported settings.

Run from repository root with Python 3.

    python tools/traction50.py firmware/lishui-1.8/traction50.csv
    python tools/traction50.py firmware/lishui-1.8/traction-stress.csv --stress
    python tools/traction50.py firmware/lishui-1.8/traction-angles.csv --angles

The test uses fixed electrical frequency, an averaged motor model, 55 milliohms, 71 microhenries, 11.06 mWb, PI 102/5 and a 200 ms current ramp. Offset counts are 1012/1041/1063. Deliberate abrupt electrical angle errors are sensitivity tests, not measurements of actual rotor error. The centred case assumes different analog sensing hardware. No switching ripple, component heating or transistor SOA model. Complete means no simulated protection trip. Check torque sign, achieved current and rail clearance separately.

With an ideal angle, 36 V and 17.5 A bus limit the candidate reaches about 50 A at 40 and 80 Hz, 44.5 A at 100 Hz and 29.6 A at 180 Hz. At low speed enabling weakening does not activate Id. At 240 Hz and 11.97 A of weakening, Iq is about 13 A. At imposed 300 Hz negative torque is possible. Tapering from 50 A at 40 Hz to 30 A at 80 Hz still hits ADC rails for some angle steps. The existing firmware was left unchanged. Check actual rotor angle tracking, ADC gain, waveform and amplifier headroom on a current-limited instrumented bench before changing drive limits.

## Initial rotor angle sweep at 36 V

ADC rail events across 12 starting angles per case. Speed in electrical Hz. Weakening enabled at 240 Hz.

| Hz | -15 deg | 0 deg | +15 deg |
|---|---|---|---|
| 40 | 4 | 0 | 0 |
| 80 | 12 | 0 | 1 |
| 240 | 0 | 0 | 9 |
