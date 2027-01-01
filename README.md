# EBiCS-ClaudesFork

> **IONRISE Hall 1.8 experimental** · [Build and test notes](LISHUI.md) · [Firmware, profile and bench results](firmware/lishui-1.8) · [LCD8H 1.6](https://github.com/ionrise/iondisp-LCD8H/tree/bench/lcd8h-1.6)
>
> The test image has a 29.982 A drive vector cap and immediate protection above 989 ADC counts. Field weakening and regeneration are off in the supplied profile. No on-road validation.


> **IONRISE Hall 1.4 is a bench build.** See the [target notes](LISHUI.md) before installation. Field weakening is disabled on this board. Older descriptions of coasting and speed limits below apply to other builds.

**Open source firmware and easy setup tools for Lishui and Kunteng e-bike controllers.**

| Controller | Chip | Firmware | Set up with |
|---|---|---|---|
| **Lishui** (LSW) | STM32F103 | EBiCS (field oriented control) | PC setup app, **Android app**, or **any phone's browser with an ESP32-C3** |
| **Kunteng** (KT S06S, S12S, KT36/48 ...) | STM8S105 | open source KT firmware (casainho's, with bug fixes) | [PC setup app](#kunteng-controllers) |

Both are programmed with the same cheap **ST-Link V2**. Lishui controllers can also be set up **wirelessly** with a
3 EUR **ESP32-C3** board instead of the ST-Link (see [ESP32-C3 wireless flasher](#esp32-c3-wireless-flasher)).

This fork of [EBiCS](https://github.com/EBiCS/EBiCS_Firmware) adds **hybrid Hall and flux observer control**,
**automatic motor learning**, a **triggered oscilloscope** and an **offline motor simulator** for Lishui.
The instructions below describe the Windows app on the `master` branch. Kunteng, Android and ESP32 have separate workflows.

**Try it without a controller.** [Download the project ZIP](https://github.com/ionrise/EBiCS-ClaudesFork/archive/refs/heads/master.zip),
extract the whole folder and run [IonRiseSetApp.exe](IonRiseSetApp.exe) from its root. Choose **Lishui**, then **Continue**.
Open **Oscilloscope → Trip 1** for a recorded overcurrent or **Motor simulator → Compare PI** for a virtual test.
Neither action needs an ST-Link, a motor or a Python installation.

> **Bench testing required.** Hybrid control and sensorless learning are experimental. The latest changes have
> been tested in software. A recorded unloaded-wheel overcurrent remains under investigation. A clean simulation
> does not establish that the bike is safe to ride. Unlocking a protected chip erases the factory firmware.

## Contents

- [Hybrid control](#hybrid-control)
- [Automatic motor learning](#automatic-motor-learning)
- [Profiles and controller readback](#profiles-and-controller-readback)
- [Oscilloscope](#oscilloscope)
- [Motor simulator](#motor-simulator)
- [What's different from upstream](#whats-different-from-upstream)
- [Android app (setup from a phone)](#android-app-setup-from-a-phone)
- [ESP32-C3 wireless flasher](#esp32-c3-wireless-flasher)
- [Kunteng controllers](#kunteng-controllers)
- [What you need](#what-you-need)
- [Wiring the ST-Link](#wiring-the-st-link)
- [First setup, step by step](#first-setup-step-by-step)
- [Changing settings later](#changing-settings-later)
- [Display protocols](#display-protocols)
- [Troubleshooting](#troubleshooting)
- [For developers](#for-developers)

## What's different from upstream

### 1. IonRiseSetApp (EBiCS setup app)

Run **`IonRiseSetApp.exe`** on Windows. The source launcher is `IonRiseSetApp.bat` (`setup_app/`, Python 3).

| Page | What it does |
|---|---|
| **First setup** | Wizard: check connection, unlock chip, a few bike questions, build + install firmware, motor calibration, motor direction, gear ratio measurement, sensor test |
| **Settings** | Basic / Advanced / Expert tabs, every setting explained (hover), import of old Java `.ini` files, profiles |
| **Install firmware** | Build and flash with one click, or re-flash the last build |
| **Live data** | Battery voltage, speed, assist level, throttle, brake, motor and battery current, PAS and hall counters, calibration state, hall angle check - read live from the controller over the ST-Link |
| **Oscilloscope** | Read a triggered capture over SWD, inspect the bundled example or open a scope CSV |
| **Motor simulator** | Compare two current controllers at a fixed electrical speed without writing to hardware |
| **Tools** | Connection check, chip lock state, unlock, show the generated `config.h` |

The motor calibration runs **over the ST-Link** (a small "setup mailbox" in the firmware): no USB-UART adapter,
no debug display, no holding brake + throttle at power-up. The app shows the progress and tells you when to wait
for the wheel to stop.

The old Java configurator still works (labels and tooltips improved, batch files can retry flashing), but it isn't needed.

### 2. Firmware bug fixes

| Problem | Effect | Fix |
|---|---|---|
| No2, KingMeter (KM5S) and Bafang drivers copied up to 64 bytes into a 32 byte buffer | Overwrote other variables. With the No2 (S866) display the motor control interrupt stopped: **throttle and walk assist did nothing** | Buffers sized for the full 64 byte DMA buffer |
| KM5S checksum loop used an unchecked length byte from the display; handshake table index unchecked | Out of bounds reads, possible endless loop -> watchdog reset | Length and index bounded |
| Linker scripts gave the code all 32 KB flash, but the last 2 KB hold the emulated EEPROM | A bigger firmware would overwrite the hall angles / KV (bootloader layouts didn't even fit the chip) | App flash limited to 30 KB (26 KB with bootloader) |
| EEPROM variable table listed only 9 of 15 variables | KV and Kunteng settings lost when the EEPROM page fills up | Complete table |
| Speed value for No2/KingMeter displays overflowed 16 bit at low speed | Display showed random speeds like **99.9 km/h** | Clamped |
| `map()` divided by zero when the input range was empty | HardFault (controller stops) | Guarded |
| Autodetect saved hall angles even if not all 6 hall positions were seen | Rough motor after a bad calibration | Refuses to save, reports which halls are missing |
| KV detection stopped without saving when its 8 bit counter wrapped | KV not stored | Stops and saves before the wrap |
| Hall order check compared int16 -1 with 0xFFFF | Check was always true | Uses the EEPROM read status |
| Bafang battery percentage not clamped | Wrong battery display | Clamped to 0-100 % |
| PLL could shift by a negative count | Undefined behaviour | Clamped |
| Watchdog reset flag never cleared | Every later boot reported a watchdog reset | Latched once and cleared |
| Kunteng build referenced an undeclared variable | **Kunteng firmware did not compile** | Fixed |

### 3. New display protocols

- **Tongsheng VLCD5 / VLCD6 / XH18** (`DISPLAY_TYPE_TONGSHENG`, 9600 baud)
- **VESC UART** (`DISPLAY_TYPE_VESC`, 115200 baud): live values for VESC displays and apps (via a UART-BLE bridge)
  and current commands. Commands time out after 1 s and never override the brake. It is *not* a full VESC: VESC Tool
  cannot configure the motor.

Both are new and not yet tested on many devices - please report results.

### 4. Motor control on Lishui

The PC wizard starts with a Hall-capable build. [Automatic motor learning](#automatic-motor-learning)
selects the final build. Pure sensorless operation uses an open-loop start followed by the flux observer in
[`Src/sensorless.c`](Src/sensorless.c), derived from [Sensorless_VESC](https://github.com/EBiCS/EBiCS_Firmware/tree/Sensorless_VESC).
The desktop app has no manual sensorless checkbox.

### 5. Speed sensor and motor temperature on one wire

Many hub motors have one wire for the speed sensor *and* the temperature sensor (NTC between the signal and GND, the
speed sensor pulls the signal to ~0 V when the magnet passes). Connect that wire to an analog input, **AD1 (PB1)** or
**AD2 (PB0)**, with a pull-up resistor to 3.3 V, then in **Settings > Advanced**:

- *Speed/temperature wire on*: AD1 or AD2
- tick *use it for speed* and/or *use it for motor temperature*
- *NTC pull-up resistor* (ohm, measure it; NTC 10k B3950) and *speed pulse threshold* (ADC, default 100)
- *Motor temp derating start / maximum*: current is reduced smoothly between the two temperatures

Readings below the threshold count as speed pulses, readings above it are averaged for the temperature. Live data shows
the raw ADC value and the motor temperature for tuning.

### 6. Custom battery voltages and soft current ramps

- *Full charge voltage* and *Cutoff voltage* can be set freely (or choose "custom" battery) - e.g. for 13S at 54.0 V.
- **Regen** is ramped down to zero when the battery approaches the full charge voltage (no overcharging).
- **Motor current** is ramped down smoothly when the battery approaches the cutoff (instead of a hard stop), in every
  mode: PAS, throttle, walk assist, display and VESC commands.
- Both ramps use the same width, *Soft voltage ramp width* (default 1.0 V). Battery bars follow the two voltages.

**RPM limit** (basic settings *Wheel & speed*, electrical RPM, 0 selects 10800 on Hall 1.8): drive torque tapers to zero at this electrical speed with field weakening on or off. Electrical RPM = motor RPM × pole pairs. It cannot brake an overspeeding wheel.

**Field weakening** (advanced settings *Field weakening: ...*, off by default): more top speed once the battery
voltage is used up. Like VESC it adds a negative d current, but closed loop: the firmware keeps the voltage the
current controllers ask for at *voltage use* (default 90 %) of the maximum and moves the d current, at most *max
current* per *ramp*, only as far as that needs. So it gives just enough weakening for the load, and it works while
braking too: above the base speed the regen current stays controlled. Without it, asking for current above the base speed
gave uncontrolled regen in the simulation (22 A into the battery when 20 A of drive were asked). d and q current
together stay within the phase current, and while motoring the weakening goes back when the battery current is
over *battery current* (0 = the normal limit). The PWM stays on while weakening (no coasting). Motor simulator
(`python tools/motor_sim.py --fw`): top speed 0.91 x base without, 1.35 x with 15 A and 1.92 x with 25 A of weakening.
Live data shows the weakening current. The rotor and hall angles must be right (calibrate first): a wrong
d axis makes the "weakening" strengthen the field instead.

### 7. Runtime settings block

The numeric settings (currents, voltages, speed limit, wheel, gearing, PAS, ramps, temperatures, sensorless motor
parameters) and the simple on/off options (throttle, legal mode, torque sensor, torque on AD1, backpedal stop,
analog brake, external speed sensor, speed/temperature wire) are read at power-up from a 256 byte block at
`0x08007700` (`Inc/settings.h`). The firmware checks a magic, version, CRC-32 and plausible ranges; without a valid
block it uses `config.h` as before. This is what lets the Android app configure prebuilt firmware without a compiler.
Desktop builds write an empty block, so the desktop app and `config.h` keep working exactly as before.
The display protocol, hall/sensorless and the control-loop internals stay compile-time options.

Side effect: PAS assist now also works with *Throttle* switched off (before, the PAS current was only set inside
the throttle code, so a bike without throttle got no assist).

### 8. Kunteng (KT) controllers (new)

The apps ask at start whether you set up a **Lishui** controller (EBiCS, STM32) or a **Kunteng / KT**
controller (STM8S105: S06S, S12S, KT36/48 ...). For KT they install casainho's open source KT firmware with
bug fixes and motor control improvements ([`kunteng/`](kunteng/README.md), [changes](kunteng/CHANGES.md)) over
the SWIM pin of the same ST-Link V2: own SWIM driver in both apps, no ST Visual Programmer needed. All display
protocols of the Lishui firmware (KT, KingMeter 901U and 618U, Bafang LCD / 850C, No.2, Tongsheng, VESC UART,
EBiCS app), live data, field weakening (max angle, battery and phase current, ramp speed) and a hall
autodetect (both directions, measures the rotor offset instead of the fixed 202 of Q85/Q100 motors) in both apps. Settings are
read from the STM8 EEPROM at power up, so they can be changed in a second without reinstalling. The PC app needs
SDCC to build the KT firmware (`winget install SDCC.SDCC`) and Python `pyusb` + `libusb-package` for USB (it
offers to install them). Not tested on a real KT controller yet: test with the wheel lifted.

### 9. ionrise version (branch `ionrise`)

- **Startup melody + phase test** (Lishui and Kunteng): at power-up the motor windings play a short ionrise
  jingle (~1 s). The audio frequency voltage gives no torque on average, so the wheel doesn't move and no hall
  calibration is needed. Every note uses the next phase axis (A, B, C) and the phase currents are checked: an
  open phase wire or a dead MOSFET is reported (live view "Motor phases") and the motor stays off until the
  next power-up. Lishui: setting "Startup melody volume" (% of the phase current, 0 = off, default 50).
  The IONRISE Hall build leaves the melody out (`ION_STARTUP_MELODY`, default 0) and still runs the phase test.
  Kunteng: "Startup melody + phase test" on/off (half of the phase current limit, max 7 A). The brake or
  turning the wheel stops it.
- **Hall calibration starts backwards** (Lishui: backwards as set by "Reverse motor direction"): a geared hub's
  freewheel lets the motor turn without the wheel. The wizard has one safety tick (wheel lifted, brake released,
  hands away, chain off on direct drive motors) and afterwards asks "did the motor first turn backwards and
  then forwards?" - "No" reverses the direction setting (Kunteng: swap two phase and the matching two hall wires).
- **No debug build any more**: the debug display variant, UART debug printing (`print.c`), fast loop logging and
  "autodetect at every power-up" are removed - live data over the ST-Link replaces them. Saves flash.
- Apps named **IonRiseSetApp** (ionrise logo, EBiCS kept as the firmware name), firmware version "ionrise ...".

## Android app (setup from a phone)

`android_app/` is a Flutter app (**IonRiseSetApp** APK) with its own setup wizard,
Settings, Live data and Tools. It talks to an **ST-Link V2** plugged into the phone with a **USB OTG adapter**
(own ST-Link driver, no other app needed) and flashes **prebuilt firmware** that ships inside the APK: one per
display protocol, each for hall sensor and sensorless motors. Your settings go into the runtime settings block.

1. Install the APK (allow "install unknown apps"). Plug the ST-Link into the phone (OTG adapter), wire it to the
   controller like for the PC, switch the controller on. Android asks to allow USB access - tick *always*.
2. **Start first setup**: connect, unlock (once), your bike, install (about half a minute), motor calibration,
   direction, gear measurement, sensor test. Every step has **Back**, **Retry** and **Skip**.
3. Later: **Settings** -> change -> **Write to controller**. Only the settings block is rewritten (a second);
   changing the display or motor type installs the matching firmware again.

The app never erases or writes flash pages 30-31 (`0x08007800`-`0x08007FFF`, the hall angles and KV), checked in
code and in the unit tests. Unlocking the chip (read-out protection) erases the whole chip once, like on the PC.
Profiles are the same JSON as `setup_app/my_bike.json` (copy/paste in Settings).

Not possible from the phone: the Expert control-loop settings (PI gains, PLL, ADC timing, current calibration),
*Throttle sets target speed* and *Individual assist profile*. Use the desktop app for those. Live data and
calibration from the phone need firmware installed by the phone (it recognises its own builds by reading the flash
back); with a desktop build it offers to install its own.

The phone app is for **Lishui** controllers. Kunteng controllers are set up with the PC app (below).

Build: see [android_app/README.md](android_app/README.md).

## ESP32-C3 wireless flasher

`esp32_flasher/` turns an ESP32-C3 board (ESP32-C3 SuperMini, Lolin C3 Mini ...) into a wireless replacement for the
ST-Link. It opens a Wi-Fi hotspot (**EBiCS-Flasher**, password **ebics1234**) with a web page: open it in any
phone's browser (Android or iPhone, no app), and the ESP installs EBiCS over SWD by itself - same wizard, settings,
live data and calibration as the apps. All firmware variants are inside the ESP, so no internet is needed.

Wiring: **GPIO4 = SWCLK (green), GPIO5 = SWDIO (black), GND = GND (yellow)**; don't connect the red 3.3 V wire, power
the ESP from USB. The ready-made ESP image is built by GitHub Actions (artifact *EBiCS-Flasher-ESP32C3*, write it at
address 0x0). Details: [esp32_flasher/README.md](esp32_flasher/README.md). For Lishui controllers only.

## Kunteng controllers

Kunteng (KT) controllers - S06S (6 MOSFET, up to 15 A), S12S (12 MOSFET, up to 25 A), KT36/48 and similar -
have an STM8S105 chip instead of an STM32. EBiCS doesn't run on them, so they get the open source KT firmware
(casainho's, with bug fixes) instead. **Support for them is being added to the PC setup app and comes in the next
version of this repository.** How it works:

- Start `IonRiseSetApp.bat` and choose **Kunteng** on the first page (Lishui is the other choice).
- Wire the ST-Link V2 to the 4 pin header on the KT board: **3.3V, SWIM, GND, RST**. The ST-Link talks to the
  STM8 over the SWIM pin; no other programmer or software (STVP) is needed.
- The app asks for the controller type (6 or 12 MOSFET), battery cells, motor current, speed limit, wheel size,
  assist levels ..., builds the firmware with the free **SDCC** compiler and installs it.
- Unlocking the chip the first time erases the original KT firmware for good (no backup possible).
- Displays: **KT LCD3 / LCD5** (KT protocol). Speed limit and wheel size set on the display win over the app.


## What you need

**Hardware**
- A Lishui controller supported by EBiCS (STM32F103C6, "old generation" pinout - see `Documentation/`)
- An ST-Link V2 (the cheap USB stick clones work)
- A few jumper wires, a multimeter is very helpful
- The controller connected to motor and battery

**Software (Windows)**
1. [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html) - unlock, flash, live data
2. An ARM compiler: [STM32CubeIDE](https://www.st.com/en/development-tools/stm32cubeide.html) **or**
   [System Workbench for STM32](https://www.st.com/en/development-tools/sw4stm32.html) (Ac6). The app finds them by
   itself (it even unpacks System Workbench's compiler zip).
3. [Python 3](https://www.python.org/downloads/) is only required to run the Python source or rebuild the EXE.
4. This repository: *Code -> Download ZIP* and unpack, or `git clone https://github.com/ionrise/EBiCS-ClaudesFork.git`

**Home** checks for CubeProgrammer, the ARM compiler and make. The EXE bundles the Python runtime.
Keep it next to `Src/`, `Inc/`, `make/` and `setup_app/`. The PC uses the ARM tools to read ELF symbols
as well as to build firmware. Keep the matching `setup_app/last_flashed.elf` after installation.

## Wiring the ST-Link

The Lishui programming plug (white, 4 pins) usually has these colours - **check with a multimeter, colours vary**:

| Plug wire | Signal | ST-Link V2 pin |
|---|---|---|
| **black** (next to the arrow on the plug) | **SWDIO** - yes, black is *not* GND here | SWDIO (2) |
| **yellow** | **GND** | GND (4) |
| green | SWCLK | SWCLK (6) |
| red | 3.3 V | leave it **unconnected** when the battery powers the controller |

- GND: beep test against battery minus (thick black wire).
- Power the controller **from the battery**, switched on. The 3.3 V that cheap ST-Links report proves nothing.
- If the controller doesn't answer: check GND first, then swap SWDIO and SWCLK.

## First setup, step by step

1. Check the [hardware and tools](#what-you-need) and [SWD wiring](#wiring-the-st-link). Secure the bike with
   the driven wheel clear. Calibration can spin the motor in both directions and accelerate the wheel to full speed.
   Follow the clearance instructions in the wizard, including the chain precaution for direct drive.
2. Open **IonRiseSetApp.exe → Lishui → Continue**. Check **Home**, then click **Start first setup**.
   If a compatible controller already has settings you need, [read them first](#profiles-and-controller-readback).
3. **Connect** checks the link. **Unlock** is only for a protected controller. Read the erase warning before proceeding.
4. Under **Your bike**, select the correct display, battery limits, wheel size, current limits and inputs.
   Configure speed and temperature sensing on the next page. Check the selected profile before installing.
5. **Install** builds and writes the Hall-capable firmware. Keep power and the ST-Link connected throughout learning.
6. In **Motor calibration**, confirm the clearance check and click **Start calibration** once.
   Follow [the learning sequence](#automatic-motor-learning). Keep the throttle released and the pedals still.
7. Check **Motor direction** using the wizard's prompt for the detected mode. For Hall gearing, mark the tyre,
   click **Start measuring**, turn the wheel backwards exactly three revolutions by hand and click **Done**.
   Without Halls, enter **Pole pairs x gear ratio** manually or configure an external speed input.
8. Let the wizard reinstall if direction or gearing changed. Check brake, throttle, PAS, speed and temperatures
   on **Live data**. Stop on any unexpected motion, fault or overcurrent. [Read the trace](#oscilloscope)
   before resetting or rearming.

## Hybrid control

At startup and low speed the controller uses the Hall sensors. A flux observer estimates the rotor angle in
parallel from the motor model, applied voltage and measured current. The controller learns the angle offset
against the Halls. It needs a valid flux estimate and at least 8,192 eligible learning cycles before handover.

The **Hall + mode** and **Observer %** views on the scope show how the handover works.

| Mode | Meaning | What to look for |
|---|---|---|
| 0 | Hall control | Normal at low speed. Observer weight can still be fading out. |
| 1 | Handover or observer control | Above 50 electrical Hz, angles must agree within 20° for 512 consecutive control cycles. Weight then rises to 100% over about 16 ms. |
| 2 | Hall loss while on the observer | Continued operation requires full observer weight before loss and speed above 25 electrical Hz. Recovery checks consecutive adjacent Hall sectors in one direction. |
| 3 | Drive inhibited | The controller cannot rely on the angle. PWM is disabled. |

With valid Halls, the controller returns towards Hall control below 35 electrical Hz or after a sustained
angle disagreement over 45°. **Electrical Hz** counts electrical revolutions per second. For example,
wheel RPM = electrical Hz × 60 / (pole pairs × gear ratio). Mode 2 is a response to a fault during rotation.
A motor that starts without Halls uses a separate sensorless build.

## Automatic motor learning

The **Windows First setup wizard** coordinates the builds over ST-Link. Keep the app open. A display alone
cannot install the alternative build. Check the Hall plug first. Unplugged sensors can look like an unsensored motor.

1. The controller measures winding resistance at two current levels and inductance using a 1 kHz excitation.
   It derives the proportional and integral gains for both current axes. The gain calculation uses the higher
   of measured bus voltage and the profile's full-charge voltage. The measurements themselves use actual voltage.
2. The motor sweeps three **electrical** turns in each direction, backwards first according to the direction setting.
   The controller records which Hall transitions it saw in each pass.
3. The next step depends on the scan result.

| Scan result | What happens next |
|---|---|
| Six transitions in both directions | The firmware averages the forward and reverse edge angles, stores the Hall calibration and measures the speed constant (KV). It stays in hybrid mode. |
| Both sweeps complete with no edges, both masks empty and the input pins idle at 000 or 111 | After checking the fault and idle signals again, the PC installs a temporary measurement build. The motor spins again to measure resistance, inductance and flux linkage. A successful measurement allows the PC to install the final sensorless build and save the profile. |
| Partial transitions, interrupted scan, invalid measurement or protection trip | Learning stops. Inspect wiring, brake input and fault data. A generic calibration failure cannot select sensorless mode. |

The temporary measurement image disables ordinary propulsion. If installation stops there, resolve the fault
and return to the wizard's **Install** step. The final sensorless build needs valid measurements.

## Changing settings later

### Profiles and controller readback

- **Settings → Read** retrieves the active Lishui RAM settings and effective PI gains over ST-Link. The app
  checks the firmware against the saved ELF and validates the settings checksum. Review the summary, then name
  a new local profile. On older builds check the current scale inherited from the active profile. Display protocol
  and other compile-only options also come from the profile.
- Use the **Profile** list to switch bikes. **New** starts from defaults. **Save as...** copies current edits.
  **Rename** changes a saved profile's name. **Original** uses `setup_app/my_bike.json` for Lishui.
  Named profiles live in `setup_app/profiles/lishui/` or `setup_app/profiles/kunteng/`. Back them up before replacing the folder.
- **Save** only changes local settings. **Export profile** and **Import JSON** move profiles between PCs.
  **Save + install firmware** builds and flashes the selected settings. **Install last build again** reuses
  the previous binary, which may belong to another profile.
- For phone settings see [Android app](#android-app-setup-from-a-phone).

## Oscilloscope

**Offline:** choose **Trip 1** for the bundled [unloaded-wheel capture](setup_app/trip1.csv), or **Open CSV**
for a saved scope file. For older CSV files without timing and scale metadata, select the original sampling
interval and a profile with the correct current calibration first.

**With a controller:** use the matching `setup_app/last_flashed.elf` and the ST-Link. This is a triggered
recorder. Click **Read** to refresh the state and fetch available samples.

1. **Read** before **Arm**. The firmware arms at boot. If a trace is already present, use **Export CSV**
   before resetting, removing power or rearming. **Arm** replaces the controller's previous recording.
2. Select an interval and click **Arm** for a fresh capture. At the standard PWM rate, **1x** covers about
   16 ms, **8x** about 130 ms (hybrid default), and **16x** about 260 ms. Use 1x for fast current changes
   and 8x for the lead-up to a handover.
3. The first fault can trigger the capture automatically, including overcurrent, stall, throttle fault or
   Hall loss. **Trigger** requests a manual capture while armed. It sends no motor command.
4. Click **Read** again. **Triggered** means post-trigger samples are pending. If PWM stops, a partial trace
   may be all that is available. Save it before any further test. **Done** means the buffer is complete.
5. Hover for values, use the mouse wheel to zoom around the cursor, and double-click to reset the zoom.
   Switch between **Angle**, **Hall + mode**, **Observer %** and **Raw counts** on a hybrid trace.

A full capture has 256 samples. The first 64 precede the trigger. **0 ms** marks the trigger sample, with
timing resolution set by the selected interval. Pauses in PWM sampling can disappear from the time axis.
The top traces are filtered torque-axis current **Iq** and direct-axis current **Id**. Overcurrent protection
checks instantaneous phase currents over four consecutive control cycles. A low Iq on the graph can therefore
coexist with a phase overcurrent. PWM shutdown can itself change the recorded mode at the trigger.

On builds with trip diagnostics, the panel also lists up to three events with raw and filtered throttle ADC,
idle offset, mapped current request, PI target and PWM cycles. Save these details separately from the trace CSV.

## Motor simulator

**Motor simulator** runs entirely on the PC. It uses the profile's phase and battery limits, ramp and full-charge
voltage. Check the example motor values against your motor before comparing results. This model uses
38 mA per ADC count and a fixed electrical speed.

| Input | Meaning |
|---|---|
| R, L, Flux | Phase resistance in mΩ, inductance in µH and flux linkage in mWb |
| Bus, Speed | Present DC bus voltage in V and electrical frequency in Hz |
| Step, Ramp | Positive Iq request in A and time in ms to ramp from zero to the profile's full phase current |
| Angle | Simulated rotor angle error applied at 0 ms in electrical degrees |
| Kp, Ki | Manual proportional and integral gains, used on both axes |

**Compare PI** runs the manual and calculated gains against the same inputs. Hover over the plots to inspect
the result. The view selector offers **Phase peaks**, **Iq / Id**, **Battery** and **Duty %**. Check phase
peaks and the trip status as well as how closely Iq tracks the request. **Export CSV** saves the simulation
series for analysis. These files have a different layout from oscilloscope captures.

### Worked example at 500 electrical Hz

1. Use a 10S profile with 42 V full charge, 28 A phase current and 18 A battery current. Click **PI2 example**.
   Check R = 55 mΩ, L = 71 µH, flux = 10.46 mWb, bus = 33.2 V, step = 10 A, ramp = 300 ms and angle = 0°.
2. Enter **106 / 5** as manual Kp / Ki. Start at **120 Hz** and click **Compare PI**. The automatic calculation
   gives **107 / 5** for these inputs. These values are specific to this example.
3. Change speed to **500 Hz** and compare again. The model needs about **33.49 V** phase peak but has only
   **18.91 V** available. Both runs can trip during initialization, before the current step. Changing PI gains
   cannot make up that voltage difference.
4. **95% Hz** sets the simulation speed to 95% of the estimated frequency ceiling at Id = 0, rounded down.
   Here the ceiling is 278.8 Hz and the button selects **264 Hz**. This changes only the simulation.
5. Return to **120 Hz** and try **Angle +60°** to see how an angle error can produce a current spike.
   This is a hypothetical disturbance. It does not identify the cause of the recorded Trip 1 event.

The model assumes an ideal rotor angle apart from the selected step. It does not reproduce wheel mechanics,
Hall faults, hybrid switching or field weakening. The comparison never sends gains to the controller.

## Display protocols

| In the app | Displays | Notes |
|---|---|---|
| KingMeter 5S / KM5S / 901U | KM5S, EN06, many multi-protocol displays ("5S") | **Recommended**, most complete |
| KingMeter J-LCD / 618U | J-LCD | |
| Bafang LCD | Bafang 1200 baud displays, "Blaupunkt" | |
| Bafang 850C / 860C | Bafang color displays | |
| Kunteng | KT-LCD3 / LCD5 / LCD8 | |
| UART No.2 | S866 and other "protocol 2" displays | Assist level, light, walk assist |
| Tongsheng | VLCD5, VLCD6, XH18 | New |
| VESC UART | VESC displays / apps | New, telemetry + current command |
| EBiCS app | EBiCS BLE module + Flutter app | |
| IONRISE display (iondisp) | [LCD8H with IonRise firmware](https://github.com/ionrise/iondisp-LCD8H) | Shared settings and telemetry |

**Multi-protocol displays:** set the display to **5S / KM5S** and choose KM5S in the app. Protocols without a public
specification (APT, KDS ...) are not supported.

## Troubleshooting

| Symptom | Try |
|---|---|
| "ST-Link NOT found" | Other USB port, no hub; LED on the ST-Link must light |
| "controller does not answer" | Controller switched on from the battery? GND connected (yellow on Lishui plugs)? Swap SWDIO/SWCLK |
| Unlock fails | Same as above, then switch the controller off and on and retry |
| Calibration fails, "not all hall positions found" | Hall plug (5 thin wires), wheel must turn freely; switch off/on and retry |
| Motor runs rough after calibration | Run the calibration again; leave the PLL off (Expert tab) |
| Display shows nothing / error 30 | Wrong protocol or display TX/RX swapped; on multi-protocol displays choose 5S |
| Throttle does nothing | Live data: does the throttle value rise? Is "Brake" off? Battery above the cutoff? |
| Wrong speed on the display | Run the gearing step again (Settings -> "Pole pairs x gear ratio") |
| Walk assist too weak | Settings -> "Walk assist current" |
| Sensorless motor doesn't start / runs rough | Expert tab: adjust angle offset in small steps, check inductance/resistance; low current first |
| Speed jumps when the motor gets warm | Raise *speed pulse threshold* (Live data shows the raw value) |
| Motor stops early when the battery is low | Lower *Cutoff voltage* or the *Soft voltage ramp width* |

## For developers

- Rebuild the Windows EXE from the repository root with `python -m pip install pyinstaller pillow pyusb libusb-package`
  followed by `python setup_app/build_windows.py`. Close the running EXE first.
- Run the offline regression suite with `python -m unittest discover -s setup_app -p "test_*.py"`.
  The scope and PI model are in [ion_lab.py](setup_app/ion_lab.py). The motor model is in [motor_sim.py](tools/motor_sim.py).
- The wizard checks `ui8_setup_no_halls`, both scan masks, progress and fault state before the measurement build.
  State 4 alone never authorizes a sensorless fallback.

- Firmware sources: `Src/`, `Inc/`. `Inc/config.h` is generated by the app.
- Build by hand: `Start_Compiling.bat` (or let the app do it; it uses the same makefiles in `make/`).
- Flash the last build again: `Flash_Only.bat`.
- Setup mailbox (`Src/main.c`): `ui8_setup_cmd` (write 1 to start hall + KV calibration while the motor is off),
  `ui8_setup_state` (0 idle, 1 hall scan, 2 KV, 3 done, 4 failed), `ui8_setup_progress`, `ui8_setup_halls_found`,
  `ui8_hall_calibrated`, `ui32_hall_events`, `ui32_pas_events`, `ui32_setup_magic` = `0xEB1C5002`.
  The app reads/writes them with `STM32_Programmer_CLI` in hot-plug mode, addresses come from the ELF.
- New display drivers: `Src/display_tongsheng.c`, `Src/display_vesc.c`.
- Runtime settings: `Inc/settings.h` (layout), `Src/settings.c` (defaults from `config.h`, checks), Python reference
  `ebics_core.settings_block()`, Dart `android_app/lib/firmware/settings_block.dart`. Keep all three in sync and bump
  `EBICS_SETTINGS_VERSION` when the layout changes.
- `python setup_app/build_variants.py` builds every display x hall/sensorless firmware with symbol maps into
  `android_app/assets/firmware/` (plus `manifest.json` and settings-block test vectors for the app's unit tests).
- Flash layout: code `0x08000000`-`0x080076FF`, settings block `0x08007700`-`0x080077FF`, emulated EEPROM
  `0x08007800`-`0x08007FFF` (never part of an image).

---

*Original upstream README below.*

This project has reached a certain maturity, use is always at your own risk. The authors do not accept any liability for damage to property or personal injury!

The [master]([https://github.com/ShalokShalom/EBiCS_Firmware/wiki](https://github.com/EBiCS/EBiCS_Firmware/tree/master) branch supports sensored motors, Bafang-, Kunteng- Kingmeter-Displays, and debugging.

User-specific settings can be done in a user-friendly GUI.

Throttle, torque-simulation, and torque-sensor modes are available.

The [sensorless_VESC](https://github.com/EBiCS/EBiCS_Firmware/tree/Sensorless_VESC) branch has adapted the VESC's sensorless control. It was recently optimized for a Fischer ETH 1606 bike.
Of course, it will work with other motors, too.

A short tutorial can be found in the [Wiki](https://github.com/EBiCS/EBiCS_Firmware/wiki).

Helpful links:

[vector-control-for-dummies](https://www.switchcraft.org/learning/2016/12/16/vector-control-for-dummies "vector-control-for-dummies")

[space-vector-pwm-intro](https://www.switchcraft.org/learning/2017/3/15/space-vector-pwm-intro "space-vector-pwm-intro")

[UM1052 - STM32F PMSM single/dual FOC SDK v4.3](https://www.st.com/content/ccc/resource/technical/document/user_manual/5e/5e/d2/cb/07/35/45/a6/CD00298474.pdf/files/CD00298474.pdf/jcr:content/translations/en.CD00298474.pdf "UM1052 - STM32F PMSM single/dual FOC SDK v4.3")

[RM0008 Reference Manual STM32F103xx](https://www.st.com/content/ccc/resource/technical/document/reference_manual/59/b9/ba/7f/11/af/43/d5/CD00171190.pdf/files/CD00171190.pdf/jcr:content/translations/en.CD00171190.pdf)

[System Workbench for STM32](https://www.st.com/en/development-tools/sw4stm32.html)

[Sensorless approach VESC](http://cas.ensmp.fr/~praly/Telechargement/Journaux/2010-IEEE_TPEL-Lee-Hong-Nam-Ortega-Praly-Astolfi.pdf)

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.
