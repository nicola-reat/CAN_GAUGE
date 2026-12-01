<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="Docs/images/can-gauge-logo-dark.png">
    <source media="(prefers-color-scheme: light)" srcset="Docs/images/can-gauge-logo-light.png">
    <img src="Docs/images/can-gauge-logo-dark.png" alt="CAN_GAUGE" width="560">
  </picture>
</p>

<p align="center">
  <b>A round display that reads a 0-5 V sensor or any CAN signal, shows it, and sends it on the CAN bus.<br>
  Configured and updated over CAN, no cable, no recompiling.</b>
</p>

<p align="center">
  <img alt="MCU" src="https://img.shields.io/badge/MCU-ESP32--S3-1E7BFF">
  <img alt="ESP-IDF" src="https://img.shields.io/badge/ESP--IDF-5.5-2BB6E8">
  <img alt="LVGL" src="https://img.shields.io/badge/LVGL-9.3-1E7BFF">
  <img alt="CAN" src="https://img.shields.io/badge/CAN-125%E2%80%931000%20kbit%2Fs-2BB6E8">
  <img alt="Firmware" src="https://img.shields.io/badge/firmware-1.1.0-22C55E">
  <img alt="Status" src="https://img.shields.io/badge/status-testing%20on%20the%20car-F5A524">
</p>

CAN_GAUGE is a small custom board (ESP32-S3 + 1.85" round display) built for
my BMW E36 race car. The fuel tank is in the boot, behind a foam baffle, so it
is hard to know how much fuel is left: the board is fixed **on the inside of a
window** and read from outside.

It measures a classic 0-5 V sensor (a fuel float, but any 0-5 V sensor works),
turns the voltage into a real value with a calibration table, checks the
sensor, raises alarms, shows everything on the round display and puts the
value on the CAN bus for the other boards of the car. All the settings can be
changed from a PC with [BusWrench](https://github.com/nicola-reat/BusWrench),
and the firmware itself is updated **over CAN**.

The value can also come **from the CAN bus** instead of the sensor: any signal
of any frame (11 or 29-bit ID), for example the coolant temperature sent by an
ECU. The gauge then becomes a display for a value that is already on the bus.

> Several gauges can live on the same bus (fuel, oil pressure, ...): every
> board has its own node ID, name, unit and icon.

## Features

**Measurement**
- **Analog input 0-5 V**: 64 samples averaged for each reading, then a moving
  average (50 ms to 10 s, default 1 s) so the value does not jump.
- **Calibration table**: 2 to 16 points (voltage → value), with linear
  interpolation. It also works the other way round (full tank = low voltage).
- **Sensor supervision**: wire cut, short to ground and short to 5 V are
  detected and reported (limits are adjustable). A fault is started and ended
  only after half a second of stable readings, so a spike does not trigger it.
- **Alarms**: low, very low and high, each with enable, threshold, hysteresis
  and delay, plus an "ignore for the first seconds after power on" time. During
  a sensor fault all alarms are off.

**Value from the CAN bus** (new in 1.1.0)
- **Source chosen from BusWrench**: the 0-5 V sensor (default) or a signal
  inside a CAN frame sent by another device (ECU, PDM, another gauge).
- **Standard and extended IDs**: 11-bit and 29-bit frames (for example a
  MegaSquirt ECU). The board keeps talking to BusWrench on 11-bit IDs.
- **Signal described like in a DBC file**: start bit, length (1 to 32 bits),
  byte order Intel (little endian) or Motorola (big endian), signed or
  unsigned, then `value = raw × factor + offset`.
- **Timeout**: when the frame stops for longer than the timeout (50 ms to 10 s,
  default 500 ms) the display shows `NO SIGNAL` and the alarms are off.
- **Scale of the ring**: the values of the empty and of the full ring are set
  freely, also the other way round (the ring fills while the value goes down).
- Alarms, decimals, unit and icon work as with the sensor.

**Display** (1.85", 360 × 360, ST77916, LVGL 9)
- **Ring of 36 segments** along the border: the lit segments follow the level
  (with the sensor, 0 % and 100 % are the lowest and highest value of the
  calibration table; with the CAN source, the empty and full ring values),
  the color follows the alarms: green, orange (low), red blinking (very low or
  high). Sensor fault: whole ring red and blinking, `- - -` in the center (or
  the last valid value, as chosen).
- **Big number in the center**: the percentage (default, right for a tank),
  or the value with its unit (right for a temperature or a pressure).
- **Peak memory**: lowest and highest value since power on. The display can
  show one of them as a white segment on the ring and as a text below the
  value (`MAX 96.4 °C`). Both can be read and reset from BusWrench. Off by
  default.
- **Icon, name, percentage and value with its unit**, all set from BusWrench.
  10 icons are built into the firmware (fuel, oil, coolant temperature, oil
  temperature, temperature, pressure, battery, turbo, brake temperature,
  engine) and take the alarm color.
- **Brightness** from 5 to 100 %, changed live from BusWrench.
- **Start-up screen**: team logo at full brightness for 3 s with firmware
  version, node ID and bus speed, then a fade to the gauge and a rainbow sweep
  of the ring as a test of the panel.
- **Firmware update on the screen**: progress arc, percentage, KB received,
  speed, time left, then *verifying*, *update OK* or *update failed* with the
  reason.
- **Identify**: the display blinks white with the gauge name, to find the right
  board among several.

**CAN bus**
- **Speed** 125, 250, 500 or 1000 kbit/s (default 500), set from BusWrench.
- The value is sent every 100 ms by default (20 to 500 ms), together with the
  voltage, the alarm flags and a frame counter.
- **Configuration over CAN**: every setting of this page. Values work at once
  and can be saved in the permanent memory (NVS) or reset to the factory values.
- **Firmware update over CAN** with 256-byte blocks, an acknowledgement for each
  block, retries and a CRC32 check of the whole image. Two OTA partitions: the
  running firmware is never touched, and a new firmware that does not prove it
  works is **rolled back by itself** (see [below](#firmware-update-over-can)).
- **Diagnostics**: uptime, reset reason, CAN error counters, temperature,
  flash partitions and git commit of the running firmware, readable from the PC.
- **Remote actions**: reboot, identify and manual rollback.

## Hardware

| | |
|---|---|
| MCU | ESP32-S3-WROOM-1-N, 8 MB flash, 8 MB PSRAM |
| Display | 1.85" round LCD, 360 × 360, ST77916 (connector compatible with the Waveshare ESP32-S3-AUDIO-Board display, touch not used) |
| Sensor input | 0-5 V on an ADC channel (GPIO4), through a divider and an op-amp stage (gain 0.67) |
| CAN | on-board transceiver, 125-1000 kbit/s, switchable termination (TX GPIO48, RX GPIO47) |
| Backlight | PWM on GPIO6 |
| Power | 12 V from the car, with protection, 12 V → 5 V buck converter (LV3842) |
| Programming | USB-C (with auto-reset) for the first flash; then CAN |
| Connector | 8-way Molex: sensor signal, 5 V for the sensor, GND, ignition, CAN L, CAN H, +12 V |

In this revision the input is a classic 0-5 V sensor (no NTC) and the ignition
input is not used by the firmware yet.

The schematic and the PCB are in [`PCB/`](PCB), the enclosure in
[`3D/Case`](3D/Case).

### Resistive fuel sender

Many fuel senders are not 0-5 V sensors but variable resistors. The one used
on the car is **91 Ω empty, 1 Ω full**, in a **20 L** tank. It is turned into a
voltage with a pull-up to 5 V:

```
5 V ── 100 Ω ──┬──── sensor input
               │
              10 Ω  (in series, close to the sender)
               │
            sender 1..91 Ω
               │
              GND
```

The 10 Ω in series keeps the voltage above the "short to ground" limit when the
tank is full, so the factory fault limits (250-4600 mV) can stay. Calibration
table for this sender (voltage measured at the connector):

| mV | 495 | 833 | 1124 | 1377 | 1599 | 1795 | 1970 | 2126 | 2268 | 2396 | 2512 |
|----|-----|-----|------|------|------|------|------|------|------|------|------|
| L  | 20 | 18 | 16 | 14 | 12 | 10 | 8 | 6 | 4 | 2 | 0 |

Suggested alarms for 20 L: low 8.0 L, very low 4.0 L, hysteresis 0.5 L.
These values are calculated: measure the real tank (known liters → voltage)
and correct the points from BusWrench.

## Part of a bigger system

CAN_GAUGE is one of the boards of the car and it is managed by BusWrench:

| Project | What it is |
|---------|-----------|
| **CAN_GAUGE** (this repository) | Gauge with a round display: one 0-5 V input, or any signal read from the bus |
| [**BusWrench**](https://github.com/nicola-reat/BusWrench) | Windows app: bus scan, firmware update over CAN, configuration of the boards |
| [**CAN_PDM**](https://github.com/nicola-reat/can_pdm) | Power distribution module (STM32F446) |

## How it talks on the bus

Standard 11-bit frames, little endian. The board has a node ID (default `0x45`,
changeable from BusWrench, 1 to `0x7F`) and the IDs are derived from it:

| ID | Direction | Content |
|----|-----------|---------|
| `0x500 + node` | board → all | **Sensor value**, sent by itself every 100 ms |
| `0x600` | PC → all | Broadcast, only `SCAN` is accepted |
| `0x600 + node` | PC → board | Commands |
| `0x680 + node` | board → PC | Replies and heartbeat (every second) |
| `0x700 + node` | PC → board | File data during an update |

**Sensor frame (`0x500 + node`, 6 bytes)**

| Byte | Content |
|------|---------|
| 0-1 | value × 10 (i16). `FF FF` = no valid value yet |
| 2-3 | voltage at the connector, mV (u16) |
| 4 | flags: bit 0 no valid value (sensor fault, or no CAN signal), bit 1 low alarm, bit 2 high alarm, bit 3 very low alarm, bit 4 no CAN signal |
| 5 | frame counter (0..255), it stops if the board stops |

Example: `0x545  C8 00  D0 07  00  2A` = 20.0, 2000 mV, no alarms, frame 42.

With the CAN source the value comes from the chosen frame, and bytes 2-3 still
carry the voltage of the 0-5 V input.

The sensor frame is not sent during a firmware update.

The full protocol (update sequence, details, parameters) is documented in the
[BusWrench README](https://github.com/nicola-reat/BusWrench#how-it-works) and
defined in [`FW/CanGauge/main/can_update_proto.h`](FW/CanGauge/main/can_update_proto.h).
A DBC file for [SavvyCAN](https://www.savvycan.com/) with every frame, parameter
and value table is in [`FW/Can_gauge_DB.dbc`](FW/Can_gauge_DB.dbc).

### Node ID and bus speed

Both are saved in the board **at once** and used **from the next start**; the
factory reset does not change them, so a board never disappears from the bus
by mistake. From BusWrench the board is restarted for you, and when the speed
changes BusWrench moves to the new speed too and scans again.

If a board does not answer, it is almost always at another speed: the start-up
screen shows it (`FW 1.1.0   ID 0x45   500k`). Set the same speed in the
BusWrench settings and scan again.

## Configuration with BusWrench

Connect a PEAK PCAN-USB to the bus, open BusWrench, scan, select the gauge and
open **Configuration**:

- **Sensor**: calibration table with a curve graph (drag the points, or
  "capture" the live voltage), filter time and fault limits, live value.
- **Display**: name, unit, icon, decimals, what to show on a fault (`- - -` or
  the last valid value), brightness (live, with a slider), and a preview.
- **Alarms**: three alarms with threshold, hysteresis and delay, and the live
  state read from the board.
- **CAN**: node ID, bus speed, period of the sensor frame, and a live view of
  the frame byte by byte.
- **Input**: where the value comes from. For a CAN signal, type the ID or pick
  it from the list of IDs seen on the bus: the 8 data bytes of that frame are
  shown live, a click on a byte chooses where the value starts, then length,
  byte order, sign, factor and offset. A preview shows the value computed with
  the settings on screen, next to the value the gauge shows now, so you can
  check that they match before sending. The same tab sets the scale of the
  ring, the big number in the center and the peak memory (with the live
  lowest/highest value and a reset button).

**Send to board** applies the values at once, **Save on board** keeps them
after a power off, **Factory** restores the factory values (node ID and bus
speed excluded). Parameters are refused while a firmware update is running.

| Parameter | Default |
|-----------|---------|
| Source of the value | 0-5 V sensor |
| Name / unit / icon | `FUEL` / `L` / fuel |
| Decimals | 1 |
| On sensor fault | `- - -` blinking |
| Brightness | 80 % |
| Big number in the center | percentage |
| Peak on the display | none |
| CAN source: timeout / ring | 500 ms / 0.0 to 100.0 |
| Filter | 1000 ms |
| Fault limits | below 250 mV or above 4600 mV |
| Sensor frame period | 100 ms |
| Low alarm | 12.0, on |
| Very low alarm | 6.0, on |
| High alarm | 60.0, off |
| Hysteresis / delay | 1.0 / 2.0 s |
| Ignore alarms after power on | 5 s |
| Node ID | `0x45` |
| Bus speed | 500 kbit/s |

The calibration table of a new board holds **example values**: measure your own
tank (known liters → voltage) and write the real points.

## Firmware

**Requirements**
- [ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/get-started/) 5.5,
  with the ESP-IDF extension of VS Code (or the command line)
- The board connected by USB-C

### Build and first flash

**With VS Code** (also the first time on a new PC):

1. Open the folder `FW/CanGauge`.
2. Connect the board by USB-C.
3. **ESP-IDF: Set Espressif Device Target** → choose **esp32s3**, then the
   board connected to the COM port.
4. **ESP-IDF: Full Clean**.
5. **ESP-IDF: Build**, then **Flash** and **Monitor**.

The target must be set before the first build: VS Code keeps its own target and
it wins over `CONFIG_IDF_TARGET` of `sdkconfig.defaults`. With the wrong target
(plain esp32) the build stops with errors like
`TEMPERATURE_SENSOR_CLK_SRC_DEFAULT undeclared`. After changing the target, or
after adding new source files, always do a **Full Clean**.

**From the command line:**

```bash
cd FW/CanGauge
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash monitor
```

`sdkconfig.defaults` already holds the settings of the project (CPU at 240 MHz,
8 MB flash, the two OTA partitions of `partitions.csv`, application rollback,
LVGL fonts). The file `sdkconfig` is generated and is not in git: after a change
of `sdkconfig.defaults`, delete `sdkconfig` and build again.

### Firmware update over CAN

1. **Build** produces `build/CanGauge.bin`.
2. In BusWrench: **Scan**, select the board, **Update Firmware**, choose
   the `.bin` and **Start Update**. The display of the board shows the
   progress at full brightness.
3. The board restarts on the new firmware, which starts **on trial**: it is
   confirmed only when the CAN bus works (a frame received, controller
   running), the sensor task reads and the display is started. If this does not
   happen within 2 minutes, the board marks the new firmware invalid and the
   bootloader starts the previous one again.

If the transfer stops (cable unplugged, PC closed: 10 s without data, or
"Cancel" in BusWrench) the update is cancelled and the board keeps running its
firmware. The version is set by `PROJECT_VER` in `FW/CanGauge/CMakeLists.txt`.

**Flash layout (8 MB)**

| Partition | Address | Size |
|-----------|---------|------|
| nvs | `0x9000` | 24 KB |
| otadata | `0xF000` | 8 KB |
| phy_init | `0x11000` | 4 KB |
| ota_0 | `0x20000` | 3.5 MB |
| ota_1 | `0x3A0000` | 3.5 MB |

### Icons and start-up logo

Both are images built into the firmware, generated by two scripts that use only
the standard Python library (the Python of ESP-IDF is enough). Run them from
`FW/CanGauge`, then build again.

- **Icons**: PNG files 64 × 64, white on transparent, in `icons/`, numbered
  without gaps (`00_fuel.png`, `01_oil.png`, ...). The number is the icon ID
  used by BusWrench. To add one: put `10_name.png` in the folder, run
  `python tools/make_gauge_icons.py`, raise `GAUGE_ICON_COUNT` in
  `main/gauge_icons.h`, and add the same PNG and its name to BusWrench
  (`BusWrenchContent/images/gauge` and the `gaugeIcons` list of `App.qml`).
  The SVG sources are next to the PNG files. Icons: Material Design Icons by
  Pictogrammers, Apache 2.0 license.
- **Logo**: `images/splash_logo.png`, 280 × 280, on a pure black background.
  Run `python tools/make_splash_logo.py`.

The display layout (positions, fonts) is designed in SquareLine Studio 1.6.3,
project in `FW/SquareLine/CanGauge_UI`. The files of `components/ui` are
generated by SquareLine and overwritten at every export: the code that brings
the screen to life lives in `main/`. Keep the names `ui_ScreenGauge`,
`ui_ImgIcon`, `ui_LabelName`, `ui_LabelPercent`, `ui_LabelLiters` and
`ui_LabelWarn` in the editor.

## Project structure

```
PCB/                         Schematic and PCB
3D/Case/                     Enclosure
Docs/                        Documents and images
FW/
├── Can_gauge_DB.dbc         DBC file for SavvyCAN
├── SquareLine/CanGauge_UI/  SquareLine Studio project of the display
└── CanGauge/                ESP-IDF project
    ├── main/
    │   ├── main.c             start-up sequence, identify, firmware confirmation
    │   ├── can_node.c         CAN protocol: scan, update, parameters, sensor frame
    │   ├── can_update_proto.h CAN IDs and codes (shared with BusWrench)
    │   ├── adc_sensor.c       ADC, filter, fault detection, calibration table
    │   ├── gauge_input.c      source of the value: 0-5 V sensor or CAN signal, peak memory
    │   ├── gauge_cfg.c        name, unit, icon, decimals, fault mode, brightness, frame period,
    │   │                      big number, peak shown
    │   ├── gauge_alarm.c      alarms
    │   ├── gauge_display.c    ring, texts and colors of the gauge screen
    │   ├── gauge_icons.c      icons (generated)
    │   ├── update_screen.c    firmware update shown on the display
    │   ├── splash_screen.c    start-up screen
    │   └── splash_logo.c      logo (generated)
    ├── components/
    │   ├── lcd_st77916/       display driver and backlight
    │   └── ui/                SquareLine Studio user interface (generated)
    ├── icons/                 icon sources (SVG, PNG)
    ├── images/                start-up logo
    ├── tools/                 make_gauge_icons.py, make_splash_logo.py
    ├── partitions.csv
    └── sdkconfig.defaults
```

## Known issues

- **Short white flash at power on**: until the bootloader has finished, the
  backlight pin (GPIO6) floats. The firmware holds it low as its first action,
  but the first few hundred milliseconds are hardware: a 10 kΩ pull-down from
  GPIO6 to GND removes it (planned for the next revision).

## Roadmap

- [x] Power supply, CAN interface, analog front-end, ESP32-S3 and display
- [x] 0-5 V sensor: filter, calibration table, fault detection
- [x] Sensor frame on the CAN bus
- [x] Configuration of everything over CAN (BusWrench)
- [x] Alarms with threshold, hysteresis, delay and start-up time
- [x] Firmware update over CAN with automatic rollback
- [x] Diagnostics, reboot, identify, rollback
- [x] Live display: ring, value, name, unit, icon and alarm colors
- [x] Bus speed and brightness set from BusWrench
- [x] Start-up screen and firmware update shown on the display
- [x] Sensor frame and parameters in the DBC file
- [x] Value from any CAN signal (11 or 29-bit ID), with timeout and scale of the ring
- [x] Big number in the center: percentage or value with its unit
- [x] Peak memory (lowest and highest value since power on)
- [ ] Tests on the car (noise, cranking voltage, real tank calibration)
- [ ] Gallery: photos, screenshots and renders
- [ ] Enclosure
- [ ] Next hardware revision: pull-ups selectable by software, 5 V
      measurement, TVS on the sensor input, pull-down on the backlight pin,
      termination switched by software, ignition input, ambient light sensor
      for automatic brightness

## Contributing

Issues and pull requests are welcome, especially for the protocol, the display
UI and the enclosure.

## License

See [`LICENSE`](LICENSE). Icons: Material Design Icons by Pictogrammers,
Apache 2.0.
