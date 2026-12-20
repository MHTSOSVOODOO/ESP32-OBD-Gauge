# OBD Gauge

An open-source OBD-II gauge for the **ESP32**, **ESP32-S3** and **ESP32-C5** on a cheap **2.4"/2.8" 240×320 SPI TFT**
(ILI9341 or ST7789, XPT2046 touch). It talks to an **ELM327** adapter over **Wi-Fi** (both chips) or
**Bluetooth Classic** (original ESP32 only) and shows live engine data, a 60 s graph, an acceleration timer
and your trouble codes.

**Flash it from the browser:** https://mhtsosvoodoo.github.io/ESP32-OBD-Gauge/ (Chrome or Edge on a computer)

## Features

| Page | What's on it |
|---|---|
| **Dash** | Segmented tacho with redline and shift light (+ buzzer), big speed readout, three configurable tiles |
| **Grid** | Six tiles; tap one to change its channel, long-press to reset its min/max |
| **Graph** | 60 s auto-scaled history of any channel (tap left/right half to change channel) |
| **Perf** | 0-50 / 0-100 / 80-120 km/h and 0-400 m (or 0-30/0-60/50-70 mph, ¼ mile) with best-run memory |
| **Codes** | Stored, pending and permanent DTCs, MIL status, clear codes (asks for confirmation) |
| **Settings** | Everything on screen; strings (passwords, IP) via the web page |

Channels: rpm, speed, coolant, intake air, MAP, **boost** (MAP − baro), throttle, load, short/long fuel trims
(both banks), ignition timing, MAF, fuel level, baro, ECU voltage, **battery** (adapter `ATRV`), oil temp,
ambient, fuel rate, **fuel economy** (from PID 5E or MAF + speed), pedal, commanded lambda, run time.
Channels the car doesn't support are skipped automatically.

Other bits:

- **Fast polling on CAN cars:** up to 6 PIDs per request plus the ELM327 "expected responses" digit, with automatic
  fallback for adapters/ECUs that don't cope. Only the channels on screen are polled; rpm/speed/MAP every cycle,
  temperatures once a second.
- **Alarms:** coolant, oil and battery voltage thresholds flash the status bar and beep.
- **Web page** on the gauge (`http://192.168.71.1` on its own hotspot): all settings, live data, read/clear codes,
  and a raw ELM327 terminal.
- **Updates keep your settings:** the web flasher writes the bootloader, partition table and app separately,
  so settings, touch calibration and perf bests survive an update (unless you choose to erase).
- **Serial console** at 115200 baud (`help`, `status`, `live`, `get`, `set`, `raw ATRV`, `dtc`, ...).
- **Subaru SSM1/SSM2:** reads 1990s Subaru ECUs directly (ESP32 / ESP32-S3 + a K-line or TTL front-end).
- **Demo mode:** a simulated ELM327 + car runs through the same parser and polling code — good for bench testing.
- Flicker-free drawing: the screen is rendered in 40-pixel strips into two small DMA buffers (no 150 KB frame
  buffer needed next to Wi-Fi/Bluetooth).

## Hardware

- ESP32 DevKit (WROOM-32) **or** ESP32-S3-DevKitC-1, **or** the all-in-one
  [4.0" ESP32-32E display board](#40-esp32-32e-display-board) (no wiring for the display),
  **or** a [LilyGO T-Display](#lilygo-t-display-test-build) (1.14", test build)
- For 1990s Subarus: no ELM327 needed, see [Subaru SSM](#subaru-ssm-1990s-subarus-no-elm327)
- 2.4" or 2.8" 240×320 SPI TFT module with XPT2046 touch (the red "TJCTM24024-SPI"-style boards).
  ILI9341 and ST7789 versions both work — pick yours in **Settings → Panel driver**.
- ELM327 adapter: **Wi-Fi** (defaults: network `WiFi_OBDII`, `192.168.0.10:35000`) or **Bluetooth Classic**
  (ESP32 only; default name `OBDII`, PIN `1234`)
- Optional: active 3.3 V buzzer

### Wiring

The display and the touch controller share the SPI bus (SCK, MOSI, MISO) and have separate chip selects.

| Display pin | ESP32 | ESP32-S3 |
|---|---|---|
| VCC | 3V3 | 3V3 |
| GND | GND | GND |
| CS | 5 | 10 |
| RESET | 33 | 8 |
| DC | 27 | 9 |
| SDI (MOSI) **and** T_DIN | 23 | 11 |
| SCK **and** T_CLK | 18 | 12 |
| LED (backlight) | 32 | 7 |
| SDO (MISO) **and** T_DO | 19 | 13 |
| T_CS | 26 | 6 |
| T_IRQ (optional) | 35 | 5 |
| Buzzer + (optional) | 25 | 15 |

On these modules the **J1** pad is bridged for a 3.3 V supply and left open for 5 V.
Pins are in [`firmware/OBDGauge/Config.h`](firmware/OBDGauge/Config.h) if you need to change them.
The **BOOT** button on the dev board is used as a page button (short press: next page; long press: page action).

### ESP32-C5 Wardriver build

A third build runs on the **ESP32-C5 Wardriver** prototype hardware (from the ESP32-Wardriving project)
without any rewiring: same display, SD, GPS, encoder and button pins.

| Part | ESP32-C5 GPIO |
|---|---|
| TFT (ILI9341) CS / DC / RESET | 8 / 9 / tied to 3V3 |
| SCK / MOSI / MISO (shared with microSD) | 6 / 10 / 1 |
| Backlight | 0 |
| microSD CS | 3 (held high; the card isn't used) |
| GPS (u-blox NEO-6M, 9600 baud) TX → / ← RX | 13 / 14 |
| Encoder A / B | 2 / 7 |
| Encoder push (SELECT) / BACK / ACTION | 25 / 26 / 15 |

What's different on this build:

- **Controls:** turn the encoder to change page. **SELECT** on Dash/Grid picks a tile (turn to move,
  SELECT again to change its channel, ACTION resets its min/max, BACK steps out). On Graph, SELECT then
  turn changes the channel. On Perf, SELECT re-arms (hold it to clear the best times). On Codes,
  SELECT reads and ACTION twice clears. On Settings, turn moves the highlight and SELECT opens a row.
  **BACK** always closes a dialog or goes to the Dash.
- **GPS speed:** *Settings → Speed source* is **Auto** by default — GPS speed when the receiver has a fix,
  otherwise OBD speed. The Perf timer then times on the GPS's own time-of-fix (exact 200 ms steps) and
  works even with no OBD adapter. **GPS speed** and **GPS satellites** are also available as tile/graph
  channels, and the status bar shows `G<sats>` (green with a fix).
- **GPS 5 Hz mode** (on by default) sets the receiver to 5 Hz, the automotive model and RMC+GGA only.
  This is done in the module's RAM only — nothing is saved, so a power cycle hands it back to the
  wardriving firmware exactly as it was.
- No Bluetooth Classic on the C5 (use a Wi-Fi ELM327); no touch panel.
- Flash and use the serial console over the **UART-bridge USB port** (the GPS uses the native-USB pins).

### 4.0" ESP32-32E display board

The all-in-one 4.0" board (LCDwiki **E32R40T** with touch / E32N40T without; sold by diymore and others) has
a classic ESP32 (ESP32-32E module), an ST7796S 480×320 panel with XPT2046 resistive touch, a speaker
amplifier, an RGB LED and USB-C. Listings sometimes call the panel "ST7789": it's an ST7796S. Get the
**touch** version: without it the only control is the BOOT key.

It runs its own firmware image (web flasher: **Flash the 4.0" ESP32-32E board**; Arduino IDE: uncomment
`#define BOARD_E32R40T` at the top of `Config.h`, board **ESP32 Dev Module**). The screens are the same as on
the 320×240 builds, enlarged 4/3 with smoothing to 427×320 and centred, so round gauges stay round, with a
thin black bar left and right. On first start it asks you to calibrate the touch screen. If red and blue
look swapped, set **Settings → Panel colours → Swap red/blue**.

| What | GPIO | Where |
|---|---|---|
| Alarm beeps | 26 (amp enable 4) | speaker connector: any small 8 Ω / 4 Ω speaker |
| Subaru SSM2 TX / RX | 32 / 25 | **I2C** socket (SDA / SCL pins) → L9637D front-end |
| Subaru SSM1 TX / RX | 21 / 19 | **SPI** socket (CS / MISO pins) → TTL front-end; leave the microSD slot empty |
| On board | 15, 2, 14, 13, 12, 27 / 33, 36 / 22, 16, 17 / 0 | display / touch / RGB LED (kept off) / BOOT |

The serial socket (IO1 / IO3) is the USB port's UART, so it's left alone: flashing and the console need it.
The I2C and SPI sockets' power pins aren't documented: measure them before powering a front-end from them.
Bluetooth Classic ELM327 adapters work, as on any classic ESP32.

### LilyGO T-Display (test build)

The LilyGO TTGO **T-Display** and its clones (TENSTAR and others, with a CH9102F USB chip) have a classic
ESP32, a 1.14" ST7789 240×135 panel, no touch and two buttons. It runs its own firmware image (web flasher:
**Flash a T-Display (1.14")**; Arduino IDE: uncomment `#define BOARD_TDISPLAY` at the top of `Config.h`,
board **ESP32 Dev Module**).

This is a **test build**. The screens are the same as on the 320×240 builds, shrunk 9/16 to 180×135 with area
averaging (so thin lines and small text stay readable) and centred, with a black bar left and right. Big
values are easy to read; labels and the settings list are small, so keep the gauge close or use the web page
for setup.

The two buttons drive everything, as the encoder does on the C5 build:

| Button | Press | Hold |
|---|---|---|
| **NEXT** (GPIO 35) | next page / next item / + | previous page / previous item / − (repeats while held) |
| **SEL** (BOOT, GPIO 0) | select / open / edit | back (closes a dialog, or goes to the Dash) |
| **Both together** | action: clear codes (twice), reset a tile's min/max | |

On the Dash and Grid, SEL picks a tile, NEXT moves between tiles, SEL again edits it (NEXT / hold NEXT
change its channel), hold SEL to leave. The colours default to inverted, as this panel needs; if they look
wrong, change **Settings → Invert colours**, or **Panel colours → Swap red/blue**.

| What | GPIO | Where |
|---|---|---|
| Subaru SSM2 TX / RX | 22 / 21 | header pins → L9637D front-end |
| Subaru SSM1 TX / RX | 17 / 13 | header pins → TTL front-end |
| On board | 18, 19, 5, 16, 23, 4 / 35, 0 | display / buttons |

Bluetooth Classic ELM327 adapters work, as on any classic ESP32. Clearing the Perf page's best times needs
the web page (the C5's "hold SELECT" is "back" here).

### Subaru SSM (1990s Subarus, no ELM327)

Many European pre-2001 Subarus (GC8/GF Impreza, BG/BD Legacy, early Forester) don't speak OBD-II at all, or
only partly. Their stock ECUs speak Subaru's own **Select Monitor** protocol instead, so the ESP32 / ESP32-S3
builds can talk to the ECU directly through a small front-end on UART2. Set **Settings → Adapter link →
Subaru SSM**. (This needs the factory ECU — an aftermarket ECU such as rusEFI won't answer SSM.)

| Protocol | Cars | Line | Front-end |
|---|---|---|---|
| **SSM2** | most 1999+ ECUs (incl. late GC8) | K-line, 16-pin connector pin 7, 4800 baud 8N1 | L9637D (or MC33290 / SN65HVDA195) |
| **SSM1** | older ECUs | separate 5 V TTL RX/TX lines (Select Monitor connector), 1953 baud 8E1 | 74AHCT1G125 + Schottky diode |

**SSM protocol = Auto** tries SSM2 first, then SSM1. Wire both front-ends if you're not sure which yours is —
they share one UART and the pins of the one not in use are left as inputs.

| Signal | ESP32-S3 | ESP32 |
|---|---|---|
| SSM2 TX → L9637D TX (pin 4) | GPIO 16 | GPIO 22 |
| SSM2 RX ← L9637D RX (pin 1) | GPIO 21 | GPIO 21 |

(On the 4.0" ESP32-32E board the pins are on its I2C and SPI sockets: see [its section](#40-esp32-32e-display-board).)
| SSM1 TX → buffer → ECU RX | GPIO 17 | GPIO 17 |
| SSM1 RX ← ECU TX | GPIO 18 | GPIO 16 |

**SSM2 front-end (L9637D):**

- VS (pin 7) ← car +12 V (pin 16) through a 1N4007; 100 nF to ground. VCC (pin 3) ← 5 V; 100 nF. GND (pin 5) ← car ground (pins 4/5).
- K (pin 6) → connector pin 7, with a **510 Ω pull-up to VS** (the ISO 9141 tester pull-up). Leave LI (pin 8) unconnected (LO is then unused).
- TX (pin 4) ← ESP TX directly: it's a TTL input with its own pull-up, so 3.3 V logic drives it fine.
- RX (pin 1) is pulled up to **5 V** inside the chip, so don't wire it straight to the ESP: use a Schottky diode
  (BAT54 / 1N5819, cathode towards the L9637D) with a **10 kΩ pull-up to 3.3 V** on the ESP side. The chip pulls
  low hard through the diode; high is the ESP's 3.3 V pull-up.
- The L9637D echoes everything sent on the K-line; the firmware expects and skips that echo.

**SSM1 front-end:**

- ESP TX → **74AHCT1G125** (or one gate of a 74HCT125) powered from 5 V, output → ECU RX line. Its TTL input
  threshold takes 3.3 V logic and its output swings a full 5 V. Pull the buffer input up to 3.3 V with 10 kΩ so it
  never floats.
- ECU TX line → the same Schottky + 10 kΩ-to-3.3 V arrangement as the L9637D RX.
- On cars with the 16-pin connector, **pin 12 goes to the ECU** (wire the buffer output there) and **pin 13 comes
  from the ECU** (to the ESP RX side). Older cars have a separate Select Monitor connector: check your wiring
  diagram. If the gauge never finds an SSM1 ECU, swapping the two lines is harmless — both are just logic lines.

**SSM2** reads the ECU's capability bits at connect, so only the channels your ECU supports appear: rpm, speed,
coolant, intake air, MAP and boost (straight from the ECU's manifold relative pressure where it has it), throttle,
load, fuel trims (A/F correction/learning #1/#2), ignition timing, MAF (and fuel rate/economy), atmospheric
pressure, battery voltage, plus Subaru-only channels: **knock correction**, **injector pulse width**, **learned
ignition timing**, **wastegate duty**, front/rear **O2 voltage**, air-flow and throttle **sensor voltages**,
**fuel temperature** and **idle valve duty**. They show "n/a" on an ELM327. The status bar shows the ROM ID.

**Trouble codes over SSM2:** the Codes page reads the ECU's **current** and **memorized** codes. Newer ECUs
report P-codes; older ones the Subaru 2-digit codes, shown as e.g. `SU24` (look them up in the service manual for
your model). Which kind, and which code ranges exist, comes from the ECU's capability bytes. **Clear** on that page
does what the dealer tool's "clear memory" does: it erases the codes **and the ECU's learned values** (fuel trims,
idle), like disconnecting the battery. Turn the ignition off for 10 s afterwards.

**Switches:** type `sw` in the raw terminal (web page) or `raw sw` on the console to list the on/off states your
ECU reports (idle switch, neutral, A/C, knock signal, O2 rich, fuel pump relay, fan relays, brake/clutch where
fitted).

**SSM1** has no standard memory map: every ECU family keeps its values at different addresses. The gauge reads
the ECU's **ROM ID** at connect and, if it knows that family, uses a built-in map:

| ROM ID | ECU | Built-in values | Codes |
|---|---|---|---|
| `72 34 xx`, `73 34 xx` | 1992–93 Legacy 2.0 turbo | rpm, speed, coolant, battery, MAF V, TPS V, injector pulse, ISC, O2, knock correction, wastegate duty, O2 correction | yes |
| `74 40 14` | 1995 JDM WRX STi version 2 | rpm, speed, coolant, battery, TPS V, injector pulse | — |
| `A3 01 xx` | 1997–99 2.0 turbo (EDM Impreza/Legacy GT, 1999 EDM Forester) | rpm, speed, coolant, battery, throttle %, wastegate duty | — |

Sources: the 1992–93 map and its code bytes come from the FreeSSM SSM1 definitions; the other two use the addresses
from the community `SelectMonitor.ini` (as published in the [P1kachu/ssm1-gc8](https://github.com/P1kachu/ssm1-gc8)
project), with the scaling that the same addresses use on the 1993 ECU (`74 40 14`) or that P1kachu's logger uses
on a 1997 GC8 (`A3 01 xx`). Treat them as a good start, not dealer-tool gospel. The status bar shows
`SSM1 map: …` when a built-in map is in use.

For any other ROM ID — or to add more values — put your own map in **ssm1_map** (web page → Subaru SSM, or
`set ssm1_map ...` on the console). Your map always replaces the built-in one:

```
label:hexaddress:scale[:offset], ...      value = raw byte × scale + offset
rpm:1338:25, speed:1336:2, coolant:1337:1:-50, batt:1335:0.08
```

Labels are the tile labels (`RPM`, `SPEED`, `COOLANT`, `IAT`, `MAP`, `TPS`, `LOAD`, `TIMING`, `MAF`, `BATT`,
`KNOCK`, `IPW`, `WGDC`, `O2 F`, `MAF V`, `TPS V`, `ISC`, ...). Values are metric (°C, km/h, kPa). To explore an ECU,
use the raw terminal on the web page or `raw <addr> [addr...]` on the console: it reads those addresses and prints
the bytes (e.g. `raw 1338 1336`; on SSM2, `raw 0E 0F` reads rpm's two bytes). Rev the engine and see what follows it.

**SSM1 trouble codes** are read for the ROM IDs marked "yes" above (current + memorized, shown as `SU11` etc.).
Other SSM1 ECUs say "Code bytes unknown". There is no SSM1 clear: use the factory method (disconnect the battery,
or the read-memory / test-mode connectors described in your service manual).

Speed: SSM2 at 4800 baud manages roughly 5–8 requests per second (all on-screen channels in each request);
SSM1 reads one address at a time, a few per second, so keep its map short.

## Flashing

### From the browser (easiest)

Open the [web flasher](https://mhtsosvoodoo.github.io/ESP32-OBD-Gauge/), plug the board in, click **Flash**,
pick the serial port. The right image for ESP32, ESP32-S3 or ESP32-C5 is picked automatically. If no port shows up,
install the USB driver for your board's USB chip (CP210x or CH340/CH343).

### Arduino IDE

1. Boards Manager: install **esp32 by Espressif** 3.x.
2. Library Manager: install **LovyanGFX** (by lovyan03).
3. Open `firmware/OBDGauge/OBDGauge.ino`.
4. Board **ESP32 Dev Module** (or **ESP32S3 Dev Module**), Partition Scheme **Huge APP (3MB No OTA/1MB SPIFFS)**.
5. Upload.

### arduino-cli

```bash
arduino-cli core install esp32:esp32 --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli lib install LovyanGFX
arduino-cli compile --fqbn esp32:esp32:esp32:PartitionScheme=huge_app firmware/OBDGauge
arduino-cli upload  --fqbn esp32:esp32:esp32:PartitionScheme=huge_app -p COM5 firmware/OBDGauge
```

Use `esp32:esp32:esp32s3:PartitionScheme=huge_app` for the S3, or `esp32:esp32:esp32c5:PartitionScheme=huge_app`
for the C5 Wardriver (board "ESP32C5 Dev Module" in the IDE). For the 4.0" ESP32-32E board add
`--build-property "compiler.cpp.extra_flags=-DBOARD_E32R40T" --build-property "compiler.c.extra_flags=-DBOARD_E32R40T"`
to the ESP32 command (or uncomment the define in `Config.h`); for the T-Display use `-DBOARD_TDISPLAY`
the same way.

## First run

1. On first boot, tap the four red corners to calibrate the touch panel (press **BOOT** to skip).
   You can redo it any time from **Settings → Calibrate touch**, or by **holding BOOT on the Settings page**
   (works even when touch is badly off).
2. Plug the adapter in, ignition on. The status dot (top right) goes amber while connecting and green when
   live data is flowing. The text next to it shows the link and the PID rate.
3. If your adapter uses a different network name, choose it in **Settings → Wi-Fi network** (on-screen scan).
   For an IP/port/password, use the web page.

Switching the adapter link **to or from Bluetooth** takes effect after a reboot (Bluetooth memory is only
reserved when it's used). Wi-Fi ↔ Demo switches immediately.

On the ESP32-S3 the serial console is on the **UART** USB port (the one marked COM/UART), not the native USB port.

### The web page

The gauge runs its own hotspot **`OBD-Gauge-xxxx`** (password `obdgauge`, changeable). Join it from a phone and
open **http://192.168.71.1** for every setting, live values, trouble codes and a raw ELM327 terminal.
When it's connected to a Wi-Fi adapter, the page is also reachable on the adapter's network — the address is
shown in **Settings → Info → Web settings**.

## Troubleshooting

| Symptom | Fix |
|---|---|
| White screen | Check CS/DC/RESET wiring, and that LED is on GPIO 32 (ESP32) / 7 (S3) |
| Colours inverted / wrong | **Settings → Invert colours**; ST7789 panels usually need it on |
| Garbled picture | Wrong driver: set **Panel driver** (web page or `set panel ST7789` on the console), reboot |
| Touch is mirrored or off | Hold **BOOT** on the Settings page to recalibrate |
| "No adapter" | Wi-Fi: SSID / IP / port wrong — most clones are `192.168.0.10:35000`, a few use `192.168.0.10:23` or `192.168.4.1:35000` |
| "No ECU" | Ignition off, or force the protocol in **Settings → OBD protocol** |
| SSM: "No SSM2 reply" | Ignition on? Check the L9637D's 12 V / 5 V, the 510 Ω pull-up and the RX diode direction; try **SSM protocol → SSM1** |
| SSM1 connects but tiles stay empty | ROM ID not in the built-in list: set **ssm1_map** for it |
| Slow updates on older cars | Normal on K-line / J1850 (≈ 5–10 PIDs/s); CAN cars reach 30–60 PIDs/s with Fast polling |

## Project layout

```
firmware/OBDGauge/   Arduino sketch
  Obd.*              OBD task: link, ELM327 init, PID scheduler, DTCs
  ElmParse.*         reply parser (multi-frame, multi-ECU, statuses, DTC decode)  [pure C++]
  Pids.*             channel table, PID decoding, unit conversion                 [pure C++]
  ElmSim.*           simulated ELM327 + car for Demo mode and tests              [pure C++]
  Perf.*             acceleration timer                                          [pure C++]
  Nmea.*             NMEA RMC/GGA parser + GPS clock                             [pure C++]
  SsmProto.*         Subaru SSM1/SSM2 packets, capability bits, codes, switches  [pure C++]
  SsmDtcTable.h      SSM2 trouble-code bit table (address/bit -> code, generated)
  Scale43.*          4/3 strip enlarger for the 480x320 board                    [pure C++]
  Shrink916.*        9/16 area-averaging strip shrinker for the T-Display        [pure C++]
  Ssm.*              Subaru SSM link on UART2 (no ELM327)
  Gps.*, Input.*     GPS speed task; rotary encoder + buttons (C5), two buttons (T-Display)
  Transport.*        Wi-Fi TCP / Bluetooth SPP / Demo links
  Ui*, Pages.cpp, PageSettings.cpp   strip renderer, input, pages
  WebUi.*, Console.*, Settings.*, Net.*, LiveData.*
tests/               host unit tests (see below)
docs/                GitHub Pages web flasher (ESP Web Tools)
```

Host tests (any Linux/macOS/WSL box with g++):

```bash
g++ -std=c++17 -Ifirmware/OBDGauge -o test_parse tests/test_parse.cpp \
  firmware/OBDGauge/{ElmParse,Pids,ElmSim,Perf,Nmea,SsmProto,Scale43,Shrink916}.cpp && ./test_parse
sh tests/run_ssm_sim.sh     # SSM1/SSM2 link code against simulated Subaru ECUs
```

GitHub Actions runs the host tests, builds all five firmware images (ESP32, ESP32-S3, ESP32-C5, 4.0" ESP32-32E board, T-Display) and publishes the web flasher on every push
to `main`. Tag `vX.Y.Z` to also attach the binaries to a release.

## Safety

Set it up while parked. Clearing codes erases freeze-frame data and readiness monitors — don't do it right
before an inspection. This project is not affiliated with any vehicle or adapter maker.

## License

MIT — see [LICENSE](LICENSE).
