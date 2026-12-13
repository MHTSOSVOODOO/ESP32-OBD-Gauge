# OBD Gauge

An open-source OBD-II gauge for the **ESP32** and **ESP32-S3** on a cheap **2.4"/2.8" 240×320 SPI TFT**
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
- **Demo mode:** a simulated ELM327 + car runs through the same parser and polling code — good for bench testing.
- Flicker-free drawing: the screen is rendered in 40-pixel strips into two small DMA buffers (no 150 KB frame
  buffer needed next to Wi-Fi/Bluetooth).

## Hardware

- ESP32 DevKit (WROOM-32) **or** ESP32-S3-DevKitC-1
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

## Flashing

### From the browser (easiest)

Open the [web flasher](https://mhtsosvoodoo.github.io/ESP32-OBD-Gauge/), plug the board in, click **Flash**,
pick the serial port. The right image for ESP32 or ESP32-S3 is picked automatically. If no port shows up,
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

Use `esp32:esp32:esp32s3:PartitionScheme=huge_app` for the S3.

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
| Slow updates on older cars | Normal on K-line / J1850 (≈ 5–10 PIDs/s); CAN cars reach 30–60 PIDs/s with Fast polling |

## Project layout

```
firmware/OBDGauge/   Arduino sketch
  Obd.*              OBD task: link, ELM327 init, PID scheduler, DTCs
  ElmParse.*         reply parser (multi-frame, multi-ECU, statuses, DTC decode)  [pure C++]
  Pids.*             channel table, PID decoding, unit conversion                 [pure C++]
  ElmSim.*           simulated ELM327 + car for Demo mode and tests              [pure C++]
  Perf.*             acceleration timer                                          [pure C++]
  Transport.*        Wi-Fi TCP / Bluetooth SPP / Demo links
  Ui*, Pages.cpp, PageSettings.cpp   strip renderer, input, pages
  WebUi.*, Console.*, Settings.*, Net.*, LiveData.*
tests/               host unit tests (see below)
docs/                GitHub Pages web flasher (ESP Web Tools)
```

Host tests (any Linux/macOS/WSL box with g++):

```bash
g++ -std=c++17 -Ifirmware/OBDGauge -o test_parse tests/test_parse.cpp \
  firmware/OBDGauge/{ElmParse,Pids,ElmSim,Perf}.cpp && ./test_parse
```

GitHub Actions runs the host tests, builds both firmware images and publishes the web flasher on every push
to `main`. Tag `vX.Y.Z` to also attach the binaries to a release.

## Safety

Set it up while parked. Clearing codes erases freeze-frame data and readiness monitors — don't do it right
before an inspection. This project is not affiliated with any vehicle or adapter maker.

## License

MIT — see [LICENSE](LICENSE).
