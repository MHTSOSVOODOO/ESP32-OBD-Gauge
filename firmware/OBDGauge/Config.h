/*
 * Config.h — firmware version, board pin maps and tunable constants
 * ---------------------------------------------------------------------------
 * The board profile is selected automatically from the chip you compile for:
 *
 *   ESP32  (classic, e.g. ESP32-DevKitC / WROOM-32)  -> Wi-Fi + Bluetooth Classic, touch
 *   ESP32-S3 (e.g. ESP32-S3-DevKitC-1)               -> Wi-Fi, touch
 *   (ESP32 and ESP32-S3 can also talk Subaru SSM1/SSM2 directly: HAS_SSM)
 *   ESP32-C5 (the ESP32-C5 Wardriver prototype)      -> Wi-Fi, rotary encoder + 3 buttons,
 *                                                       u-blox GPS for speed
 *
 * Display: 2.4" / 2.8" 240x320 SPI TFT (ILI9341 or ST7789, chosen at runtime
 * in Settings). ESP32/S3 use the XPT2046 touch controller on the same SPI bus.
 * Edit the pin numbers below if your wiring differs.
 * ---------------------------------------------------------------------------
 */
#pragma once
#include <stdint.h>
#include "sdkconfig.h"
#include "soc/soc_caps.h"

#define FW_NAME     "OBD Gauge"
#define FW_VERSION  "1.0.0"

// ── Board profiles ────────────────────────────────────────────────────────
#if defined(CONFIG_IDF_TARGET_ESP32)
  // ESP32-DevKitC (WROOM-32). Display on VSPI's IOMUX pins (fastest path).
  #define BOARD_NAME      "ESP32"
  #define LCD_SPI_HOST    SPI3_HOST
  #define PIN_LCD_SCLK    18
  #define PIN_LCD_MOSI    23
  #define PIN_LCD_MISO    19     // TFT SDO + T_DO (touch reads need it)
  #define PIN_LCD_CS       5
  #define PIN_LCD_DC      27
  #define PIN_LCD_RST     33
  #define PIN_LCD_BL      32     // backlight (LED pin), PWM dimmed
  #define PIN_TOUCH_CS    26
  #define PIN_TOUCH_IRQ   35     // optional (input-only pin is fine); -1 if unwired
  #define PIN_SD_CS        4     // reserved for future logging
  #define PIN_BUTTON       0     // on-board BOOT button (active low)
  #define PIN_BUZZER      25     // optional active buzzer (HIGH = on); -1 to disable
  // Subaru SSM on UART2 (optional, see README "Subaru SSM"). GPIO16/17 are
  // free on WROOM modules (WROVER uses them for PSRAM).
  #define PIN_SSM1_TX     17     // -> 74AHCT1G125 -> ECU SSM1 RX (5 V)
  #define PIN_SSM1_RX     16     // <- Schottky + pull-up <- ECU SSM1 TX
  #define PIN_SSM2_TX     22     // -> L9637D TX (pin 4)
  #define PIN_SSM2_RX     21     // <- Schottky + pull-up <- L9637D RX (pin 1)
#elif defined(CONFIG_IDF_TARGET_ESP32S3)
  // ESP32-S3-DevKitC-1. Display on FSPI's IOMUX pins. Avoids the USB pins
  // (19/20), octal-PSRAM pins (35-37), strapping pins (3/45/46) and the RGB LED (48).
  #define BOARD_NAME      "ESP32-S3"
  #define LCD_SPI_HOST    SPI2_HOST
  #define PIN_LCD_SCLK    12
  #define PIN_LCD_MOSI    11
  #define PIN_LCD_MISO    13
  #define PIN_LCD_CS      10
  #define PIN_LCD_DC       9
  #define PIN_LCD_RST      8
  #define PIN_LCD_BL       7
  #define PIN_TOUCH_CS     6
  #define PIN_TOUCH_IRQ    5
  #define PIN_SD_CS        4
  #define PIN_BUTTON       0
  #define PIN_BUZZER      15
  // Subaru SSM on UART2 (optional, see README "Subaru SSM")
  #define PIN_SSM1_TX     17     // -> 74AHCT1G125 -> ECU SSM1 RX (5 V)
  #define PIN_SSM1_RX     18     // <- Schottky + pull-up <- ECU SSM1 TX
  #define PIN_SSM2_TX     16     // -> L9637D TX (pin 4)
  #define PIN_SSM2_RX     21     // <- Schottky + pull-up <- L9637D RX (pin 1)
#elif defined(CONFIG_IDF_TARGET_ESP32C5)
  // ESP32-C5 Wardriver prototype (ESP32-C5-DevKitC-1 V2.0), wired exactly as
  // in the ESP32-Wardriving project (its Config.h / LGFX_Config.h):
  //  - ILI9341 + microSD on one SPI bus (SPI2), RST tied high (software reset)
  //  - u-blox NEO-6M on UART1 via GPIO13/14, i.e. the native-USB pins:
  //    flash and monitor over the UART-bridge USB port
  //  - rotary encoder on GPIO2/7 (strapping pins, fine at a detent) + 3 buttons
  //  - left alone: UART0 console 11/12, RGB LED 27, BOOT 28
  #define BOARD_NAME      "ESP32-C5"
  #define LCD_SPI_HOST    SPI2_HOST
  #define PIN_LCD_SCLK     6
  #define PIN_LCD_MOSI    10
  #define PIN_LCD_MISO     1     // shared with the SD card
  #define PIN_LCD_CS       8
  #define PIN_LCD_DC       9
  #define PIN_LCD_RST     -1     // tied to 3V3; software reset
  #define PIN_LCD_BL       0     // backlight, PWM dimmed
  #define PIN_TOUCH_CS    -1     // touch not wired on this build
  #define PIN_TOUCH_IRQ   -1
  #define PIN_SD_CS        3     // held high (deselected) so the card stays off the bus
  #define PIN_BUTTON      -1     // BOOT (GPIO28) is a strapping pin: not used
  #define PIN_BUZZER      -1
  #define PIN_GPS_RX      13     // ESP32 RX <- GPS TX
  #define PIN_GPS_TX      14     // ESP32 TX -> GPS RX (5 Hz / message setup)
  #define GPS_BAUD      9600
  #define PIN_ENC_A        2
  #define PIN_ENC_B        7
  #define PIN_ENC_SW      25     // encoder push = SELECT
  #define PIN_BTN_BACK    26     // BACK
  #define PIN_BTN_ACT     15     // ACTION
  #define LCD_FREQ_WRITE  27000000   // the wardriver's proven bus clock
  #define LCD_BL_FREQ         5000
#else
  #error "Unsupported chip: build for ESP32, ESP32-S3 or ESP32-C5 (see Config.h to add a profile)"
#endif

// ── Features of the selected board ────────────────────────────────────────
#define HAS_TOUCH    (PIN_TOUCH_CS >= 0)
#ifdef PIN_GPS_RX
  #define HAS_GPS 1
#else
  #define HAS_GPS 0
#endif
#ifdef PIN_ENC_A
  #define HAS_ENCODER 1
#else
  #define HAS_ENCODER 0
#endif

#ifdef PIN_SSM2_TX
  #define HAS_SSM 1               // Subaru Select Monitor (SSM1 + SSM2) link
#else
  #define HAS_SSM 0
#endif

// Bluetooth Classic SPP only exists on the original ESP32.
#if defined(CONFIG_IDF_TARGET_ESP32) && defined(CONFIG_BT_ENABLED) && defined(CONFIG_BLUEDROID_ENABLED)
  #define HAS_BT_CLASSIC 1
#else
  #define HAS_BT_CLASSIC 0
#endif

// ── Display geometry (landscape) ──────────────────────────────────────────
#define SCR_W        320
#define SCR_H        240
#define STRIP_H       40      // render strip height (SCR_H must be a multiple)
#define STATUS_H      18      // top status bar

// ── SPI clocks ────────────────────────────────────────────────────────────
#ifndef LCD_FREQ_WRITE
  #define LCD_FREQ_WRITE  40000000
#endif
#ifndef LCD_BL_FREQ
  #define LCD_BL_FREQ     12000
#endif
#define LCD_FREQ_READ   16000000
#define TOUCH_FREQ       1000000

// ── Timing ────────────────────────────────────────────────────────────────
#define UI_MIN_FRAME_MS      40     // cap ~25 fps
#define UI_IDLE_FRAME_MS    250     // redraw at least this often
#define HISTORY_LEN         240     // graph samples per channel
#define HISTORY_PERIOD_MS   250     // 240 x 250 ms = 60 s of history
#define BUTTON_LONG_MS      700
#define GPS_STALE_MS       2500     // GPS speed older than this is ignored

// ── ELM327 / OBD timing ───────────────────────────────────────────────────
#define ELM_RESET_TIMEOUT_MS   4000
#define ELM_CMD_TIMEOUT_MS     1500
#define ELM_SEARCH_TIMEOUT_MS 12000  // first 0100 can sit at "SEARCHING..."
#define ELM_LINK_TIMEOUT_MS   12000  // Wi-Fi join / BT connect
#define ELM_MAX_TIMEOUTS          4  // consecutive timeouts before relinking
#define ELM_RETRY_MS           3000

// ── Subaru SSM timing ─────────────────────────────────────────────────────
#define SSM2_REPLY_TIMEOUT_MS  600   // whole request: echo + ECU reply at 4800 baud
#define SSM1_FRAME_TIMEOUT_MS  400   // wait for two frames of a new address
#define SSM_MAX_FAILS            6   // unanswered requests before searching again

// ── Web / setup access point ─────────────────────────────────────────────
#define AP_SSID_PREFIX  "OBD-Gauge"
#define WEB_PORT        80
