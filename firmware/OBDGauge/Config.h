/*
 * Config.h — firmware version, board pin maps and tunable constants
 * ---------------------------------------------------------------------------
 * Two board profiles are selected automatically from the chip you compile for:
 *
 *   ESP32  (classic, e.g. ESP32-DevKitC / WROOM-32)  -> Wi-Fi + Bluetooth Classic
 *   ESP32-S3 (e.g. ESP32-S3-DevKitC-1)               -> Wi-Fi only (no BT Classic)
 *
 * Display: 2.4" / 2.8" 240x320 SPI TFT (ILI9341 or ST7789, chosen at runtime
 * in Settings) with an XPT2046 resistive touch controller on the same SPI bus.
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
#else
  #error "Unsupported chip: build for ESP32 or ESP32-S3 (see Config.h to add a profile)"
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
#define LCD_FREQ_WRITE  40000000
#define LCD_FREQ_READ   16000000
#define TOUCH_FREQ       1000000

// ── Timing ────────────────────────────────────────────────────────────────
#define UI_MIN_FRAME_MS      40     // cap ~25 fps
#define UI_IDLE_FRAME_MS    250     // redraw at least this often
#define HISTORY_LEN         240     // graph samples per channel
#define HISTORY_PERIOD_MS   250     // 240 x 250 ms = 60 s of history
#define BUTTON_LONG_MS      700

// ── ELM327 / OBD timing ───────────────────────────────────────────────────
#define ELM_RESET_TIMEOUT_MS   4000
#define ELM_CMD_TIMEOUT_MS     1500
#define ELM_SEARCH_TIMEOUT_MS 12000  // first 0100 can sit at "SEARCHING..."
#define ELM_LINK_TIMEOUT_MS   12000  // Wi-Fi join / BT connect
#define ELM_MAX_TIMEOUTS          4  // consecutive timeouts before relinking
#define ELM_RETRY_MS           3000

// ── Web / setup access point ─────────────────────────────────────────────
#define AP_SSID_PREFIX  "OBD-Gauge"
#define WEB_PORT        80
