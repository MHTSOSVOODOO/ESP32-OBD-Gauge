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
 * Two boards are picked by a define instead, because they have the same chip as
 * the ESP32 DevKit (the CI builds them with -DBOARD_E32R40T / -DBOARD_TDISPLAY):
 *   BOARD_E32R40T  4.0" ESP32-32E display board (LCDwiki E32R40T/E32N40T,
 *                  sold by diymore and others): ST7796S 480x320 + XPT2046
 *                  touch, speaker amp, RGB LED. The 320x240 UI is scaled 4/3.
 *   BOARD_TDISPLAY LilyGO TTGO T-Display and its clones (TENSTAR etc.):
 *                  1.14" ST7789 240x135, no touch, two buttons (GPIO35 and
 *                  BOOT/GPIO0) that drive the menus. The UI is shrunk 9/16.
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

// Building the 4.0" ESP32-32E board or the T-Display in the Arduino IDE?
// Uncomment one:
// #define BOARD_E32R40T
// #define BOARD_TDISPLAY

#define FW_NAME     "OBD Gauge"
#define FW_VERSION  "1.0.0"

// ── Board profiles ────────────────────────────────────────────────────────
#if defined(BOARD_E32R40T) && defined(BOARD_TDISPLAY)
  #error "Define only one of BOARD_E32R40T / BOARD_TDISPLAY"
#endif
#if defined(BOARD_E32R40T)
  #if !defined(CONFIG_IDF_TARGET_ESP32)
    #error "BOARD_E32R40T is an ESP32 (ESP32-32E) board: build for ESP32"
  #endif
  // 4.0" ESP32-32E display board. Pins per the LCDwiki E32R40T pin table.
  #define BOARD_NAME      "ESP32 4.0in"
  #define LCD_SPI_HOST    SPI2_HOST  // HSPI: its IOMUX pins are 14/13/12/15
  #define PIN_LCD_SCLK    14
  #define PIN_LCD_MOSI    13
  #define PIN_LCD_MISO    12     // shared with touch
  #define PIN_LCD_CS      15
  #define PIN_LCD_DC       2
  #define PIN_LCD_RST     -1     // tied to EN (resets with the ESP32)
  #define PIN_LCD_BL      27
  #define PIN_TOUCH_CS    33
  #define PIN_TOUCH_IRQ   36
  #define PIN_SD_CS        5     // card slot not used: held deselected
  #define PIN_BUTTON       0     // BOOT key
  #define PIN_BUZZER      26     // speaker amp input (DAC pin), driven with a PWM tone
  #define PIN_SPK_EN       4     // amp enable, LOW = on
  #define PIN_LED_R       22     // RGB LED, common anode (LOW = lit): kept off
  #define PIN_LED_G       16
  #define PIN_LED_B       17
  // Subaru SSM on the board's connectors (UART2 via the GPIO matrix):
  //   I2C socket: IO25 / IO32 -> SSM2 (K-line)
  //   SPI socket: IO21 (CS) / IO19 (MISO, shared with the unused SD slot) -> SSM1
  #define PIN_SSM2_TX     32     // I2C socket "SDA" -> L9637D TX (pin 4)
  #define PIN_SSM2_RX     25     // I2C socket "SCL" <- Schottky + pull-up <- L9637D RX
  #define PIN_SSM1_TX     21     // SPI socket "CS"  -> 74AHCT1G125 -> ECU SSM1 RX
  #define PIN_SSM1_RX     19     // SPI socket "MISO" <- Schottky + pull-up <- ECU SSM1 TX
  #define LCD_PANEL_ST7796 1     // fixed panel; the "panel" setting picks RGB/BGR order
  #define DISP_SCALE43     1     // 320x240 UI drawn at 4/3 into 427x320, centred
  #define PANEL_W        480     // landscape size of the physical panel
  #define PANEL_H        320
#elif defined(BOARD_TDISPLAY)
  #if !defined(CONFIG_IDF_TARGET_ESP32)
    #error "BOARD_TDISPLAY is an ESP32 (ESP32-D0WD) board: build for ESP32"
  #endif
  // LilyGO TTGO T-Display (and clones such as TENSTAR's, CH9102F USB).
  // Pins as in TFT_eSPI's Setup25_TTGO_T_Display.
  #define BOARD_NAME      "T-Display"
  #define LCD_SPI_HOST    SPI3_HOST  // VSPI, routed through the GPIO matrix
  #define PIN_LCD_SCLK    18
  #define PIN_LCD_MOSI    19
  #define PIN_LCD_MISO    -1     // write-only panel
  #define PIN_LCD_CS       5
  #define PIN_LCD_DC      16
  #define PIN_LCD_RST     23
  #define PIN_LCD_BL       4
  #define PIN_TOUCH_CS    -1     // no touch
  #define PIN_TOUCH_IRQ   -1
  #define PIN_SD_CS       -1
  #define PIN_BUTTON      -1     // both buttons go through Input (keys)
  #define PIN_BUZZER      -1
  #define PIN_BTN_NEXT    35     // right-hand button: NEXT (hold = PREVIOUS)
  #define PIN_BTN_SEL      0     // BOOT button: SELECT (hold = BACK)
  // Subaru SSM on header pins (UART2 via the GPIO matrix)
  #define PIN_SSM2_TX     22     // -> L9637D TX (pin 4)
  #define PIN_SSM2_RX     21     // <- Schottky + pull-up <- L9637D RX (pin 1)
  #define PIN_SSM1_TX     17     // -> 74AHCT1G125 -> ECU SSM1 RX (5 V)
  #define PIN_SSM1_RX     13     // <- Schottky + pull-up <- ECU SSM1 TX
  #define LCD_PANEL_ST7789 1     // fixed panel; the "panel" setting picks RGB/BGR order
  #define LCD_OFFSET_X    52     // the 135x240 glass sits in the middle of
  #define LCD_OFFSET_Y    40     // the ST7789's 240x320 memory
  #define LCD_INVERT_DEFAULT 1   // this panel needs colour inversion
  #define DISP_SHRINK916   1     // 320x240 UI shrunk 9/16 into 180x135, centred
  #define PANEL_W        240
  #define PANEL_H        135
#elif defined(CONFIG_IDF_TARGET_ESP32)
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
#ifdef PIN_BTN_NEXT
  #define HAS_BUTTONS2 1          // two-button menu navigation (T-Display)
#else
  #define HAS_BUTTONS2 0
#endif
#define HAS_KEYS (HAS_ENCODER || HAS_BUTTONS2)   // pages are driven by keys, not touch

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

#ifndef DISP_SCALE43
  #define DISP_SCALE43 0
#endif
#ifndef DISP_SHRINK916
  #define DISP_SHRINK916 0
#endif
#define DISP_SCALED (DISP_SCALE43 || DISP_SHRINK916)
#ifndef LCD_PANEL_ST7796
  #define LCD_PANEL_ST7796 0
#endif
#ifndef LCD_PANEL_ST7789
  #define LCD_PANEL_ST7789 0
#endif
#define LCD_PANEL_FIXED (LCD_PANEL_ST7796 || LCD_PANEL_ST7789)
#ifndef LCD_OFFSET_X
  #define LCD_OFFSET_X 0
  #define LCD_OFFSET_Y 0
#endif
#ifndef LCD_INVERT_DEFAULT
  #define LCD_INVERT_DEFAULT 0
#endif
#ifndef PANEL_W
  #define PANEL_W 320
  #define PANEL_H 240
#endif

// ── Display geometry (landscape) ──────────────────────────────────────────
#define SCR_W        320
#define SCR_H        240
#if DISP_SCALE43
  #define STRIP_H     24      // UI rows per strip (multiple of 3; becomes 32 panel rows)
  #define OUT_W      427      // ceil(320 * 4 / 3)
  #define OUT_X       ((PANEL_W - OUT_W) / 2)
  #define OUT_ROWS(n) ((n) * 4 / 3)
#elif DISP_SHRINK916
  #define STRIP_H     48      // UI rows per strip (multiple of 16; becomes 27 panel rows)
  #define OUT_W      180      // 320 * 9 / 16
  #define OUT_X       ((PANEL_W - OUT_W) / 2)
  #define OUT_ROWS(n) ((n) * 9 / 16)
#else
  #define STRIP_H     40      // render strip height (SCR_H must be a multiple)
#endif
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
