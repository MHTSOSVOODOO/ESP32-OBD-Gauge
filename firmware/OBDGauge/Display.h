/*
 * Display.h — LovyanGFX device: ILI9341 or ST7789 panel + XPT2046 touch
 * ---------------------------------------------------------------------------
 * Panel type, colour inversion and touch are chosen at runtime (Settings),
 * so one firmware image works on both common versions of the red 2.4"/2.8"
 * SPI modules. The panel and touch share one SPI bus (separate CS lines);
 * pixel data goes out by DMA. Boards with a built-in display (4.0" ESP32-32E,
 * T-Display) have a fixed panel instead; there the "panel" setting swaps
 * red and blue.
 * ---------------------------------------------------------------------------
 */
#pragma once
#define LGFX_USE_V1
#include <LovyanGFX.hpp>
#include "Config.h"

class LGFX_Gauge : public lgfx::LGFX_Device {
#if LCD_PANEL_ST7796
    lgfx::Panel_ST7796  _ili;    // the 4.0" board's fixed panel
#elif LCD_PANEL_ST7789
    lgfx::Panel_ST7789  _ili;    // the T-Display's fixed 135x240 panel
#else
    lgfx::Panel_ILI9341 _ili;
    lgfx::Panel_ST7789  _st;
#endif
    lgfx::Bus_SPI       _bus;
    lgfx::Light_PWM     _light;
    lgfx::Touch_XPT2046 _touch;

public:
    LGFX_Gauge(uint8_t panelType, bool withTouch) {
        {
            auto cfg = _bus.config();
            cfg.spi_host    = LCD_SPI_HOST;
            cfg.spi_mode    = 0;
            cfg.freq_write  = LCD_FREQ_WRITE;
            cfg.freq_read   = LCD_FREQ_READ;
            cfg.spi_3wire   = false;
            cfg.use_lock    = true;
            cfg.dma_channel = SPI_DMA_CH_AUTO;
            cfg.pin_sclk    = PIN_LCD_SCLK;
            cfg.pin_mosi    = PIN_LCD_MOSI;
            cfg.pin_miso    = PIN_LCD_MISO;
            cfg.pin_dc      = PIN_LCD_DC;
            _bus.config(cfg);
        }
#if LCD_PANEL_FIXED
        lgfx::Panel_Device* panel = &_ili;
#else
        lgfx::Panel_Device* panel = (panelType == 1) ? (lgfx::Panel_Device*)&_st : (lgfx::Panel_Device*)&_ili;
#endif
        panel->setBus(&_bus);
        {
            auto cfg = panel->config();
            cfg.pin_cs          = PIN_LCD_CS;
            cfg.pin_rst         = PIN_LCD_RST;
            cfg.pin_busy        = -1;
            cfg.panel_width     = PANEL_H;   // portrait (native) size
            cfg.panel_height    = PANEL_W;
            cfg.offset_x        = LCD_OFFSET_X;
            cfg.offset_y        = LCD_OFFSET_Y;
            cfg.offset_rotation = 0;
            cfg.readable        = PIN_LCD_MISO >= 0;
            cfg.invert          = false;     // inversion is applied at runtime (invertDisplay)
#if LCD_PANEL_FIXED
            cfg.rgb_order       = panelType == 1;   // "panel" setting: R/B swap
#else
            cfg.rgb_order       = false;
#endif
            cfg.dlen_16bit      = false;
            cfg.bus_shared      = PIN_LCD_MISO >= 0;  // touch / SD card on the same bus
            panel->config(cfg);
        }
        {
            auto cfg = _light.config();
            cfg.pin_bl      = PIN_LCD_BL;
            cfg.freq        = LCD_BL_FREQ;
            cfg.pwm_channel = 0;      // the ESP32-C5 has only 6 LEDC channels
            cfg.invert      = false;
            _light.config(cfg);
            panel->setLight(&_light);
        }
#if HAS_TOUCH
        if (withTouch) {
            auto cfg = _touch.config();
            cfg.x_min      = 300;
            cfg.x_max      = 3900;
            cfg.y_min      = 200;
            cfg.y_max      = 3800;
            cfg.pin_int    = PIN_TOUCH_IRQ;
            cfg.bus_shared = true;
            cfg.offset_rotation = 0;
            cfg.spi_host   = LCD_SPI_HOST;
            cfg.freq       = TOUCH_FREQ;
            cfg.pin_sclk   = PIN_LCD_SCLK;
            cfg.pin_mosi   = PIN_LCD_MOSI;
            cfg.pin_miso   = PIN_LCD_MISO;
            cfg.pin_cs     = PIN_TOUCH_CS;
            _touch.config(cfg);
            panel->setTouch(&_touch);
        }
#else
        (void)withTouch;
#endif
        setPanel(panel);
    }
};
