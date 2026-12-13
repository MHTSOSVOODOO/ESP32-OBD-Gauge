/*
 * UiCore.h — shared bits of the UI: colours, the strip canvas, page interface
 * ---------------------------------------------------------------------------
 * Frames are rendered in horizontal strips (320 x STRIP_H) into two small
 * DMA buffers and pushed while the next strip renders, so the whole screen is
 * redrawn flicker-free without needing a 150 KB full-frame buffer (which the
 * ESP32 can't spare next to Wi-Fi/Bluetooth). Every page draws the *whole*
 * screen in absolute coordinates; Gc offsets and clips it to the strip.
 * ---------------------------------------------------------------------------
 */
#pragma once
#include "Display.h"
#include "Pids.h"
#include "LiveData.h"
#include "Obd.h"
#include "Input.h"

// ── Colours (RGB565) ──────────────────────────────────────────────────────
constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
namespace col {
    constexpr uint16_t BG      = rgb(0, 0, 0);
    constexpr uint16_t PANEL   = rgb(18, 22, 28);
    constexpr uint16_t PANEL2  = rgb(30, 36, 46);
    constexpr uint16_t LINE    = rgb(52, 60, 72);
    constexpr uint16_t TEXT    = rgb(235, 240, 245);
    constexpr uint16_t DIM     = rgb(130, 140, 152);
    constexpr uint16_t FAINT   = rgb(70, 78, 90);
    constexpr uint16_t ACCENT  = rgb(0, 200, 255);
    constexpr uint16_t ACCENT_D= rgb(0, 50, 70);
    constexpr uint16_t GREEN   = rgb(60, 220, 120);
    constexpr uint16_t GREEN_D = rgb(14, 52, 30);
    constexpr uint16_t AMBER   = rgb(255, 176, 0);
    constexpr uint16_t AMBER_D = rgb(64, 44, 0);
    constexpr uint16_t RED     = rgb(255, 50, 40);
    constexpr uint16_t RED_D   = rgb(70, 12, 10);
    constexpr uint16_t BLUE    = rgb(40, 110, 255);
}

// ── Strip canvas ─────────────────────────────────────────────────────────
struct Gc {
    LGFX_Sprite* s;
    int oy;          // screen y of the strip's first row
    int h;           // strip height

    bool vis(int y, int hh) const { return y + hh > oy && y < oy + h; }

    void fillRect(int x, int y, int w, int hh, uint16_t c)  { if (vis(y, hh)) s->fillRect(x, y - oy, w, hh, c); }
    void drawRect(int x, int y, int w, int hh, uint16_t c)  { if (vis(y, hh)) s->drawRect(x, y - oy, w, hh, c); }
    void fillRound(int x, int y, int w, int hh, int r, uint16_t c) { if (vis(y, hh)) s->fillRoundRect(x, y - oy, w, hh, r, c); }
    void drawRound(int x, int y, int w, int hh, int r, uint16_t c) { if (vis(y, hh)) s->drawRoundRect(x, y - oy, w, hh, r, c); }
    void hline(int x, int y, int w, uint16_t c)             { if (vis(y, 1)) s->drawFastHLine(x, y - oy, w, c); }
    void vline(int x, int y, int hh, uint16_t c)            { if (vis(y, hh)) s->drawFastVLine(x, y - oy, hh, c); }
    void line(int x0, int y0, int x1, int y1, uint16_t c) {
        int top = y0 < y1 ? y0 : y1, bot = y0 < y1 ? y1 : y0;
        if (vis(top, bot - top + 1)) s->drawLine(x0, y0 - oy, x1, y1 - oy, c);
    }
    void wedge(float x0, float y0, float x1, float y1, float r0, float r1, uint16_t c) {
        float top = (y0 < y1 ? y0 : y1) - 8, bot = (y0 < y1 ? y1 : y0) + 8;
        if (vis((int)top, (int)(bot - top))) s->drawWedgeLine(x0, y0 - oy, x1, y1 - oy, r0, r1, c);
    }
    void fillArc(int x, int y, int r0, int r1, float a0, float a1, uint16_t c) {
        if (vis(y - r1, 2 * r1 + 1)) s->fillArc(x, y - oy, r0, r1, a0, a1, c);
    }
    void fillCircle(int x, int y, int r, uint16_t c)  { if (vis(y - r, 2 * r + 1)) s->fillSmoothCircle(x, y - oy, r, c); }
    void drawCircle(int x, int y, int r, uint16_t c)  { if (vis(y - r, 2 * r + 1)) s->drawCircle(x, y - oy, r, c); }
    void fillTriangle(int x0, int y0, int x1, int y1, int x2, int y2, uint16_t c) {
        int top = y0, bot = y0;
        if (y1 < top) top = y1; if (y2 < top) top = y2;
        if (y1 > bot) bot = y1; if (y2 > bot) bot = y2;
        if (vis(top, bot - top + 1)) s->fillTriangle(x0, y0 - oy, x1, y1 - oy, x2, y2 - oy, c);
    }
    // Text: datum is a LovyanGFX textdatum_t (top_left, middle_center ...).
    void text(const char* str, int x, int y, const lgfx::IFont* font, uint16_t color,
              textdatum_t datum = top_left, float size = 1.0f, int bg = -1) {
        s->setFont(font);
        s->setTextSize(size);
        int fh = (int)(s->fontHeight() + 2);
        int top = y - fh, span = fh * 2;          // covers any vertical datum
        if (!vis(top, span)) return;
        s->setTextDatum(datum);
        if (bg >= 0) s->setTextColor(color, (uint16_t)bg); else s->setTextColor(color);
        s->drawString(str, x, y - oy);
    }
    int textWidth(const char* str, const lgfx::IFont* font, float size = 1.0f) {
        s->setFont(font);
        s->setTextSize(size);
        return s->textWidth(str);
    }
};

// ── Fonts used across pages ───────────────────────────────────────────────
#define F_SMALL   (&fonts::Font2)                 // 16 px, labels
#define F_MED     (&fonts::FreeSansBold9pt7b)
#define F_MED2    (&fonts::FreeSansBold12pt7b)
#define F_BIG     (&fonts::FreeSansBold18pt7b)
#define F_SEG     (&fonts::Font7)                 // 7-segment digits, 48 px
#define F_TINY    (&fonts::Font0)                 // 8 px

// ── Touch / page plumbing ─────────────────────────────────────────────────
struct TouchEvt {
    enum Kind : uint8_t { TAP, LONG, SWIPE_L, SWIPE_R, DRAG, RELEASE } kind;
    int x, y;
    int dy;          // DRAG: vertical movement since last event
};

class Page {
public:
    virtual ~Page() {}
    virtual const char* title() = 0;
    virtual ChannelMask wanted() = 0;
    virtual bool  perfMode() { return false; }
    virtual void  enter() {}
    virtual void  update(uint32_t now) {}        // once per frame, before draw
    virtual bool  animating() { return false; }  // keep frame rate up
    virtual void  draw(Gc& g) = 0;               // called once per strip
    virtual bool  onTouch(const TouchEvt& e) { return false; }
    virtual void  onButtonLong() {}
    virtual bool  capturesVerticalDrag() { return false; }
    virtual bool  modal() { return false; }      // a dialog/focus is open: no page switching
    virtual bool  onBack() { return false; }     // BOOT short press; true = handled
    // Encoder / buttons (ESP32-C5 build). Return true if the page used the key;
    // otherwise turning changes page, BACK goes to the Dash, ACTION = page action.
    virtual bool  onKey(Key k) { return false; }
    // "Not connected" box: 0 none, 1 centre, 2 small banner bottom-left.
    virtual uint8_t overlay() { return 1; }
};

// ── Shared helpers (Pages.cpp) ────────────────────────────────────────────
// Format a channel's current value for display. Returns false if no value
// (text is "--", or "n/a" if the car doesn't support it).
bool fmtChannel(Channel ch, char* out, size_t cap, const char** unit, float* dispValue = nullptr);
// Value colour from the alarm thresholds (metric input).
uint16_t valueColor(Channel ch, float metric);
// A value tile (used by the dash column and the grid page).
void drawTile(Gc& g, int x, int y, int w, int h, Channel ch, bool showMinMax);

// Page factory and globals provided by Ui.cpp
extern LGFX_Gauge* gLcd;
// Values and status as of the start of the current frame. Every strip of a
// frame draws from this one snapshot, so nothing tears across strips.
const ChannelValue& uiValue(Channel ch);
const ObdStatus&    uiStatus();
bool     uiFresh(Channel ch, uint32_t maxAgeMs);
// Speed shown on the Dash / used by the Perf timer: GPS or OBD (Settings).
Channel  uiSpeedChannel();
inline bool uiUsingGpsSpeed() { return uiSpeedChannel() == CH_GPS_SPEED; }
uint32_t uiNow();
bool     uiBlink(uint16_t periodMs);       // square wave for flashing things
void     uiRequestRedraw();
void     uiCalibrateTouch();               // blocking, abortable with BOOT
void     uiGotoPage(int idx);
void     uiReboot();

Page* makeDashPage();
Page* makeGridPage();
Page* makeGraphPage();
Page* makePerfPage();
Page* makeDtcPage();
Page* makeSettingsPage();
void  perfUnitsChanged();
