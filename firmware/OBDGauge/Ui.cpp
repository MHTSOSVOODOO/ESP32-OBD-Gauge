#include "Ui.h"
#include "Scale43.h"
#include "Shrink916.h"
#include "UiCore.h"
#include "Config.h"
#include "Settings.h"
#include "Obd.h"
#include "Net.h"
#include "Gps.h"
#include "Input.h"
#include <initializer_list>

LGFX_Gauge* gLcd = nullptr;

namespace {

LGFX_Sprite s_strip[2];
#if DISP_SCALED
uint16_t* s_out[2] = {nullptr, nullptr};   // scaled strips going out by DMA
bool      s_barsDirty = true;              // repaint the side bars next frame
#endif
#if DISP_SCALE43
uint16_t* s_line = nullptr;                // scaler scratch
#endif
int      s_nbuf = 0;               // strip buffers we got (2 normally, 1 if RAM is short)
int      s_stripH = STRIP_H;
Page*    s_pages[6];
const int PAGE_COUNT = 6;
int      s_page = 0;
bool     s_started = false;
uint32_t s_now = 0;
uint32_t s_lastFrame = 0;
uint32_t s_lastSig = 0;
bool     s_redraw = true;
bool     s_touchOn = false;        // decided at boot (the setting needs a reboot)

// per-frame snapshot
ChannelValue s_snap[CH_COUNT];
ObdStatus    s_snapStatus;
GpsStatus    s_gps;

// touch tracking
bool     s_touchDown = false;
int      s_tx0, s_ty0, s_tx, s_ty;
uint32_t s_tDown = 0, s_tLastSeen = 0;
bool     s_longFired = false, s_dragging = false;

// button
bool     s_btnDown = false;
#if PIN_BUTTON >= 0
uint32_t s_btnSince = 0;
#endif
bool     s_btnLong = false;

// buzzer / alarms
#if PIN_BUZZER >= 0
uint32_t s_buzzUntil = 0;
#endif
bool     s_shift = false;
uint32_t s_shiftOffSince = 0;
uint32_t s_alarmMask = 0;
uint32_t s_alarmClearSince[3] = {0, 0, 0};
char     s_alarmText[40] = "";

#ifdef PIN_SPK_EN
// Speaker amp (4.0" board): a square-wave tone on the DAC pin, amp enabled
// only while beeping. LEDC channel 2 runs on its own timer (the backlight
// uses channel 0).
const uint32_t BEEP_HZ = 2700;
void buzzOn()  { digitalWrite(PIN_SPK_EN, LOW); ledcWrite(PIN_BUZZER, 128); }
void buzzOff() { ledcWrite(PIN_BUZZER, 0); digitalWrite(PIN_SPK_EN, HIGH); }
#elif PIN_BUZZER >= 0
void buzzOn()  { digitalWrite(PIN_BUZZER, HIGH); }
void buzzOff() { digitalWrite(PIN_BUZZER, LOW); }
#endif

void beep(uint16_t ms) {
#if PIN_BUZZER >= 0
    if (!gSettings.buzzer) return;
    buzzOn();
    s_buzzUntil = millis() + ms;
    if (!s_buzzUntil) s_buzzUntil = 1;
#else
    (void)ms;
#endif
}

void buzzerTick() {
#if PIN_BUZZER >= 0
    if (s_buzzUntil && (int32_t)(millis() - s_buzzUntil) >= 0) {
        buzzOff();
        s_buzzUntil = 0;
    }
#endif
}

void takeSnapshot() {
    for (int i = 0; i < CH_COUNT; ++i) s_snap[i] = gLive.get((Channel)i);
    s_snapStatus = obdStatus();
    s_gps = gpsStatus();
    s_now = millis();              // after the copy: no stamp is newer than s_now
}

// ── Alarms (with hysteresis, and a beep only after being clear for a while) ─
void checkAlarms() {
    uint32_t mask = 0;
    char text[40] = "";
    const DisplayUnits u = settingsUnits();
    const bool was[3] = {(s_alarmMask & 1) != 0, (s_alarmMask & 2) != 0, (s_alarmMask & 4) != 0};

    const ChannelValue& cool = s_snap[CH_COOLANT];
    if (liveFresh(cool, s_now, 5000) &&
        cool.value >= gSettings.coolantWarn - (was[0] ? 2 : 0)) {
        mask |= 1;
        snprintf(text, sizeof text, "COOLANT %.0f", rangeToDisplay(CH_COOLANT, cool.value, u));
    }
    const ChannelValue& oil = s_snap[CH_OIL_TEMP];
    if (gSettings.oilWarn > 0 && liveFresh(oil, s_now, 5000) &&
        oil.value >= gSettings.oilWarn - (was[1] ? 2 : 0)) {
        mask |= 2;
        if (!text[0]) snprintf(text, sizeof text, "OIL %.0f", rangeToDisplay(CH_OIL_TEMP, oil.value, u));
    }
    // The battery is read less often when the car isn't answering: allow 20 s.
    const ChannelValue& bat = s_snap[CH_BATTERY];
    if (liveFresh(bat, s_now, 20000)) {
        float lo = gSettings.voltLow / 10.0f + (was[2] ? 0.2f : 0);
        float hi = gSettings.voltHigh / 10.0f - (was[2] ? 0.2f : 0);
        if (bat.value < lo || bat.value > hi) {
            mask |= 4;
            if (!text[0]) snprintf(text, sizeof text, "BATTERY %.1fV", bat.value);
        }
    }
    bool newAlarm = false;
    for (int i = 0; i < 3; ++i) {
        bool on = mask & (1u << i);
        if (on && !was[i] && (s_alarmClearSince[i] == 0 || s_now - s_alarmClearSince[i] > 10000)) newAlarm = true;
        if (!on && was[i]) s_alarmClearSince[i] = s_now;
    }
    if (newAlarm) beep(400);
    s_alarmMask = mask;
    strlcpy(s_alarmText, text, sizeof s_alarmText);

    const ChannelValue& rpm = s_snap[CH_RPM];
    bool fresh = liveFresh(rpm, s_now, 1000);
    bool shift = fresh && rpm.value >= (s_shift ? gSettings.shiftRpm - 150 : gSettings.shiftRpm);
    if (shift && !s_shift && s_now - s_shiftOffSince > 1000) beep(80);
    if (!shift && s_shift) s_shiftOffSince = s_now;
    s_shift = shift;
}

// ── Status bar ───────────────────────────────────────────────────────────
void drawStatus(Gc& g) {
    if (!g.vis(0, STATUS_H)) return;
    const ObdStatus& st = s_snapStatus;
    bool alarm = s_alarmMask != 0;
    uint16_t bg = col::PANEL;
    if (alarm && uiBlink(500)) bg = col::RED;
    if (s_shift && uiBlink(160)) bg = col::BLUE;
    g.fillRect(0, 0, SCR_W, STATUS_H, bg);
    g.hline(0, STATUS_H - 1, SCR_W, col::LINE);

    g.text(s_pages[s_page]->title(), 4, 2, F_SMALL, col::TEXT);

    for (int i = 0; i < PAGE_COUNT; ++i)
        g.fillRect(96 + i * 8, 7, 5, 4, i == s_page ? col::ACCENT : col::FAINT);

    uint16_t dot = col::RED;
    if (st.state == OBD_RUNNING) dot = col::GREEN;
    else if (st.state == OBD_NO_ECU || st.state == OBD_SEARCHING || st.state == OBD_INIT) dot = col::AMBER;
    g.fillCircle(SCR_W - 8, 9, 4, (st.state == OBD_RUNNING || uiBlink(600)) ? dot : col::PANEL2);

    if (alarm) {                                   // alarm text gets the space; link text hides
        g.text(s_alarmText, 152, 2, F_SMALL, col::TEXT);
        return;
    }
    if (st.milKnown && st.milOn) {
        char n[12]; snprintf(n, sizeof n, "MIL %u", st.dtcCount);
        g.text(n, 152, 2, F_SMALL, col::AMBER);
    }
    char right[40];
    if (st.state == OBD_RUNNING) snprintf(right, sizeof right, "%s %.0f/s", st.link, st.rate);
    else snprintf(right, sizeof right, "%s", obdStateName(st.state));
#if HAS_GPS
    {
        // GPS indicator left of the link text: "G8" green with a fix, grey without
        const GpsStatus& gs = s_gps;
        char gtxt[8];
        snprintf(gtxt, sizeof gtxt, gs.data ? "G%u" : "G-", gs.sats);
        int rw = g.textWidth(right, F_SMALL);
        g.text(gtxt, SCR_W - 22 - rw, 2, F_SMALL, gs.fix ? col::GREEN : col::FAINT, top_right);
    }
#endif
    g.text(right, SCR_W - 16, 2, F_SMALL, col::DIM, top_right);
}

// Connection overlay when there's no data yet (shown on data pages).
void drawConnOverlay(Gc& g, uint8_t style) {
    const ObdStatus& st = s_snapStatus;
    if (st.state == OBD_RUNNING || style == 0) return;
    if (style == 2) {                                   // compact banner, bottom-left
        const int x = 4, y = 200, w = 204, h = 36;
        if (!g.vis(y, h)) return;
        g.fillRound(x, y, w, h, 6, col::PANEL2);
        g.drawRound(x, y, w, h, 6, st.state == OBD_LINK_FAIL ? col::RED : col::AMBER);
        char l1[48];
        snprintf(l1, sizeof l1, "OBD %s: %s", st.link, obdStateName(st.state));
        g.text(l1, x + 8, y + 3, F_SMALL, col::TEXT);
        g.text(st.error[0] ? st.error : st.detail, x + 8, y + 18, F_SMALL, col::DIM);
        return;
    }
    const int x = 30, y = 92, w = 260, h = 64;
    if (!g.vis(y, h)) return;
    g.fillRound(x, y, w, h, 8, col::PANEL2);
    g.drawRound(x, y, w, h, 8, st.state == OBD_LINK_FAIL ? col::RED : col::AMBER);
    char l1[48];
    snprintf(l1, sizeof l1, "%s: %s", st.link, obdStateName(st.state));
    g.text(l1, x + w / 2, y + 10, F_MED, col::TEXT, top_center);
    const char* l2 = st.error[0] ? st.error : st.detail;
    g.text(l2, x + w / 2, y + 36, F_SMALL, col::DIM, top_center);
}

#if DISP_SCALED
// Boards whose panel isn't 320x240: draw each UI strip, scale it, send it.
//  4.0" board: 320x24 strips (plus one row of the next strip, so the
//              smoothing joins up), enlarged 4/3 to 427x32.
//  T-Display:  320x48 strips, shrunk 9/16 to 180x27.
void renderFrame() {
    Page* p = s_pages[s_page];
    p->update(s_now);
    if (s_nbuf == 0) return;
    LGFX_Sprite& sp = s_strip[0];
    const int outRows = OUT_ROWS(s_stripH);
    gLcd->startWrite();
    if (s_barsDirty) {
        gLcd->fillRect(0, 0, OUT_X, PANEL_H, col::BG);
        gLcd->fillRect(OUT_X + OUT_W, 0, PANEL_W - OUT_X - OUT_W, PANEL_H, col::BG);
        s_barsDirty = false;
    }
    int i = 0;
    for (int y0 = 0; y0 < SCR_H; y0 += s_stripH, ++i) {
#if DISP_SCALE43
        Gc g{&sp, y0, s_stripH + 1};
#else
        Gc g{&sp, y0, s_stripH};
#endif
        sp.fillScreen(col::BG);
        p->draw(g);
        drawStatus(g);
        drawConnOverlay(g, p->overlay());
        uint16_t* px = (uint16_t*)sp.getBuffer();
        uint16_t* out = s_out[i % s_nbuf];
        if (i >= s_nbuf) gLcd->waitDMA();              // buffer may still be going out
#if DISP_SCALE43
        if (y0 + s_stripH >= SCR_H)                    // bottom strip: no next row
            memcpy(px + s_stripH * SCR_W, px + (s_stripH - 1) * SCR_W, SCR_W * 2);
        scale43::strip(px, SCR_W, s_stripH, out, s_line);
#else
        shrink916::strip(px, SCR_W, s_stripH, out);
#endif
        gLcd->pushImageDMA(OUT_X, OUT_ROWS(y0), OUT_W, outRows, (const lgfx::swap565_t*)out);
    }
    gLcd->endWrite();
    gLcd->waitDMA();
}
#else
void renderFrame() {
    Page* p = s_pages[s_page];
    p->update(s_now);
    if (s_nbuf == 0) return;
    gLcd->startWrite();
    int i = 0;
    for (int y0 = 0; y0 < SCR_H; y0 += s_stripH, ++i) {
        LGFX_Sprite& sp = s_strip[i % s_nbuf];
        // The buffer may still be going out by DMA from an earlier strip.
        if (i >= s_nbuf) gLcd->waitDMA();
        Gc g{&sp, y0, s_stripH};
        sp.fillScreen(col::BG);
        p->draw(g);
        drawStatus(g);
        drawConnOverlay(g, p->overlay());
        gLcd->pushImageDMA(0, y0, SCR_W, s_stripH, (const lgfx::swap565_t*)sp.getBuffer());
    }
    gLcd->endWrite();
    gLcd->waitDMA();
}
#endif

// ── Input ────────────────────────────────────────────────────────────────
bool dispatch(const TouchEvt& e) {
    Page* p = s_pages[s_page];
    if (p->modal()) return p->onTouch(e);          // dialogs get everything
    if (e.kind == TouchEvt::SWIPE_L) { uiGotoPage((s_page + 1) % PAGE_COUNT); return true; }
    if (e.kind == TouchEvt::SWIPE_R) { uiGotoPage((s_page + PAGE_COUNT - 1) % PAGE_COUNT); return true; }
    if (e.kind == TouchEvt::TAP && e.y < STATUS_H) {              // tap the status bar = next page
        uiGotoPage((s_page + 1) % PAGE_COUNT);
        return true;
    }
    return p->onTouch(e);
}

void pollTouch() {
    if (!s_touchOn) return;
    int32_t x, y;
    bool down = gLcd->getTouch(&x, &y) > 0;
#if DISP_SCALE43
    if (down) { x = scale43::toUi(x, OUT_X, SCR_W); y = scale43::toUi(y, 0, SCR_H); }
#endif
    uint32_t now = millis();
    if (down) {
        s_tLastSeen = now;
        if (!s_touchDown) {
            s_touchDown = true; s_longFired = false; s_dragging = false;
            s_tx0 = s_tx = x; s_ty0 = s_ty = y; s_tDown = now;
            return;
        }
        int dyStep = y - s_ty;
        s_tx = x; s_ty = y;
        int dx = s_tx - s_tx0, dy = s_ty - s_ty0;
        if (!s_longFired && !s_dragging && abs(dx) < 12 && abs(dy) < 12 && now - s_tDown > 650) {
            s_longFired = true;
            if (dispatch({TouchEvt::LONG, s_tx0, s_ty0, 0})) s_redraw = true;
        }
        if (s_pages[s_page]->capturesVerticalDrag() && !s_longFired &&
            (s_dragging || (abs(dy) > 10 && abs(dy) > abs(dx)))) {
            if (!s_dragging) dyStep = dy;                  // include the movement before the drag started
            s_dragging = true;
            if (dyStep && dispatch({TouchEvt::DRAG, s_tx, s_ty, dyStep})) s_redraw = true;
        }
    } else if (s_touchDown) {
        // A resistive panel drops single samples mid-press: only treat it as a
        // release once nothing has been seen for a short while.
        if (now - s_tLastSeen < 40) return;
        s_touchDown = false;
        int dx = s_tx - s_tx0, dy = s_ty - s_ty0;
        TouchEvt e{TouchEvt::RELEASE, s_tx, s_ty, 0};
        if (s_dragging) { dispatch(e); s_redraw = true; return; }
        if (s_longFired) return;
        if (abs(dx) > 60 && abs(dx) > 2 * abs(dy)) e.kind = dx < 0 ? TouchEvt::SWIPE_L : TouchEvt::SWIPE_R;
        else if (abs(dx) < 20 && abs(dy) < 20) { e.kind = TouchEvt::TAP; e.x = s_tx0; e.y = s_ty0; }
        else return;
        if (dispatch(e)) s_redraw = true;
    }
}

void pollButton() {
#if PIN_BUTTON >= 0
    bool down = digitalRead(PIN_BUTTON) == LOW;
    uint32_t now = millis();
    if (down && !s_btnDown) { s_btnDown = true; s_btnSince = now; s_btnLong = false; }
    else if (down && s_btnDown && !s_btnLong && now - s_btnSince >= BUTTON_LONG_MS) {
        s_btnLong = true;
        s_pages[s_page]->onButtonLong();
        s_redraw = true;
    } else if (!down && s_btnDown) {
        s_btnDown = false;
        if (!s_btnLong && now - s_btnSince > 30) {
            if (!s_pages[s_page]->onBack()) uiGotoPage((s_page + 1) % PAGE_COUNT);
            s_redraw = true;
        }
    }
#endif
}

void handleKey(Key k) {
    Page* p = s_pages[s_page];
    s_redraw = true;
    const bool repeat = k == KEY_CCW_REPEAT;
    if (repeat) k = KEY_CCW;
    if (p->onKey(k)) return;
    switch (k) {
        case KEY_CW:     if (!p->modal()) uiGotoPage((s_page + 1) % PAGE_COUNT); break;
        case KEY_CCW:    if (!p->modal() && !repeat) uiGotoPage((s_page + PAGE_COUNT - 1) % PAGE_COUNT); break;
        case KEY_BACK:   if (!p->onBack()) uiGotoPage(0); break;
        case KEY_ACTION: p->onButtonLong(); break;
        default: break;
    }
}

bool buttonDown() {
#if PIN_BUTTON >= 0
    return digitalRead(PIN_BUTTON) == LOW;
#else
    return false;
#endif
}

void splash() {
    gLcd->fillScreen(col::BG);
    gLcd->setTextDatum(middle_center);
    gLcd->setFont(F_BIG);
    gLcd->setTextColor(col::ACCENT);
    gLcd->drawString(FW_NAME, PANEL_W / 2, PANEL_H / 2 - 16);
    gLcd->setFont(F_SMALL);
    gLcd->setTextColor(col::DIM);
    gLcd->drawString("v" FW_VERSION "  -  " BOARD_NAME, PANEL_W / 2, PANEL_H / 2 + 20);
}

// Something (redraw request, data the page shows, alarms) changed?
uint32_t frameSignature(ChannelMask wanted) {
    uint32_t sig = 0;
    for (int i = 0; i < CH_COUNT; ++i)
        if (wanted & chBit((Channel)i)) sig = sig * 31 + gLive.get((Channel)i).stamp;
    return sig;
}

} // namespace

// ── Public helpers ───────────────────────────────────────────────────────
const ChannelValue& uiValue(Channel ch) { return s_snap[ch < CH_COUNT ? ch : 0]; }
const ObdStatus&    uiStatus() { return s_snapStatus; }

Channel uiSpeedChannel() {
#if HAS_GPS
    if (gSettings.speedSrc == SPEED_GPS) return CH_GPS_SPEED;
    if (gSettings.speedSrc == SPEED_AUTO && s_gps.fix) return CH_GPS_SPEED;
#endif
    return CH_SPEED;
}
bool uiFresh(Channel ch, uint32_t maxAgeMs) { return liveFresh(uiValue(ch), s_now, maxAgeMs); }
uint32_t uiNow() { return s_now; }
bool uiBlink(uint16_t period) { return (s_now / (period / 2)) & 1; }
void uiRequestRedraw() { s_redraw = true; }

void uiGotoPage(int idx) {
    if (idx < 0 || idx >= PAGE_COUNT || !s_pages[idx]) return;
    s_page = idx;
    s_pages[s_page]->enter();
    s_redraw = true;
}

void uiReboot() {
    settingsSave();
    gLcd->fillScreen(col::BG);
    delay(100);
    ESP.restart();
}

void uiApplyDisplaySettings() {
    if (!gLcd) return;
    gLcd->setRotation(gSettings.flip ? 3 : 1);
    gLcd->invertDisplay(gSettings.invert);
    gLcd->setBrightness((uint8_t)(gSettings.brightness * 255 / 100));
    if (gSettings.touchCalValid == 1 && gLcd->touch()) gLcd->setTouchCalibrate(gSettings.touchCal);
    s_redraw = true;
#if DISP_SCALED
    s_barsDirty = true;                      // rotation may have changed
#endif
}

void uiUnitsChanged() {
    perfUnitsChanged();
    s_redraw = true;
}

// Like LovyanGFX's calibrateTouch(), but abortable with the BOOT button (or
// by waiting), and the points are checked before they are saved.
// Skipping keeps touch on with the uncalibrated default mapping; it can be
// re-run from Settings, or by holding BOOT on the Settings page.
void uiCalibrateTouch() {
    if (!gLcd || !gLcd->touch()) return;
#if PIN_BUZZER >= 0
    buzzOff(); s_buzzUntil = 0;                  // this blocks the loop: don't leave a beep running
#endif
    // Started by holding BOOT: wait for it to be let go, or the first
    // corner would read the still-held button as "skip".
    for (uint32_t t0 = millis(); buttonDown() && millis() - t0 < 10000; ) delay(10);
    const uint8_t rot = gLcd->getRotation();
    gLcd->setRotation(0);                        // touch/panel offsets are 0 in Display.h
    const int W = gLcd->width(), H = gLcd->height();
    uint16_t raw[8];
    bool ok = false, skipped = false;
    for (int attempt = 0; attempt < 2 && !ok && !skipped; ++attempt) {
        bool aborted = false;
        for (int i = 0; i < 4 && !aborted; ++i) {
            int px = (W - 1) * ((i >> 1) & 1);
            int py = (H - 1) * (i & 1);
            gLcd->fillScreen(col::BG);
            gLcd->setTextDatum(middle_center);
            gLcd->setFont(F_SMALL);
            gLcd->setTextColor(col::TEXT);
            gLcd->drawString(attempt ? "Again: touch the red corner" : "Touch the red corner", W / 2, H / 2 - 10);
            gLcd->setTextColor(col::DIM);
            gLcd->drawString("(BOOT button = skip)", W / 2, H / 2 + 12);
            gLcd->fillTriangle(px, py, px + (px ? -24 : 24), py, px, py + (py ? -24 : 24), col::RED);
            lgfx::touch_point_t tp, tp2;
            uint32_t t1 = millis();                  // the previous corner must be released first
            while (gLcd->getTouchRaw(&tp) && millis() - t1 < 5000) delay(5);
            delay(300);
            int32_t sx = 0, sy = 0;
            uint32_t t0 = millis();
            int samples = 0;
            while (samples < 8) {
                if (buttonDown()) { aborted = skipped = true; break; }
                if (millis() - t0 > 30000) { aborted = true; break; }
                if (!gLcd->getTouchRaw(&tp)) { delay(5); continue; }
                delay(10);
                if (!gLcd->getTouchRaw(&tp2) || abs(tp.x - tp2.x) > 20 || abs(tp.y - tp2.y) > 20) continue;
                sx += tp.x + tp2.x; sy += tp.y + tp2.y; ++samples;
            }
            if (aborted) break;
            raw[i * 2] = sx >> 4;
            raw[i * 2 + 1] = sy >> 4;
        }
        if (aborted) break;
        // Sanity: the four corners must be well apart in both raw axes.
        auto spread = [&](int a, int b) {
            int dx = abs((int)raw[a * 2] - (int)raw[b * 2]), dy = abs((int)raw[a * 2 + 1] - (int)raw[b * 2 + 1]);
            return dx > dy ? dx : dy;
        };
        ok = spread(0, 3) > 800 && spread(1, 2) > 800 && spread(0, 1) > 300 && spread(0, 2) > 300;
    }
    gLcd->fillScreen(col::BG);
    gLcd->setRotation(rot);
    if (ok) {
        memcpy(gSettings.touchCal, raw, sizeof raw);
        gSettings.touchCalValid = 1;
        gLcd->setTouchCalibrate(gSettings.touchCal);
    } else if (skipped) {
        while (buttonDown()) delay(10);
        s_btnDown = false; s_btnLong = true;        // don't turn the release into a page change
        if (gSettings.touchCalValid != 1) gSettings.touchCalValid = 2;   // don't ask again at boot
    } else if (gSettings.touchCalValid != 1) {
        // No usable touches twice (or none in 30 s): probably no touch panel.
        gSettings.touchCalValid = 2;
    }
    settingsSave();
    s_redraw = true;
}

void uiBegin() {
#ifdef PIN_SPK_EN
    pinMode(PIN_SPK_EN, OUTPUT);
    digitalWrite(PIN_SPK_EN, HIGH);          // amp off
    ledcAttachChannel(PIN_BUZZER, BEEP_HZ, 8, 2);
    ledcWrite(PIN_BUZZER, 0);
#elif PIN_BUZZER >= 0
    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_BUZZER, LOW);
#endif
#ifdef PIN_LED_R
    for (int pin : {PIN_LED_R, PIN_LED_G, PIN_LED_B}) { pinMode(pin, OUTPUT); digitalWrite(pin, HIGH); }  // RGB LED off
#endif
#if PIN_BUTTON >= 0
    pinMode(PIN_BUTTON, INPUT_PULLUP);
#endif
#if PIN_SD_CS >= 0
    pinMode(PIN_SD_CS, OUTPUT);            // keep the (shared-bus) SD card deselected
    digitalWrite(PIN_SD_CS, HIGH);
#endif
    inputBegin();
    gLcd = new LGFX_Gauge(gSettings.panel, gSettings.touch);
    gLcd->init();
    s_touchOn = gSettings.touch && gLcd->touch();
    uiApplyDisplaySettings();
    splash();

#if DISP_SCALED
    // One UI strip to draw into, two DMA-capable scaled strips.
    s_nbuf = 0;
    s_stripH = STRIP_H;
    s_strip[0].setColorDepth(16);
    s_strip[0].setPsram(false);
#if DISP_SCALE43
    s_line = (uint16_t*)heap_caps_malloc(2 * OUT_W * 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    bool drawBuf = s_line && s_strip[0].createSprite(SCR_W, STRIP_H + 1);   // +1: next strip's first row
#else
    bool drawBuf = s_strip[0].createSprite(SCR_W, STRIP_H);
#endif
    if (drawBuf) {
        for (auto& b : s_out) {
            b = (uint16_t*)heap_caps_malloc(OUT_W * OUT_ROWS(STRIP_H) * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
            if (!b) break;
            ++s_nbuf;
        }
    }
    s_barsDirty = true;
#else
    // Strip buffers need internal DMA-capable RAM: grab them before Wi-Fi /
    // Bluetooth start. Fall back to smaller strips or a single buffer.
    for (int h : {STRIP_H, STRIP_H / 2, STRIP_H / 4}) {
        s_nbuf = 0;
        for (auto& sp : s_strip) {
            sp.setColorDepth(16);
            sp.setPsram(false);
            if (sp.createSprite(SCR_W, h)) ++s_nbuf;
            else break;
        }
        if (s_nbuf > 0) { s_stripH = h; break; }
        for (auto& sp : s_strip) sp.deleteSprite();
    }
#endif
    if (s_nbuf == 0) {
        gLcd->setTextColor(col::RED);
        gLcd->drawString("Out of memory (display buffers)", PANEL_W / 2, PANEL_H / 2 + 50);
    }
    Serial.printf("display: %d x %d px strip buffer(s)\n", s_nbuf, s_stripH);
}

void uiStart() {
    s_pages[0] = makeDashPage();
    s_pages[1] = makeGridPage();
    s_pages[2] = makeGraphPage();
    s_pages[3] = makePerfPage();
    s_pages[4] = makeDtcPage();
    s_pages[5] = makeSettingsPage();

    delay(500);
    if (s_touchOn && gSettings.touchCalValid == 0) uiCalibrateTouch();
    takeSnapshot();
    s_started = true;
    uiGotoPage(gSettings.startPage < 5 ? gSettings.startPage : 0);
}

void uiLoop() {
    if (!s_started) return;
    uint32_t now = millis();
    buzzerTick();
    pollTouch();
    pollButton();
    for (Key k; (k = inputPoll()) != KEY_NONE;) handleKey(k);
    gLive.tickHistory(now);

    Page* p = s_pages[s_page];
    ChannelMask alarmCh = chBit(CH_RPM) | chBit(CH_COOLANT) | chBit(CH_BATTERY) |
                          (gSettings.oilWarn ? chBit(CH_OIL_TEMP) : 0);
    ChannelMask shown = p->wanted();
    obdSetWanted(shown | alarmCh, p->perfMode());

    uint32_t sig = frameSignature(shown);
    bool dataChanged = sig != s_lastSig;
    uint32_t since = now - s_lastFrame;
    bool due = (s_redraw || dataChanged || p->animating() || s_alarmMask || s_shift)
                   ? since >= UI_MIN_FRAME_MS
                   : since >= UI_IDLE_FRAME_MS;
    if (!due) { delay(2); return; }

    takeSnapshot();
    checkAlarms();
    s_lastSig = sig;
    s_lastFrame = s_now;
    s_redraw = false;
    renderFrame();
}
