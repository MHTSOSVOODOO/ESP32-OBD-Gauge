#include "Ui.h"
#include "UiCore.h"
#include "Config.h"
#include "Settings.h"
#include "Obd.h"
#include "Net.h"

LGFX_Gauge* gLcd = nullptr;

namespace {

LGFX_Sprite s_strip[2];
Page*    s_pages[6];
const int PAGE_COUNT = 6;
int      s_page = 0;
uint32_t s_now = 0;
uint32_t s_lastFrame = 0;
uint32_t s_lastData = 0;
bool     s_redraw = true;

// touch tracking
bool     s_touchDown = false;
int      s_tx0, s_ty0, s_tx, s_ty;
uint32_t s_tDown = 0;
bool     s_longFired = false, s_dragging = false;

// button
bool     s_btnDown = false;
uint32_t s_btnSince = 0;
bool     s_btnLong = false;

// buzzer / alarms
uint32_t s_buzzUntil = 0;
bool     s_shiftWas = false;
uint32_t s_alarmMask = 0;
char     s_alarmText[40] = "";

void beep(uint16_t ms) {
#if PIN_BUZZER >= 0
    if (!gSettings.buzzer) return;
    digitalWrite(PIN_BUZZER, HIGH);
    s_buzzUntil = millis() + ms;
#endif
}

void buzzerTick() {
#if PIN_BUZZER >= 0
    if (s_buzzUntil && (int32_t)(millis() - s_buzzUntil) >= 0) {
        digitalWrite(PIN_BUZZER, LOW);
        s_buzzUntil = 0;
    }
#endif
}

// ── Alarms ───────────────────────────────────────────────────────────────
void checkAlarms() {
    uint32_t mask = 0;
    char text[40] = "";
    auto fresh = [](Channel ch, float& v) {
        ChannelValue c = gLive.get(ch);
        if (!c.valid() || s_now - c.stamp > 3000) return false;
        v = c.value; return true;
    };
    float v;
    if (fresh(CH_COOLANT, v) && v >= gSettings.coolantWarn) {
        mask |= 1; snprintf(text, sizeof text, "COOLANT %.0f", rangeToDisplay(CH_COOLANT, v, settingsUnits()));
    }
    if (fresh(CH_OIL_TEMP, v) && v >= gSettings.oilWarn) {
        mask |= 2; if (!text[0]) snprintf(text, sizeof text, "OIL %.0f", rangeToDisplay(CH_OIL_TEMP, v, settingsUnits()));
    }
    if (fresh(CH_BATTERY, v) && (v < gSettings.voltLow / 10.0f || v > gSettings.voltHigh / 10.0f)) {
        mask |= 4; if (!text[0]) snprintf(text, sizeof text, "BATTERY %.1fV", v);
    }
    if ((mask & ~s_alarmMask) != 0) beep(400);           // new alarm
    s_alarmMask = mask;
    strlcpy(s_alarmText, text, sizeof s_alarmText);

    bool shift = false;
    ChannelValue rpm = gLive.get(CH_RPM);
    if (rpm.valid() && s_now - rpm.stamp < 1000 && rpm.value >= gSettings.shiftRpm) shift = true;
    if (shift && !s_shiftWas) beep(80);
    s_shiftWas = shift;
}

// ── Status bar ───────────────────────────────────────────────────────────
void drawStatus(Gc& g) {
    if (!g.vis(0, STATUS_H)) return;
    ObdStatus st = obdStatus();
    bool alarm = s_alarmMask != 0;
    uint16_t bg = col::PANEL;
    if (alarm && uiBlink(500)) bg = col::RED;
    if (s_shiftWas && uiBlink(160)) bg = col::BLUE;
    g.fillRect(0, 0, SCR_W, STATUS_H, bg);
    g.hline(0, STATUS_H - 1, SCR_W, col::LINE);

    g.text(s_pages[s_page]->title(), 4, 2, F_SMALL, col::TEXT);

    // page dots
    for (int i = 0; i < PAGE_COUNT; ++i)
        g.fillRect(96 + i * 8, 7, 5, 4, i == s_page ? col::ACCENT : col::FAINT);

    if (alarm) {
        g.text(s_alarmText, 196, 2, F_SMALL, col::TEXT, top_center);
    } else if (st.milKnown && st.milOn) {
        g.text("MIL", 158, 2, F_SMALL, col::AMBER);
        char n[8]; snprintf(n, sizeof n, "%u", st.dtcCount);
        g.text(n, 186, 2, F_SMALL, col::AMBER);
    }

    uint16_t dot = col::RED;
    if (st.state == OBD_RUNNING) dot = col::GREEN;
    else if (st.state == OBD_NO_ECU || st.state == OBD_SEARCHING || st.state == OBD_INIT) dot = col::AMBER;
    char right[32];
    if (st.state == OBD_RUNNING) snprintf(right, sizeof right, "%s %.0f/s", st.link, st.rate);
    else snprintf(right, sizeof right, "%s", obdStateName(st.state));
    g.text(right, SCR_W - 16, 2, F_SMALL, col::DIM, top_right);
    g.fillCircle(SCR_W - 8, 9, 4, (st.state == OBD_RUNNING || uiBlink(600)) ? dot : col::PANEL2);
}

// Connection overlay when there's no data yet (shown on data pages).
void drawConnOverlay(Gc& g) {
    ObdStatus st = obdStatus();
    if (st.state == OBD_RUNNING) return;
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

void renderFrame() {
    Page* p = s_pages[s_page];
    p->update(s_now);
    gLcd->startWrite();
    for (int i = 0; i < SCR_H / STRIP_H; ++i) {
        LGFX_Sprite& sp = s_strip[i & 1];
        Gc g{&sp, i * STRIP_H, STRIP_H};
        sp.fillScreen(col::BG);
        p->draw(g);
        drawStatus(g);
        if (s_page <= 3) drawConnOverlay(g);
        gLcd->pushImageDMA(0, i * STRIP_H, SCR_W, STRIP_H, (const lgfx::swap565_t*)sp.getBuffer());
    }
    gLcd->endWrite();
    gLcd->waitDMA();
}

// ── Input ────────────────────────────────────────────────────────────────
bool dispatch(const TouchEvt& e) {
    if (e.kind == TouchEvt::SWIPE_L) { uiGotoPage((s_page + 1) % PAGE_COUNT); return true; }
    if (e.kind == TouchEvt::SWIPE_R) { uiGotoPage((s_page + PAGE_COUNT - 1) % PAGE_COUNT); return true; }
    if (e.kind == TouchEvt::TAP && e.y < STATUS_H + 4) {          // tap the status bar = next page
        uiGotoPage((s_page + 1) % PAGE_COUNT);
        return true;
    }
    return s_pages[s_page]->onTouch(e);
}

void pollTouch() {
    if (!gSettings.touch || !gLcd->touch()) return;
    int32_t x, y;
    bool down = gLcd->getTouch(&x, &y) > 0;
    uint32_t now = millis();
    if (down) {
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
            s_dragging = true;
            if (dyStep && dispatch({TouchEvt::DRAG, s_tx, s_ty, dyStep})) s_redraw = true;
        }
    } else if (s_touchDown) {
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
        if (!s_btnLong && now - s_btnSince > 30) uiGotoPage((s_page + 1) % PAGE_COUNT);
    }
#endif
}

void splash() {
    gLcd->fillScreen(col::BG);
    gLcd->setTextDatum(middle_center);
    gLcd->setFont(F_BIG);
    gLcd->setTextColor(col::ACCENT);
    gLcd->drawString(FW_NAME, SCR_W / 2, SCR_H / 2 - 16);
    gLcd->setFont(F_SMALL);
    gLcd->setTextColor(col::DIM);
    gLcd->drawString("v" FW_VERSION "  -  " BOARD_NAME, SCR_W / 2, SCR_H / 2 + 20);
}

} // namespace

// ── Public helpers ───────────────────────────────────────────────────────
uint32_t uiNow() { return s_now; }
bool uiBlink(uint16_t period) { return (s_now / (period / 2)) & 1; }
void uiRequestRedraw() { s_redraw = true; }

void uiGotoPage(int idx) {
    if (idx < 0 || idx >= PAGE_COUNT) return;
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
    if (gSettings.touchCalValid) gLcd->setTouchCalibrate(gSettings.touchCal);
    s_redraw = true;
}

void uiUnitsChanged() {
    perfUnitsChanged();
    s_redraw = true;
}

// Like LovyanGFX's calibrateTouch(), but can be skipped with the BOOT button
// (or by waiting) so a board without a touch panel never gets stuck here.
void uiCalibrateTouch() {
    if (!gLcd->touch()) return;
    const uint8_t rot = gLcd->getRotation();
    const uint8_t pr = 0, tr = 0;                // offsets are 0 in Display.h
    gLcd->setRotation(((tr ^ pr) & 4) | (-(tr + pr) & 3));
    uint16_t raw[8];
    bool ok = true;
    for (int i = 0; i < 4 && ok; ++i) {
        int px = (gLcd->width() - 1) * ((i >> 1) & 1);
        int py = (gLcd->height() - 1) * (i & 1);
        gLcd->fillScreen(col::BG);
        gLcd->setTextDatum(middle_center);
        gLcd->setFont(F_SMALL);
        gLcd->setTextColor(col::TEXT);
        gLcd->drawString("Touch the red corner", gLcd->width() / 2, gLcd->height() / 2 - 10);
        gLcd->setTextColor(col::DIM);
        gLcd->drawString("(BOOT button = skip)", gLcd->width() / 2, gLcd->height() / 2 + 12);
        gLcd->fillTriangle(px, py, px + (px ? -24 : 24), py, px, py + (py ? -24 : 24), col::RED);
        delay(400);
        lgfx::touch_point_t tp, tp2;
        int32_t sx = 0, sy = 0;
        uint32_t t0 = millis();
        int samples = 0;
        while (samples < 8) {
            if (digitalRead(PIN_BUTTON) == LOW || millis() - t0 > 30000) { ok = false; break; }
            if (!gLcd->getTouchRaw(&tp)) { delay(5); continue; }
            delay(10);
            if (!gLcd->getTouchRaw(&tp2) || abs(tp.x - tp2.x) > 20 || abs(tp.y - tp2.y) > 20) continue;
            sx += tp.x + tp2.x; sy += tp.y + tp2.y; ++samples;
        }
        if (!ok) break;
        raw[i * 2] = sx >> 4;
        raw[i * 2 + 1] = sy >> 4;
        gLcd->fillScreen(col::BG);
        uint32_t t1 = millis();
        while (gLcd->getTouchRaw(&tp) && millis() - t1 < 3000) delay(5);   // wait for release
    }
    gLcd->setRotation(rot);
    if (ok) {
        memcpy(gSettings.touchCal, raw, sizeof raw);
        gSettings.touchCalValid = 1;
        gLcd->setTouchCalibrate(gSettings.touchCal);
        settingsSave();
    } else {
        while (digitalRead(PIN_BUTTON) == LOW) delay(10);
        if (!gSettings.touchCalValid) { gSettings.touch = 0; settingsSave(); }   // no panel: stop asking
    }
    s_redraw = true;
}

void uiBegin() {
#if PIN_BUZZER >= 0
    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_BUZZER, LOW);
#endif
#if PIN_BUTTON >= 0
    pinMode(PIN_BUTTON, INPUT_PULLUP);
#endif
    gLcd = new LGFX_Gauge(gSettings.panel, gSettings.invert, gSettings.touch);
    gLcd->init();
    uiApplyDisplaySettings();
    splash();

    for (auto& sp : s_strip) {
        sp.setColorDepth(16);
        sp.setPsram(false);                    // DMA needs internal RAM
        sp.createSprite(SCR_W, STRIP_H);
    }

    s_pages[0] = makeDashPage();
    s_pages[1] = makeGridPage();
    s_pages[2] = makeGraphPage();
    s_pages[3] = makePerfPage();
    s_pages[4] = makeDtcPage();
    s_pages[5] = makeSettingsPage();

    delay(700);
    if (gSettings.touch && gLcd->touch() && !gSettings.touchCalValid) uiCalibrateTouch();
    uiGotoPage(gSettings.startPage < 5 ? gSettings.startPage : 0);
}

void uiLoop() {
    s_now = millis();
    buzzerTick();
    pollTouch();
    pollButton();
    gLive.tickHistory(s_now);

    Page* p = s_pages[s_page];
    obdSetWanted(p->wanted() | chBit(CH_RPM) | chBit(CH_COOLANT) | chBit(CH_BATTERY) |
                 (gSettings.oilWarn ? chBit(CH_OIL_TEMP) : 0), p->perfMode());

    uint32_t upd = gLive.updateCounter();
    bool dataChanged = upd != s_lastData;
    uint32_t since = s_now - s_lastFrame;
    bool due = (s_redraw || dataChanged || p->animating() || s_alarmMask || s_shiftWas)
                   ? since >= UI_MIN_FRAME_MS
                   : since >= UI_IDLE_FRAME_MS;
    if (!due) { delay(2); return; }

    checkAlarms();
    s_lastData = upd;
    s_lastFrame = s_now;
    s_redraw = false;
    renderFrame();
}
