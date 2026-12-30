// Pages.cpp — Dash, Grid, Graph, Perf, Codes. (Settings lives in PageSettings.cpp)
#include "UiCore.h"
#include "Settings.h"
#include "Obd.h"
#include "Perf.h"
#include "Gps.h"

// ── Shared helpers ───────────────────────────────────────────────────────
bool fmtChannel(Channel ch, char* out, size_t cap, const char** unit, float* dispValue) {
    const DisplayUnits u = settingsUnits();
    const char* suf = "";
    uint8_t dec = 0;
    toDisplay(ch, 0, u, &suf, &dec);
    if (unit) *unit = suf;
    if (!obdChannelSupported(ch)) { strlcpy(out, "n/a", cap); return false; }
    const ChannelValue& v = uiValue(ch);
    if (!liveFresh(v, uiNow(), 3000)) { strlcpy(out, "--", cap); return false; }
    float d = toDisplay(ch, v.value, u, &suf, &dec);
    if (isnan(d)) { strlcpy(out, "--", cap); return false; }
    if (dec == 0 && fabsf(d) < 0.5f) d = 0;      // avoid "-0"
    snprintf(out, cap, "%.*f", dec, d);
    if (dispValue) *dispValue = d;
    return true;
}

uint16_t valueColor(Channel ch, float v) {
    switch (ch) {
        case CH_COOLANT:
            if (v >= gSettings.coolantWarn) return col::RED;
            if (v >= gSettings.coolantWarn - 8) return col::AMBER;
            if (v < 60) return col::ACCENT;               // still cold
            return col::TEXT;
        case CH_OIL_TEMP:
            if (gSettings.oilWarn > 0 && v >= gSettings.oilWarn) return col::RED;
            if (gSettings.oilWarn > 0 && v >= gSettings.oilWarn - 10) return col::AMBER;
            if (v < 60) return col::ACCENT;
            return col::TEXT;
        case CH_BATTERY:
        case CH_ECU_VOLT:
            if (v < gSettings.voltLow / 10.0f || v > gSettings.voltHigh / 10.0f) return col::RED;
            if (v < 12.2f) return col::AMBER;
            return col::TEXT;
        case CH_STFT1: case CH_STFT2: case CH_LTFT1: case CH_LTFT2:
            if (fabsf(v) > 20) return col::RED;
            if (fabsf(v) > 10) return col::AMBER;
            return col::TEXT;
        case CH_FUEL_LEVEL:
            return v < 10 ? col::AMBER : col::TEXT;
        case CH_RPM:
            if (v >= gSettings.redline) return col::RED;
            if (v >= gSettings.shiftRpm) return col::AMBER;
            return col::TEXT;
        case CH_BOOST:
            return v > 0 ? col::ACCENT : col::TEXT;
        default:
            return col::TEXT;
    }
}

// "min / max" in display units. For inverted units (mpg) the order flips,
// and values that don't convert (fuel cut -> infinite mpg) show "--".
static void fmtMinMax(Channel ch, const ChannelValue& v, const char* fmtSep, char* out, size_t cap) {
    const DisplayUnits u = settingsUnits();
    uint8_t dec; const char* s;
    toDisplay(ch, 0, u, &s, &dec);
    float a = toDisplay(ch, v.min, u, nullptr, nullptr), b = toDisplay(ch, v.max, u, nullptr, nullptr);
    if (kChannels[ch].unit == U_L100 && u.sys == UNITS_IMPERIAL) { float t = a; a = b; b = t; }
    char sa[12], sb[12];
    if (isnan(a)) strlcpy(sa, "--", sizeof sa); else snprintf(sa, sizeof sa, "%.*f", dec, a);
    if (isnan(b)) strlcpy(sb, "--", sizeof sb); else snprintf(sb, sizeof sb, "%.*f", dec, b);
    snprintf(out, cap, fmtSep, sa, sb);
}

static void drawBar(Gc& g, int x, int y, int w, Channel ch, float disp, bool ok, uint16_t c) {
    const DisplayUnits u = settingsUnits();
    float lo = rangeToDisplay(ch, kChannels[ch].min, u);
    float hi = rangeToDisplay(ch, kChannels[ch].max, u);
    if (lo > hi) { float t = lo; lo = hi; hi = t; }
    g.fillRect(x, y, w, 4, col::PANEL2);
    if (!ok || hi <= lo) return;
    float f = (disp - lo) / (hi - lo);
    if (f < 0) f = 0;
    if (f > 1) f = 1;
    if (lo < 0 && hi > 0) {                       // centre-zero bar (trims, boost)
        int zx = x + (int)(w * (-lo / (hi - lo)));
        int vx = x + (int)(w * f);
        g.vline(zx, y - 2, 8, col::DIM);
        if (vx >= zx) g.fillRect(zx, y, vx - zx + 1, 4, c);
        else          g.fillRect(vx, y, zx - vx, 4, c);
    } else {
        g.fillRect(x, y, (int)(w * f), 4, c);
    }
}

void drawTile(Gc& g, int x, int y, int w, int h, Channel ch, bool showMinMax) {
    if (!g.vis(y, h)) return;
    char txt[16];
    const char* unit = "";
    float disp = 0;
    bool ok = fmtChannel(ch, txt, sizeof txt, &unit, &disp);
    const ChannelValue& v = uiValue(ch);
    uint16_t vc = ok ? valueColor(ch, v.value) : col::FAINT;

    g.fillRound(x, y, w, h, 6, col::PANEL);
    if (vc == col::RED) g.drawRound(x, y, w, h, 6, uiBlink(500) ? col::RED : col::RED_D);

    g.text(kChannels[ch].label, x + 6, y + 3, F_SMALL, col::DIM);
    g.text(unit, x + w - 6, y + 3, F_SMALL, col::DIM, top_right);

    const int top = y + 20;
    const int bottom = y + h - (showMinMax ? 22 : 10);
    const int avail = bottom - top;
    const int cy = top + avail / 2;
    if (ok) {
        float sc = avail / 50.0f;
        if (sc > 1.1f) sc = 1.1f;
        int tw = g.textWidth(txt, F_SEG, sc);
        if (tw > w - 10) sc *= (float)(w - 10) / tw;
        g.text(txt, x + w / 2, cy, F_SEG, vc, middle_center, sc);
    } else {
        g.text(txt, x + w / 2, cy, F_MED2, vc, middle_center);
    }

    if (showMinMax && v.valid()) {
        char mm[32];
        fmtMinMax(ch, v, "%s / %s", mm, sizeof mm);
        g.text(mm, x + w / 2, y + h - 21, F_SMALL, col::FAINT, top_center);
    }
    drawBar(g, x + 6, y + h - 7, w - 12, ch, disp, ok, vc == col::TEXT ? col::ACCENT : vc);
}

static Channel nextChannel(Channel cur, int dir) {
    int c = cur;
    for (int i = 0; i < CH_COUNT; ++i) {
        c = (c + dir + CH_COUNT) % CH_COUNT;
        if (obdChannelSupported((Channel)c)) return (Channel)c;
    }
    return cur;
}

static bool inRect(const TouchEvt& e, int x, int y, int w, int h) {
    return e.x >= x && e.x < x + w && e.y >= y && e.y < y + h;
}

// Encoder focus over configurable tiles: SELECT picks a tile and turning moves
// between tiles; SELECT again edits it (turning changes its channel); ACTION
// resets that tile's min/max; BACK steps out.
struct TileFocus {
    int8_t idx = -1;
    bool   edit = false;
    bool active() const { return idx >= 0; }
    void reset() { idx = -1; edit = false; }
    bool key(Key k, uint8_t* slots, int n) {
        if (idx < 0) {
            if (k == KEY_SELECT) { idx = 0; return true; }
            return false;
        }
        if (edit) {
            if (k == KEY_CW || k == KEY_CCW) {
                slots[idx] = nextChannel((Channel)slots[idx], k == KEY_CW ? 1 : -1);
                settingsSaveLater();
            } else if (k == KEY_SELECT || k == KEY_BACK) {
                edit = false;
            }
            return true;
        }
        switch (k) {
            case KEY_CW:     idx = (int8_t)((idx + 1) % n); break;
            case KEY_CCW:    idx = (int8_t)((idx + n - 1) % n); break;
            case KEY_SELECT: edit = true; break;
            case KEY_BACK:   reset(); break;
            case KEY_ACTION: gLive.resetMinMax((Channel)slots[idx]); break;
            default: break;
        }
        return true;
    }
    void outline(Gc& g, int i, int x, int y, int w, int h) const {
        if (i != idx) return;
        uint16_t c = edit ? col::AMBER : col::ACCENT;
        g.drawRound(x, y, w, h, 6, c);
        g.drawRound(x + 1, y + 1, w - 2, h - 2, 5, c);
    }
};

// ── Dash: segmented tacho + speed + three tiles ──────────────────────────
class DashPage : public Page {
    float _rpm = 0;
    bool  _anim = false;
    TileFocus _focus;
    static const int CX = 106, CY = 134, R1 = 102, R0 = 84;
    static const int TX = 214, TW = 104, TH = 70;

public:
    const char* title() override { return "Dash"; }
    ChannelMask wanted() override {
        ChannelMask m = chBit(CH_RPM) | chBit(CH_SPEED) | chBit(uiSpeedChannel());
        for (uint8_t c : gSettings.mainSlots) m |= chBit((Channel)c);
        return m;
    }
    bool animating() override { return _anim; }
    uint8_t overlay() override { return 2; }
    void enter() override { _focus.reset(); }
    bool modal() override { return _focus.active(); }
    bool onKey(Key k) override { return _focus.key(k, gSettings.mainSlots, MAIN_SLOTS); }

    void update(uint32_t now) override {
        const ChannelValue& r = uiValue(CH_RPM);
        float target = liveFresh(r, now, 2000) ? r.value : 0;
        float d = target - _rpm;
        _rpm += d * 0.5f;
        _anim = fabsf(d) > 15;
        if (!_anim) _rpm = target;
    }

    void draw(Gc& g) override {
        if (g.vis(CY - R1 - 6, 2 * R1 + 12)) drawTacho(g);
        for (int i = 0; i < MAIN_SLOTS; ++i) {
            drawTile(g, TX, 20 + i * (TH + 4), TW, TH, (Channel)gSettings.mainSlots[i], false);
            _focus.outline(g, i, TX, 20 + i * (TH + 4), TW, TH);
        }
    }

    void drawTacho(Gc& g) {
        const int maxRpm = gSettings.rpmMax;
        int segs = maxRpm / 250;
        if (segs > 48) segs = 48;
        const float segA = 270.0f / segs;
        const bool shift = _rpm >= gSettings.shiftRpm;
        const bool flash = shift && uiBlink(140);
        for (int i = 0; i < segs; ++i) {
            float rs = (float)i * maxRpm / segs;
            float a0 = 135 + i * segA + 0.9f, a1 = 135 + (i + 1) * segA - 0.9f;
            uint16_t on, off;
            if (rs >= gSettings.redline)              { on = col::RED;   off = col::RED_D; }
            else if (rs >= gSettings.shiftRpm - 1500) { on = col::AMBER; off = col::AMBER_D; }
            else                                      { on = col::ACCENT; off = col::ACCENT_D; }
            bool lit = _rpm > rs + 1;
            uint16_t c = lit ? on : off;
            if (flash && lit) c = col::TEXT;
            g.fillArc(CX, CY, R0, R1, a0, a1, c);
        }
        g.fillArc(CX, CY, R0 - 5, R0 - 4, 135, 405, col::LINE);

        for (int k = 0; k * 1000 <= maxRpm; ++k) {
            float a = (135 + 270.0f * k * 1000 / maxRpm) * DEG_TO_RAD;
            int x = CX + (int)(cosf(a) * 68), y = CY + (int)(sinf(a) * 68);
            char n[4]; snprintf(n, sizeof n, "%d", k);
            g.text(n, x, y, F_SMALL, k * 1000 >= gSettings.redline ? col::RED : col::DIM, middle_center);
        }

        char sp[12]; const char* unit;
        bool ok = fmtChannel(uiSpeedChannel(), sp, sizeof sp, &unit);
        if (ok) g.text(sp, CX, CY - 10, F_SEG, col::TEXT, middle_center, 1.3f);
        else    g.text(sp, CX, CY - 10, F_BIG, col::FAINT, middle_center);
        char un[16];
        if (HAS_GPS) snprintf(un, sizeof un, "%s %s", unit, uiUsingGpsSpeed() ? "GPS" : "OBD");
        else strlcpy(un, unit, sizeof un);
        g.text(un, CX, CY + 24, F_SMALL, col::DIM, top_center);

        char rp[12];
        const ChannelValue& r = uiValue(CH_RPM);
        bool rok = liveFresh(r, uiNow(), 2000);
        if (rok) snprintf(rp, sizeof rp, "%d", ((int)r.value + 5) / 10 * 10); else strlcpy(rp, "--", sizeof rp);
        g.text(rp, CX, CY + 48, F_MED2, rok ? valueColor(CH_RPM, r.value) : col::FAINT, top_center);
        g.text("rpm", CX, CY + 76, F_SMALL, col::FAINT, top_center);
    }

    bool onTouch(const TouchEvt& e) override {
        for (int i = 0; i < MAIN_SLOTS; ++i) {
            if (!inRect(e, TX, 20 + i * (TH + 4), TW, TH)) continue;
            if (e.kind == TouchEvt::TAP) {
                gSettings.mainSlots[i] = nextChannel((Channel)gSettings.mainSlots[i], 1);
                settingsSaveLater();
                return true;
            }
            if (e.kind == TouchEvt::LONG) { gLive.resetMinMax((Channel)gSettings.mainSlots[i]); return true; }
        }
        if (e.kind == TouchEvt::LONG) { gLive.resetMinMax(); return true; }
        return false;
    }
    void onButtonLong() override { gLive.resetMinMax(); }
};

// ── Grid: six configurable tiles ─────────────────────────────────────────
class GridPage : public Page {
    TileFocus _focus;
    static void rect(int i, int& x, int& y, int& w, int& h) {
        x = 2 + (i % 3) * 106; y = 20 + (i / 3) * 110; w = 104; h = 108;
    }
public:
    const char* title() override { return "Grid"; }
    ChannelMask wanted() override {
        ChannelMask m = 0;
        for (uint8_t c : gSettings.gridSlots) m |= chBit((Channel)c);
        return m;
    }
    void enter() override { _focus.reset(); }
    bool modal() override { return _focus.active(); }
    bool onKey(Key k) override { return _focus.key(k, gSettings.gridSlots, GRID_SLOTS); }
    void draw(Gc& g) override {
        for (int i = 0; i < GRID_SLOTS; ++i) {
            int x, y, w, h; rect(i, x, y, w, h);
            drawTile(g, x, y, w, h, (Channel)gSettings.gridSlots[i], true);
            _focus.outline(g, i, x, y, w, h);
        }
    }
    bool onTouch(const TouchEvt& e) override {
        for (int i = 0; i < GRID_SLOTS; ++i) {
            int x, y, w, h; rect(i, x, y, w, h);
            if (!inRect(e, x, y, w, h)) continue;
            if (e.kind == TouchEvt::TAP) {
                gSettings.gridSlots[i] = nextChannel((Channel)gSettings.gridSlots[i], 1);
                settingsSaveLater();
                return true;
            }
            if (e.kind == TouchEvt::LONG) { gLive.resetMinMax((Channel)gSettings.gridSlots[i]); return true; }
        }
        return false;
    }
    void onButtonLong() override { gLive.resetMinMax(); }
};

// ── Graph: 60 s history of one channel ───────────────────────────────────
class GraphPage : public Page {
    float    _h[HISTORY_LEN];
    float    _lo = 0, _hi = 1;
    bool     _any = false;
    uint32_t _fetched = 0;
    bool     _chanMode = false;
    static const int X0 = 42, X1 = 314, Y0 = 72, Y1 = 234;

    Channel ch() const { return (Channel)gSettings.graphCh; }

    void fetch() {
        gLive.history(ch(), _h);
        const DisplayUnits u = settingsUnits();
        float lo = INFINITY, hi = -INFINITY;
        _any = false;
        for (int i = 0; i < HISTORY_LEN; ++i) {
            if (isnan(_h[i])) continue;
            _h[i] = toDisplay(ch(), _h[i], u, nullptr, nullptr);
            if (isnan(_h[i])) continue;
            _any = true;
            if (_h[i] < lo) lo = _h[i];
            if (_h[i] > hi) hi = _h[i];
        }
        if (!_any) { lo = rangeToDisplay(ch(), kChannels[ch()].min, u); hi = rangeToDisplay(ch(), kChannels[ch()].max, u); }
        if (lo > hi) { float t = lo; lo = hi; hi = t; }
        float span = hi - lo;
        float minSpan = fabsf(rangeToDisplay(ch(), kChannels[ch()].max, u) - rangeToDisplay(ch(), kChannels[ch()].min, u)) * 0.1f;
        if (span < minSpan) { float m = (hi + lo) / 2; lo = m - minSpan / 2; hi = m + minSpan / 2; span = minSpan; }
        if (span <= 0) span = 1;
        _lo = lo - span * 0.1f;
        _hi = hi + span * 0.1f;
    }
    int yOf(float v) const { return Y1 - (int)((v - _lo) / (_hi - _lo) * (Y1 - Y0)); }

public:
    const char* title() override { return "Graph"; }
    ChannelMask wanted() override { return chBit(ch()); }
    void enter() override { _fetched = 0; _chanMode = false; }
    bool modal() override { return _chanMode; }
    // SELECT: turn to change channel; SELECT/BACK: done. ACTION: reset min/max.
    bool onKey(Key k) override {
        if (k == KEY_SELECT) { _chanMode = !_chanMode; return true; }
        if (k == KEY_ACTION) { gLive.resetMinMax(ch()); return true; }
        if (!_chanMode) return false;
        if (k == KEY_BACK) { _chanMode = false; return true; }
        if (k == KEY_CW || k == KEY_CCW) {
            gSettings.graphCh = nextChannel(ch(), k == KEY_CW ? 1 : -1);
            settingsSaveLater();
            _fetched = 0;
        }
        return true;
    }
    void update(uint32_t now) override {
        if (_fetched == 0 || now - _fetched >= HISTORY_PERIOD_MS) { _fetched = now; fetch(); }
    }

    void draw(Gc& g) override {
        char txt[16]; const char* unit; float d;
        bool ok = fmtChannel(ch(), txt, sizeof txt, &unit, &d);
        const ChannelValue& v = uiValue(ch());
        g.text(kChannels[ch()].name, 8, 24, F_MED, _chanMode ? col::AMBER : col::TEXT);
        g.text(unit, 316, 24, F_SMALL, col::DIM, top_right);
        if (ok) g.text(txt, 316 - g.textWidth(unit, F_SMALL) - 6, 22, F_SEG, valueColor(ch(), v.value), top_right, 0.8f);
        else    g.text(txt, 290, 24, F_MED2, col::FAINT, top_right);
        if (v.valid()) {
            char mm[40];
            fmtMinMax(ch(), v, "min %s  max %s", mm, sizeof mm);
            g.text(mm, 8, 46, F_SMALL, col::DIM);
        }

        if (!g.vis(Y0 - 8, Y1 - Y0 + 16)) return;
        g.drawRect(X0, Y0, X1 - X0 + 1, Y1 - Y0 + 1, col::LINE);
        for (int k = 0; k <= 4; ++k) {
            float val = _lo + (_hi - _lo) * k / 4;
            int y = yOf(val);
            if (k > 0 && k < 4) g.hline(X0 + 1, y, X1 - X0 - 1, col::PANEL2);
            char l[12];
            float span = _hi - _lo;
            snprintf(l, sizeof l, span < 2 ? "%.2f" : span < 20 ? "%.1f" : "%.0f", val);
            g.text(l, X0 - 4, y, F_SMALL, col::FAINT, middle_right);
        }
        if (!_any) { g.text("waiting for data", (X0 + X1) / 2, (Y0 + Y1) / 2, F_SMALL, col::FAINT, middle_center); return; }
        const float dx = (float)(X1 - X0 - 2) / (HISTORY_LEN - 1);
        int px = -1, py = 0;
        for (int i = 0; i < HISTORY_LEN; ++i) {
            if (isnan(_h[i])) { px = -1; continue; }
            int x = X0 + 1 + (int)(i * dx);
            int y = yOf(_h[i]);
            if (y < Y0 + 1) y = Y0 + 1;
            if (y > Y1 - 1) y = Y1 - 1;
            g.vline(x, y, Y1 - y, col::ACCENT_D);
            if (px >= 0) { g.line(px, py, x, y, col::ACCENT); g.line(px, py - 1, x, y - 1, col::ACCENT); }
            px = x; py = y;
        }
        g.text("60 s", X1 - 4, Y1 - 4, F_SMALL, col::FAINT, bottom_right);
    }

    bool onTouch(const TouchEvt& e) override {
        if (e.kind == TouchEvt::TAP) {
            gSettings.graphCh = nextChannel(ch(), e.x < SCR_W / 2 ? -1 : 1);
            settingsSaveLater();
            _fetched = 0;
            return true;
        }
        if (e.kind == TouchEvt::LONG) { gLive.resetMinMax(ch()); return true; }
        return false;
    }
    void onButtonLong() override { gSettings.graphCh = nextChannel(ch(), 1); settingsSaveLater(); _fetched = 0; }
};

// ── Perf: acceleration timer ─────────────────────────────────────────────
static PerfTimer s_perf;
static bool s_perfInit = false;

void perfUnitsChanged() {
    s_perf.setTargets(gSettings.units == UNITS_IMPERIAL);
    float b[PerfTimer::N];
    bestsLoad(b, PerfTimer::N);
    for (int i = 0; i < PerfTimer::N; ++i) s_perf.setBest(i, b[i]);
    s_perfInit = true;
}

class PerfPage : public Page {
    uint32_t _lastStamp = 0;
    bool     _gps = false;          // timing from GPS samples (time of fix) instead of OBD
    int32_t  _clockOffset = 0;      // millis() - GPS ms, for the running clock

    void restart() {
        s_perf.reset();
        _lastStamp = 0;
        gpsClearSamples();
    }
    uint32_t perfNow() const { return _gps ? uiNow() - _clockOffset : uiNow(); }

public:
    const char* title() override { return "Perf"; }
    ChannelMask wanted() override { return chBit(CH_SPEED) | chBit(CH_RPM) | chBit(uiSpeedChannel()); }
    // Poll OBD speed flat out only when it is the timing source.
    bool perfMode() override { return !uiUsingGpsSpeed(); }
    uint8_t overlay() override { return uiUsingGpsSpeed() ? 0 : 2; }
    bool animating() override { return s_perf.state() == PerfTimer::RUNNING; }
    void enter() override {
        if (!s_perfInit) perfUnitsChanged();
        _gps = uiUsingGpsSpeed();
        restart();                      // samples were not fed while away: start clean
    }
    // SELECT or ACTION: re-arm. Hold SELECT (encoder) or both buttons
    // (two-button board, where holding SEL means BACK): clear the best times.
    bool onKey(Key k) override {
        if (k == KEY_SELECT) { restart(); return true; }
        if (k == KEY_SELECT_LONG || (HAS_BUTTONS2 && k == KEY_ACTION)) {
            for (int i = 0; i < PerfTimer::N; ++i) s_perf.setBest(i, NAN);
            bestsClearAll();
            return true;
        }
        return false;
    }

    void update(uint32_t now) override {
        bool gps = uiUsingGpsSpeed();
        if (gps != _gps) { _gps = gps; restart(); }        // source changed: don't mix clocks
        if (_gps) {
            GpsSample smp;
            while (gpsPopSample(smp)) {
                _clockOffset = (int32_t)(smp.m - smp.t);
                s_perf.feed(smp.kmh, smp.t);
            }
            if (!liveFresh(uiValue(CH_GPS_SPEED), now, PerfTimer::MAX_GAP_MS)) s_perf.abort();
        } else {
            const ChannelValue& v = uiValue(CH_SPEED);
            if (v.valid() && v.stamp != _lastStamp) {
                _lastStamp = v.stamp;
                s_perf.feed(v.value, v.stamp);
            }
            if (!liveFresh(v, now, PerfTimer::MAX_GAP_MS)) s_perf.abort();   // speed stopped arriving
        }
        if (s_perf.takeBestsChanged()) {
            float b[PerfTimer::N];
            for (int i = 0; i < PerfTimer::N; ++i) b[i] = s_perf.best(i);
            bestsSave(b, PerfTimer::N);
        }
    }

    void draw(Gc& g) override {
        char sp[12]; const char* unit;
        bool ok = fmtChannel(_gps ? CH_GPS_SPEED : CH_SPEED, sp, sizeof sp, &unit);
        g.fillRound(4, 22, 156, 214, 8, col::PANEL);
        if (ok) g.text(sp, 82, 70, F_SEG, col::TEXT, middle_center, 1.3f);
        else    g.text(sp, 82, 70, F_BIG, col::FAINT, middle_center);
        char buf[32];
        if (HAS_GPS) snprintf(buf, sizeof buf, "%s  %s", unit, _gps ? "GPS" : "OBD");
        else strlcpy(buf, unit, sizeof buf);
        g.text(buf, 82, 104, F_SMALL, col::DIM, top_center);
        switch (s_perf.state()) {
            case PerfTimer::WAIT_STOP:
                g.text("STOP THE CAR", 82, 150, F_MED, col::AMBER, middle_center);
                g.text("to arm the timer", 82, 172, F_SMALL, col::DIM, middle_center);
                break;
            case PerfTimer::READY:
                g.text("READY", 82, 146, F_BIG, uiBlink(800) ? col::GREEN : col::GREEN_D, middle_center);
                g.text("launch when you like", 82, 176, F_SMALL, col::DIM, middle_center);
                break;
            case PerfTimer::RUNNING:
                snprintf(buf, sizeof buf, "%.2f", s_perf.elapsed(perfNow()));
                g.text(buf, 82, 150, F_BIG, col::TEXT, middle_center);
                snprintf(buf, sizeof buf, "%.0f m", s_perf.distance());
                g.text(buf, 82, 178, F_SMALL, col::DIM, middle_center);
                break;
            case PerfTimer::DONE: {
                g.text("DONE", 82, 146, F_BIG, col::ACCENT, middle_center);
                const DisplayUnits u = settingsUnits();
                snprintf(buf, sizeof buf, "peak %.0f %s", toDisplay(CH_SPEED, s_perf.peak(), u, nullptr, nullptr), unit);
                g.text(buf, 82, 176, F_SMALL, col::DIM, middle_center);
                break;
            }
        }
        g.text(HAS_KEYS ? "SELECT = re-arm" : "tap = re-arm", 82, 214, F_SMALL, col::FAINT, middle_center);

        for (int i = 0; i < PerfTimer::N; ++i) {
            int y = 22 + i * 54;
            g.fillRound(166, y, 150, 50, 6, col::PANEL);
            g.text(s_perf.name(i), 172, y + 3, F_SMALL, col::DIM);
            float r = s_perf.result(i), b = s_perf.best(i);
            if (!isnan(b)) {
                snprintf(buf, sizeof buf, "best %.2f", b);
                g.text(buf, 310, y + 3, F_SMALL, col::FAINT, top_right);
            }
            if (!isnan(r)) {
                snprintf(buf, sizeof buf, "%.2f s", r);
                g.text(buf, 172, y + 22, F_MED2, (!isnan(b) && r <= b) ? col::GREEN : col::TEXT);
                if (i == 3 && !isnan(s_perf.trapSpeed())) {
                    const DisplayUnits u = settingsUnits();
                    snprintf(buf, sizeof buf, "@%.0f", toDisplay(CH_SPEED, s_perf.trapSpeed(), u, nullptr, nullptr));
                    g.text(buf, 310, y + 28, F_SMALL, col::DIM, top_right);
                }
            } else {
                g.text("-", 172, y + 22, F_MED2, col::FAINT);
            }
        }
    }

    bool onTouch(const TouchEvt& e) override {
        if (e.kind == TouchEvt::TAP) { restart(); return true; }
        if (e.kind == TouchEvt::LONG && e.x > 160) {         // long-press the table: clear bests
            for (int i = 0; i < PerfTimer::N; ++i) s_perf.setBest(i, NAN);
            bestsClearAll();
            return true;
        }
        return false;
    }
    void onButtonLong() override { restart(); }
};

// ── Codes: read / clear DTCs ─────────────────────────────────────────────
class DtcPage : public Page {
    DtcReport _rep;
    uint32_t  _clearArmed = 0;
    uint32_t  _busySince = 0;
    bool      _autoRead = false;

    // A request the OBD side never answers must not lock the page forever.
    bool busy() const { return _rep.busy && (uiNow() - _busySince) < 30000; }

public:
    const char* title() override { return "Codes"; }
    ChannelMask wanted() override { return 0; }
    uint8_t overlay() override { return 0; }
    // SELECT: read. ACTION: clear (press twice).
    bool onKey(Key k) override {
        if (busy()) return k == KEY_SELECT || k == KEY_ACTION;
        if (k == KEY_SELECT) { obdReadDtcs(); _clearArmed = 0; return true; }
        if (k == KEY_ACTION) {
            if (_clearArmed) { _clearArmed = 0; obdClearDtcs(); }
            else _clearArmed = uiNow() ? uiNow() : 1;
            return true;
        }
        return false;
    }
    void enter() override {
        if (!_autoRead && obdStatus().state == OBD_RUNNING) { _autoRead = true; obdReadDtcs(); }
    }
    bool animating() override { return busy() || _clearArmed; }
    void update(uint32_t now) override {
        bool was = _rep.busy;
        obdDtcReport(_rep);
        if (_rep.busy && !was) _busySince = now;
        if (_clearArmed && now - _clearArmed > 4000) _clearArmed = 0;
    }

    void draw(Gc& g) override {
        const ObdStatus& st = uiStatus();
        bool milKnown = _rep.milKnown || st.milKnown;
        bool milOn = st.milKnown ? st.milOn : _rep.milOn;    // the live status is refreshed every 10 s
        g.fillCircle(16, 31, 8, !milKnown ? col::FAINT : milOn ? col::AMBER : col::GREEN_D);
        g.text(!milKnown ? "MIL unknown" : milOn ? "Check engine ON" : "Check engine off", 30, 23, F_MED,
               milOn ? col::AMBER : col::TEXT);
        const char* msg = busy() ? "Working..." : (_rep.seq ? _rep.message : (HAS_KEYS ? "SELECT reads the codes" : "Tap READ to read the codes"));
        g.text(msg, 8, 44, F_SMALL, col::DIM);

        g.fillRound(4, 62, 312, 130, 6, col::PANEL);
        const int perCol = 4;
        int shown = 0;
        for (int i = 0; i < _rep.count && shown < 2 * perCol; ++i, ++shown) {
            int x = 14 + (shown / perCol) * 154, y = 68 + (shown % perCol) * 26;
            const Dtc& d = _rep.codes[i];
            const bool main = d.kind == 0x03 || d.kind == DTC_SSM_CURRENT;
            g.text(d.code, x, y, F_MED2, main ? col::TEXT : col::AMBER);
            const char* tag = d.kind == 0x03 ? "stored" : d.kind == 0x07 ? "pending" :
                              d.kind == DTC_SSM_CURRENT ? "current" : d.kind == DTC_SSM_MEMORIZED ? "memory" : "perm.";
            g.text(tag, x + (strlen(d.code) > 5 ? 100 : 82), y + 6, F_SMALL, col::DIM);   // "SU5-11" is wider
        }
        if (_rep.count > shown) {
            char more[40]; snprintf(more, sizeof more, "+%d more - see the web page", _rep.count - shown);
            g.text(more, 160, 172, F_SMALL, col::DIM, top_center);
        }
        if (_rep.seq && _rep.count == 0 && !busy() && _rep.ok)
            g.text("No trouble codes", 160, 127, F_MED2, col::GREEN, middle_center);

        g.fillRound(4, 196, 152, 40, 8, col::PANEL2);
        g.text(HAS_KEYS ? "READ (SEL)" : "READ", 80, 216, F_MED2, col::ACCENT, middle_center);
        bool armed = _clearArmed != 0;
        g.fillRound(164, 196, 152, 40, 8, armed ? col::RED : col::PANEL2);
        g.text(armed ? "AGAIN TO CLEAR" : (HAS_KEYS ? "CLEAR (" HINT_ACTION ")" : "CLEAR"), 240, 216,
               (armed || HAS_BUTTONS2) ? F_MED : F_MED2,
               armed ? col::TEXT : col::RED, middle_center);
    }

    bool onTouch(const TouchEvt& e) override {
        if (e.kind != TouchEvt::TAP || busy()) return false;
        if (inRect(e, 4, 192, 152, 48)) { obdReadDtcs(); _clearArmed = 0; return true; }
        if (inRect(e, 164, 192, 152, 48)) {
            if (_clearArmed) { _clearArmed = 0; obdClearDtcs(); }
            else _clearArmed = uiNow() ? uiNow() : 1;
            return true;
        }
        return false;
    }
    void onButtonLong() override { if (!busy()) obdReadDtcs(); }
};

Page* makeDashPage()  { return new DashPage(); }
Page* makeGridPage()  { return new GridPage(); }
Page* makeGraphPage() { return new GraphPage(); }
Page* makePerfPage()  { return new PerfPage(); }
Page* makeDtcPage()   { return new DtcPage(); }
