// PageSettings.cpp — scrolling settings list, value editor, Wi-Fi picker, info
#include "UiCore.h"
#include "Settings.h"
#include "Obd.h"
#include "Net.h"
#include "Perf.h"

namespace {

enum ItemKind : uint8_t { IT_HEADER, IT_FIELD, IT_ACTION, IT_INFO };
enum ActionId : uint8_t { A_WIFI_PICK, A_RECONNECT, A_CALIBRATE, A_RESET_MINMAX, A_RESET_BESTS, A_REBOOT, A_FACTORY };
enum InfoId   : uint8_t { I_FW, I_STATE, I_ELM, I_PROTO, I_WEB, I_HOTSPOT, I_HEAP };

struct Item {
    ItemKind     kind;
    uint8_t      id;
    const Field* f;
    const char*  label;
};

const int ROW = 28;
const int MAX_ITEMS = 80;
const int PICK_MAX = 7;

// Modal geometry
const int MX = 16, MY = 30, MW = 288, MH = 204;
const int BY = MY + MH - 58, BH = 48;

String fit(Gc& g, String s, const lgfx::IFont* font, int maxW) {
    if (maxW < 20) return "";
    if (g.textWidth(s.c_str(), font) <= maxW) return s;
    while (s.length() > 1 && g.textWidth((s + "..").c_str(), font) > maxW) s.remove(s.length() - 1);
    return s + "..";
}

class SettingsPage : public Page {
    Item _items[MAX_ITEMS];
    int  _n = 0;
    int  _scroll = 0;
    const Field* _edit = nullptr;     // value editor open
    String _editOrig;                 // value when the editor opened
    int  _pick = 0;                   // 0 none, 1 scanning, 2 list, 3 failed
    String _ssid[PICK_MAX];
    bool _open[PICK_MAX];
    int  _rssi[PICK_MAX];
    int  _pickN = 0;
    int  _pickSel = 0;                // encoder selection in the picker
    int  _sel = -1;                   // encoder-selected row (-1: none yet)
    String _hint;
    uint32_t _hintUntil = 0;
    uint32_t _factoryArmed = 0;
    ObdStatus _st;

    void add(ItemKind k, uint8_t id, const Field* f, const char* label) {
        if (_n < MAX_ITEMS) _items[_n++] = Item{k, id, f, label};
    }

    void build() {
        const char* group = "";
        for (int i = 0; i < fieldCount(); ++i) {
            const Field& f = fieldAt(i);
            if (strcmp(group, f.group) != 0) { group = f.group; add(IT_HEADER, 0, nullptr, f.group); }
            if (!strcmp(f.key, "wifi_ssid")) { add(IT_ACTION, A_WIFI_PICK, nullptr, "Wi-Fi network"); continue; }
            if (!strncmp(f.key, "grid", 4)) continue;          // set by tapping the tiles
            add(IT_FIELD, 0, &f, f.label);
            if (!strcmp(f.key, "fast_poll")) add(IT_ACTION, A_RECONNECT, nullptr, "Reconnect now");
            if (!strcmp(f.key, "touch"))     add(IT_ACTION, A_CALIBRATE, nullptr, "Calibrate touch");
        }
        add(IT_HEADER, 0, nullptr, "Tools");
        add(IT_ACTION, A_RESET_MINMAX, nullptr, "Reset min/max");
        add(IT_ACTION, A_RESET_BESTS, nullptr, "Reset perf bests");
        add(IT_ACTION, A_REBOOT, nullptr, "Reboot");
        add(IT_ACTION, A_FACTORY, nullptr, "Factory reset");
        add(IT_HEADER, 0, nullptr, "Info");
        add(IT_INFO, I_FW, nullptr, "Firmware");
        add(IT_INFO, I_STATE, nullptr, "Status");
        add(IT_INFO, I_ELM, nullptr, "Adapter");
        add(IT_INFO, I_PROTO, nullptr, "Protocol");
        add(IT_INFO, I_WEB, nullptr, "Web settings");
        add(IT_INFO, I_HOTSPOT, nullptr, "Hotspot");
        add(IT_INFO, I_HEAP, nullptr, "Free memory");
    }

    void hint(const String& s) { _hint = s; _hintUntil = uiNow() + 3500; }

    String webUrl() {
        String ip = netStaIp();
        if (!ip.length()) ip = netApIp();
        return ip.length() ? String("http://" + ip) : String("(no network)");
    }

    String valueOf(const Item& it) {
        switch (it.kind) {
            case IT_FIELD: return fieldDisplay(*it.f);
            case IT_ACTION:
                if (it.id == A_WIFI_PICK) return gSettings.wifiSsid[0] ? String(gSettings.wifiSsid) : String("(none)");
                if (it.id == A_REBOOT && settingsRebootPending()) return "needed";
                if (it.id == A_FACTORY && _factoryArmed) return HAS_KEYS ? "again!" : "tap again!";
                return ">";
            case IT_INFO:
                switch (it.id) {
                    case I_FW:      return String("v" FW_VERSION " ") + BOARD_NAME;
                    case I_STATE:   return String(obdStateName(_st.state)) + (_st.error[0] ? String(String(": ") + _st.error) : String());
                    case I_ELM:     return _st.elm[0] ? String(_st.elm) : String("-");
                    case I_PROTO:   return _st.protocol[0] ? String(String(_st.protocol) + (_st.multiPid ? " (fast)" : "")) : String("-");
                    case I_WEB:     return webUrl();
                    case I_HOTSPOT: return netApOn() ? netApSsid() : String("off");
                    case I_HEAP:    return String(ESP.getFreeHeap() / 1024) + " KB";
                }
                return "";
            default: return "";
        }
    }

    int maxScroll() const {
        int total = _n * ROW, view = SCR_H - STATUS_H;
        return total > view ? total - view : 0;
    }

    void runAction(uint8_t id) {
        switch (id) {
            case A_WIFI_PICK:
                _pick = 1; _pickN = 0; _pickSel = 0;
                netScanStart();
                break;
            case A_RECONNECT:
                obdRelink(); hint("Reconnecting...");
                break;
            case A_CALIBRATE:
                uiCalibrateTouch();
                break;
            case A_RESET_MINMAX:
                gLive.resetMinMax(); hint("Min/max cleared");
                break;
            case A_RESET_BESTS: {
                bestsClearAll();                  // both metric and imperial
                perfUnitsChanged();
                hint("Perf bests cleared");
                break;
            }
            case A_REBOOT:
                uiReboot();
                break;
            case A_FACTORY:
                if (_factoryArmed) {
                    settingsDefaults(gSettings);
                    settingsSave();
                    uiReboot();
                } else {
                    _factoryArmed = uiNow() ? uiNow() : 1;
                }
                break;
        }
    }

    void openEditor(const Field& f) {
        _edit = &f;
        _editOrig = fieldGet(f);
    }

    void closeEditor() {
        if (!_edit) return;
        const Field* f = _edit;
        _edit = nullptr;
        if (fieldGet(*f) == _editOrig) return;            // nothing changed: no relink, no flash write
        settingsSave();
        settingsApplyEffect(f->effect);
        if (settingsRebootPending()) hint("Reboot to apply (Tools > Reboot)");
    }

    void drawModalFrame(Gc& g, const char* title) {
        g.fillRound(MX, MY, MW, MH, 10, col::PANEL2);
        g.drawRound(MX, MY, MW, MH, 10, col::ACCENT);
        g.text(title, MX + MW / 2, MY + 10, F_MED, col::TEXT, top_center);
    }

    void drawEditor(Gc& g) {
        drawModalFrame(g, _edit->label);
        String v = fieldDisplay(*_edit);
        const lgfx::IFont* f = g.textWidth(v.c_str(), F_BIG) < MW - 20 ? F_BIG : F_MED;
        g.text(fit(g, v, f, MW - 20).c_str(), MX + MW / 2, MY + 80, f, col::ACCENT, middle_center);
        g.text(HAS_KEYS ? HINT_EDIT : "hold +/- for big steps",
               MX + MW / 2, MY + 112, F_SMALL, col::FAINT, top_center);
        const int bw = 80;
        g.fillRound(MX + 10, BY, bw, BH, 8, col::PANEL);
        g.text("-", MX + 10 + bw / 2, BY + BH / 2, F_BIG, col::TEXT, middle_center);
        g.fillRound(MX + MW / 2 - bw / 2, BY, bw, BH, 8, col::ACCENT_D);
        g.text("OK", MX + MW / 2, BY + BH / 2, F_MED2, col::ACCENT, middle_center);
        g.fillRound(MX + MW - 10 - bw, BY, bw, BH, 8, col::PANEL);
        g.text("+", MX + MW - 10 - bw / 2, BY + BH / 2, F_BIG, col::TEXT, middle_center);
    }

    void choosePick(int i) {
        if (i < 0 || i >= _pickN) return;
        strlcpy(gSettings.wifiSsid, _ssid[i].c_str(), sizeof gSettings.wifiSsid);
        // A password left over from another network makes the Wi-Fi stack
        // insist on WPA2 and skip an open adapter AP.
        if (_open[i]) gSettings.wifiPass[0] = 0;
        if (!_open[i] && !gSettings.wifiPass[0]) hint("Secured: set the password on the web page");
        else hint("Saved - connecting");
        settingsSave();
        settingsApplyEffect(FX_LINK);
    }

    // Tap or SELECT on a row.
    bool activate(int idx) {
        if (idx < 0 || idx >= _n) return false;
        const Item& it = _items[idx];
        if (it.kind == IT_ACTION) { runAction(it.id); return true; }
        if (it.kind == IT_INFO) {
            if (it.id == I_WEB || it.id == I_HOTSPOT)
                hint(netApOn() ? String(String("Hotspot pass: ") + gSettings.apPass) : webUrl());
            return true;
        }
        if (it.kind != IT_FIELD) return false;
        const Field& f = *it.f;
        if (f.type == F_BOOL) {
            fieldStep(f, 1);
            settingsSave();
            settingsApplyEffect(f.effect);
            if (f.effect & FX_REBOOT) hint("Reboot to apply (Tools > Reboot)");
            return true;
        }
        if (f.type == F_STR || (f.type == F_U16 && f.max >= 65535)) {
            hint("Edit on the web page: " + webUrl());
            return true;
        }
        openEditor(f);
        return true;
    }

    bool selectable(int i) const { return i >= 0 && i < _n && _items[i].kind != IT_HEADER; }

    void moveSel(int dir) {
        int i = _sel < 0 ? (dir > 0 ? -1 : _n) : _sel;
        do { i += dir; } while (i >= 0 && i < _n && !selectable(i));
        if (i < 0 || i >= _n) return;
        _sel = i;
        // keep it on screen (and its group header when scrolling up)
        int top = _sel * ROW, view = SCR_H - STATUS_H;
        if (top - ROW < _scroll) _scroll = top - ROW;
        if (top + ROW > _scroll + view) _scroll = top + ROW - view;
        if (_scroll < 0) _scroll = 0;
        if (_scroll > maxScroll()) _scroll = maxScroll();
    }

    int firstSelectable() const { for (int i = 0; i < _n; ++i) if (selectable(i)) return i; return -1; }

    void drawPicker(Gc& g) {
        drawModalFrame(g, "Adapter Wi-Fi network");
        if (_pick == 1) { g.text("Scanning...", MX + MW / 2, MY + 90, F_MED, col::DIM, middle_center); }
        else if (_pick == 3 || _pickN == 0) { g.text("Nothing found", MX + MW / 2, MY + 90, F_MED, col::DIM, middle_center); }
        else {
            for (int i = 0; i < _pickN; ++i) {
                int y = MY + 34 + i * 20;
                bool cur = _ssid[i] == gSettings.wifiSsid;
                if (HAS_KEYS && i == _pickSel) g.fillRect(MX + 4, y - 3, MW - 8, 20, col::PANEL);
                g.text(fit(g, _ssid[i], F_SMALL, MW - 90).c_str(), MX + 10, y, F_SMALL, cur ? col::ACCENT : col::TEXT);
                char r[16]; snprintf(r, sizeof r, "%s%d", _open[i] ? "" : "lock ", _rssi[i]);
                g.text(r, MX + MW - 10, y, F_SMALL, col::DIM, top_right);
            }
        }
        g.text(HAS_KEYS ? HINT_PICK : "tap a network, or here to cancel",
               MX + MW / 2, MY + MH - 18, F_SMALL, col::FAINT, top_center);
    }

public:
    SettingsPage() { build(); }
    const char* title() override { return "Settings"; }
    ChannelMask wanted() override { return 0; }
    bool capturesVerticalDrag() override { return !_edit && !_pick; }
    bool modal() override { return _edit || _pick; }
    bool onBack() override {                     // BOOT short press closes a dialog
        if (_edit) { closeEditor(); return true; }
        if (_pick) { netScanCancel(); _pick = 0; return true; }
        return false;
    }
    bool animating() override { return _pick == 1 || (_hintUntil && uiNow() < _hintUntil); }
    uint8_t overlay() override { return 0; }

    // Encoder: turn = move the highlight (or change the value in the editor),
    // SELECT = open/run, BACK = close a dialog. Turning back past the first row
    // goes to the previous page.
    bool onKey(Key k) override {
        if (_pick) {
            if (k == KEY_CW && _pickSel < _pickN - 1) ++_pickSel;
            else if (k == KEY_CCW && _pickSel > 0) --_pickSel;
            else if (k == KEY_SELECT) {
                if (_pick == 2) choosePick(_pickSel);
                if (_pick == 1) netScanCancel();
                _pick = 0;
            } else if (k == KEY_BACK) { if (_pick == 1) netScanCancel(); _pick = 0; }
            return true;
        }
        if (_edit) {
            if (k == KEY_CW || k == KEY_CCW) {
                fieldStep(*_edit, k == KEY_CW ? 1 : -1);
                if (_edit->effect & FX_DISPLAY) settingsApplyEffect(FX_DISPLAY);
            } else if (k == KEY_SELECT || k == KEY_BACK) closeEditor();
            return true;
        }
        switch (k) {
            case KEY_CW:  moveSel(1); return true;
            case KEY_CCW:
                if (_sel < 0 || _sel == firstSelectable()) return false;   // -> previous page
                moveSel(-1); return true;
            case KEY_SELECT:
                if (_sel < 0) { moveSel(1); return true; }
                activate(_sel);
                return true;
            default: return false;
        }
    }
    void enter() override { closeEditor(); if (_pick) netScanCancel(); _pick = 0; }

    void update(uint32_t now) override {
        _st = obdStatus();
        if (_factoryArmed && now - _factoryArmed > 4000) _factoryArmed = 0;
        if (_hintUntil && now >= _hintUntil) { _hintUntil = 0; _hint = ""; }
        if (_pick == 1) {
            int r = netScanResult();
            if (r == -2) _pick = 3;
            else if (r >= 0) {
                _pickN = 0;
                for (int i = 0; i < r && _pickN < PICK_MAX; ++i) {
                    String s = netScanSsid(i);
                    if (!s.length()) continue;
                    bool dup = false;
                    for (int k = 0; k < _pickN; ++k) if (_ssid[k] == s) dup = true;
                    if (dup) continue;
                    _ssid[_pickN] = s; _open[_pickN] = netScanOpen(i); _rssi[_pickN] = netScanRssi(i);
                    ++_pickN;
                }
                _pick = 2;
            }
        }
    }

    void draw(Gc& g) override {
        const int y0 = STATUS_H - _scroll;
        for (int i = 0; i < _n; ++i) {
            int y = y0 + i * ROW;
            if (y + ROW <= STATUS_H || y >= SCR_H || !g.vis(y, ROW)) continue;
            const Item& it = _items[i];
            if (it.kind == IT_HEADER) {
                g.fillRect(0, y, SCR_W, ROW, col::PANEL);
                g.text(it.label, 8, y + 7, F_MED, col::ACCENT);
                continue;
            }
            if (i == _sel) g.fillRect(0, y, SCR_W, ROW - 1, col::PANEL2);
            g.hline(8, y + ROW - 1, SCR_W - 16, col::PANEL2);
            g.text(it.label, 8, y + 6, F_SMALL, it.kind == IT_INFO ? col::DIM : col::TEXT);
            int lw = g.textWidth(it.label, F_SMALL);
            uint16_t vc = col::ACCENT;
            if (it.kind == IT_INFO) vc = col::TEXT;
            if (it.kind == IT_ACTION && it.id == A_REBOOT && settingsRebootPending()) vc = col::AMBER;
            if (it.kind == IT_ACTION && it.id == A_FACTORY) vc = _factoryArmed ? col::RED : col::DIM;
            String v = fit(g, valueOf(it), F_SMALL, SCR_W - 20 - lw - 16);
            g.text(v.c_str(), SCR_W - 12, y + 6, F_SMALL, vc, top_right);
        }
        int ms = maxScroll();
        if (ms > 0) {
            int view = SCR_H - STATUS_H;
            int bh = view * view / (_n * ROW);
            int by = STATUS_H + (view - bh) * _scroll / ms;
            g.fillRect(SCR_W - 3, by, 2, bh, col::LINE);
        }
        if (_edit) drawEditor(g);
        if (_pick) drawPicker(g);
        if (_hintUntil && _hint.length()) {
            g.fillRound(10, SCR_H - 30, SCR_W - 20, 26, 6, col::ACCENT_D);
            g.text(_hint.c_str(), SCR_W / 2, SCR_H - 25, F_SMALL, col::TEXT, top_center);
        }
    }

    bool onTouch(const TouchEvt& e) override {
        if (_pick) {
            if (e.kind != TouchEvt::TAP) return false;
            if (_pick == 2) {
                for (int i = 0; i < _pickN; ++i) {
                    int y = MY + 31 + i * 20;                 // rows are drawn at MY + 34 + i * 20
                    if (e.y >= y && e.y < y + 20 && e.x >= MX && e.x < MX + MW) { choosePick(i); break; }
                }
            }
            if (_pick == 1) netScanCancel();
            _pick = 0;
            return true;
        }
        if (_edit) {
            if (e.kind != TouchEvt::TAP && e.kind != TouchEvt::LONG) return false;
            const int bw = 80;
            int mult = e.kind == TouchEvt::LONG ? 10 : 1;
            bool numeric = _edit->type == F_U8 || _edit->type == F_U16 || _edit->type == F_I16 || _edit->type == F_VOLT10;
            if (!numeric) mult = 1;
            if (e.y >= BY && e.y < BY + BH) {
                if (e.x >= MX + 10 && e.x < MX + 10 + bw)            { for (int k = 0; k < mult; ++k) fieldStep(*_edit, -1); }
                else if (e.x >= MX + MW - 10 - bw && e.x < MX + MW - 10) { for (int k = 0; k < mult; ++k) fieldStep(*_edit, +1); }
                else closeEditor();
                if (_edit && (_edit->effect & FX_DISPLAY)) settingsApplyEffect(FX_DISPLAY);   // live preview
                return true;
            }
            if (e.x < MX || e.x >= MX + MW || e.y < MY || e.y >= MY + MH) closeEditor();
            return true;
        }
        if (e.kind == TouchEvt::DRAG) {
            _scroll -= e.dy;
            if (_scroll < 0) _scroll = 0;
            int ms = maxScroll();
            if (_scroll > ms) _scroll = ms;
            return true;
        }
        if (e.kind != TouchEvt::TAP || e.y < STATUS_H) return false;
        int idx = (e.y - STATUS_H + _scroll) / ROW;
        return activate(idx);
    }

    // Hold BOOT on this page: re-run touch calibration (works without touch).
    // Boards without touch (the encoder / two-button builds send ACTION here)
    // have nothing to calibrate, so leave the list alone.
    void onButtonLong() override {
        if (!HAS_TOUCH) return;
        if (_edit) closeEditor();
        if (_pick) netScanCancel();
        _pick = 0;
        _scroll = 0;
        uiCalibrateTouch();
    }
};

} // namespace

Page* makeSettingsPage() { return new SettingsPage(); }
