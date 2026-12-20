#include "Settings.h"
#include "Config.h"
#ifndef LCD_PANEL_ST7796
  #define LCD_PANEL_ST7796 0
#endif
#include <Preferences.h>
#include <stddef.h>

Settings gSettings;
static uint8_t s_bootLink = LINK_WIFI;     // link type this boot (Bluetooth needs a reboot)

static const uint16_t SETTINGS_VERSION = 5;
// Version 4 is version 5 without the trailing SSM fields: load it and keep the rest.
static const size_t V4_SIZE = (offsetof(Settings, ssmProto) + alignof(Settings) - 1) & ~(alignof(Settings) - 1);

#if HAS_SSM
static const uint8_t LINK_LAST = LINK_SSM;
#else
static const uint8_t LINK_LAST = LINK_DEMO;
#endif
static const char* NVS_NS = "obdgauge";

void settingsDefaults(Settings& s) {
    memset(&s, 0, sizeof(s));
    s.version = SETTINGS_VERSION;
    s.link = LINK_WIFI;
    strlcpy(s.wifiSsid, "WiFi_OBDII", sizeof s.wifiSsid);
    strlcpy(s.host, "192.168.0.10", sizeof s.host);
    s.port = 35000;
    strlcpy(s.btName, "OBDII", sizeof s.btName);
    strlcpy(s.btPin, "1234", sizeof s.btPin);
    s.protocol = 0;
    s.fastPoll = 1;
    s.units = UNITS_METRIC;
    s.pressUnit = PRESS_BAR;
    s.brightness = 85;
    s.flip = 0;
    s.panel = PANEL_ILI9341;
    s.invert = 0;
    s.touch = 1;
    s.rpmMax = 8000;
    s.redline = 6500;
    s.shiftRpm = 6200;
    s.coolantWarn = 105;
    s.oilWarn = 130;
    s.voltLow = 118;
    s.voltHigh = 152;
    s.buzzer = 1;
    s.mainSlots[0] = CH_COOLANT; s.mainSlots[1] = CH_BOOST; s.mainSlots[2] = CH_BATTERY;
    const uint8_t grid[GRID_SLOTS] = {CH_COOLANT, CH_IAT, CH_BOOST, CH_LTFT1, CH_TIMING, CH_BATTERY};
    memcpy(s.gridSlots, grid, sizeof grid);
    s.graphCh = CH_COOLANT;
    s.startPage = 0;
    s.apEnabled = 1;
    strlcpy(s.apPass, "obdgauge", sizeof s.apPass);
    s.touchCalValid = 0;
    s.speedSrc = SPEED_AUTO;
    s.gpsFast = 1;
    s.ssmProto = 0;
    s.ssm1Map[0] = 0;
#if !HAS_TOUCH
    s.touch = 0;
#endif
}

static void sanitize(Settings& s) {
    auto clampU8 = [](uint8_t& v, uint8_t lo, uint8_t hi) { if (v < lo) v = lo; if (v > hi) v = hi; };
    if (s.link > LINK_LAST) s.link = LINK_WIFI;
#if !HAS_BT_CLASSIC
    if (s.link == LINK_BT) s.link = LINK_WIFI;
#endif
    clampU8(s.brightness, 5, 100);
    if (s.units > UNITS_IMPERIAL) s.units = UNITS_METRIC;
    if (s.pressUnit > PRESS_KPA) s.pressUnit = PRESS_BAR;
    if (s.panel > PANEL_ST7789) s.panel = PANEL_ILI9341;
    if (s.protocol > 9) s.protocol = 0;
    if (s.startPage > 4) s.startPage = 0;
    if (s.port == 0) s.port = 35000;
    s.fastPoll = !!s.fastPoll; s.flip = !!s.flip; s.invert = !!s.invert; s.touch = !!s.touch;
    s.buzzer = !!s.buzzer; s.apEnabled = !!s.apEnabled;
    if (s.touchCalValid > 2) s.touchCalValid = 0;
    if (s.speedSrc > SPEED_GPS) s.speedSrc = SPEED_AUTO;
    s.gpsFast = !!s.gpsFast;
    if (s.ssmProto > 2) s.ssmProto = 0;
    s.ssm1Map[sizeof s.ssm1Map - 1] = 0;
#if !HAS_TOUCH
    s.touch = 0;
#endif
    if (s.coolantWarn < 60 || s.coolantWarn > 130) s.coolantWarn = 105;
    if (s.oilWarn < 0 || s.oilWarn > 160) s.oilWarn = 130;
    else if (s.oilWarn > 0 && s.oilWarn < 80) s.oilWarn = 80;     // 0 = alarm off
    if (s.voltLow < 100 || s.voltLow > 140) s.voltLow = 118;
    if (s.voltHigh < 140 || s.voltHigh > 170) s.voltHigh = 152;
    for (auto& c : s.mainSlots) if (c >= CH_COUNT) c = CH_COOLANT;
    for (auto& c : s.gridSlots) if (c >= CH_COUNT) c = CH_COOLANT;
    if (s.graphCh >= CH_COUNT) s.graphCh = CH_COOLANT;
    if (s.rpmMax < 3000 || s.rpmMax > 12000) s.rpmMax = 8000;
    if (s.redline > s.rpmMax) s.redline = s.rpmMax;
    s.wifiSsid[sizeof s.wifiSsid - 1] = 0;
    s.wifiPass[sizeof s.wifiPass - 1] = 0;
    s.host[sizeof s.host - 1] = 0;
    s.btName[sizeof s.btName - 1] = 0;
    s.btAddr[sizeof s.btAddr - 1] = 0;
    s.btPin[sizeof s.btPin - 1] = 0;
    s.apPass[sizeof s.apPass - 1] = 0;
    if (strlen(s.apPass) < 8) strlcpy(s.apPass, "obdgauge", sizeof s.apPass);  // WPA2 minimum
}

// Read the stored blob into out (which must hold defaults). Accepts the
// current version and migrates version 4.
static bool readStored(Preferences& p, Settings& out) {
    size_t n = p.getBytesLength("cfg");
    if (n == sizeof(Settings)) {
        static Settings tmp;
        if (p.getBytes("cfg", &tmp, sizeof tmp) != sizeof tmp || tmp.version != SETTINGS_VERSION) return false;
        out = tmp;
        return true;
    }
    if (n == V4_SIZE) {
        static Settings tmp;
        tmp = out;                                   // defaults for the new fields
        if (p.getBytes("cfg", &tmp, V4_SIZE) != V4_SIZE || tmp.version != 4) return false;
        tmp.version = SETTINGS_VERSION;
        tmp.ssmProto = out.ssmProto;                 // may have read a padding byte
        memcpy(tmp.ssm1Map, out.ssm1Map, sizeof tmp.ssm1Map);
        out = tmp;
        return true;
    }
    return false;
}

void settingsLoad() {
    settingsDefaults(gSettings);
    Preferences p;
    if (!p.begin(NVS_NS, true)) return;
    readStored(p, gSettings);
    p.end();
    sanitize(gSettings);
    s_bootLink = gSettings.link;
}

void settingsSave() {
    sanitize(gSettings);
    Preferences p;
    if (!p.begin(NVS_NS, false)) return;
    p.putBytes("cfg", &gSettings, sizeof gSettings);
    p.end();
}

static uint32_t s_saveAt = 0;
static bool s_rebootPending = false;

void settingsSaveLater() { s_saveAt = millis() + 2000; if (!s_saveAt) s_saveAt = 1; }

void settingsTick() {
    if (s_saveAt && (int32_t)(millis() - s_saveAt) >= 0) { s_saveAt = 0; settingsSave(); }
}

// Implemented by the UI / OBD modules.
extern void uiApplyDisplaySettings();
extern void uiUnitsChanged();
#include "Obd.h"

void settingsApplyEffect(uint8_t fx) {
    if (fx & FX_LINK) {
        // Bluetooth Classic is only brought up (or its memory released) at boot.
        if ((gSettings.link == LINK_BT) != (s_bootLink == LINK_BT)) s_rebootPending = true;
        obdRelink();
    }
    if (fx & FX_DISPLAY) uiApplyDisplaySettings();
    if (fx & FX_UNITS)   uiUnitsChanged();
    if (fx & FX_REBOOT)  s_rebootPending = true;
}

bool settingsRebootPending() { return s_rebootPending; }
void settingsRequestReboot() { s_rebootPending = true; }

uint8_t settingsPeekLink() {
    static Settings tmp;          // static: this can run on the small init stack
    uint8_t link = LINK_WIFI;
    Preferences p;
    if (!p.begin(NVS_NS, true)) return link;
    settingsDefaults(tmp);
    if (readStored(p, tmp) && tmp.link <= LINK_LAST) link = tmp.link;
    p.end();
    return link;
}

DisplayUnits settingsUnits() {
    return DisplayUnits{(UnitSystem)gSettings.units, (PressUnit)gSettings.pressUnit};
}

void bestsLoad(float* bests, int n) {
    for (int i = 0; i < n; ++i) bests[i] = NAN;
    Preferences p;
    if (!p.begin(NVS_NS, true)) return;
    char key[8];
    snprintf(key, sizeof key, "best%u", gSettings.units);
    if (p.getBytesLength(key) == sizeof(float) * n) p.getBytes(key, bests, sizeof(float) * n);
    p.end();
}

void bestsClearAll() {
    Preferences p;
    if (!p.begin(NVS_NS, false)) return;
    p.remove("best0");
    p.remove("best1");
    p.end();
}

void bestsSave(const float* bests, int n) {
    Preferences p;
    if (!p.begin(NVS_NS, false)) return;
    char key[8];
    snprintf(key, sizeof key, "best%u", gSettings.units);
    p.putBytes(key, bests, sizeof(float) * n);
    p.end();
}

// ── Schema table ─────────────────────────────────────────────────────────
#define OFF(m) offsetof(Settings, m)
#define SZ(m)  (uint16_t)sizeof(((Settings*)0)->m)

#if HAS_BT_CLASSIC
  #define LINK_OPT_BASE "Wi-Fi|Bluetooth|Demo"
#else
  #define LINK_OPT_BASE "Wi-Fi|-|Demo"
#endif
#if HAS_SSM
  #define LINK_OPTIONS LINK_OPT_BASE "|Subaru SSM"
#else
  #define LINK_OPTIONS LINK_OPT_BASE
#endif

static const Field kFields[] = {
  // key          label                  group      type       offset            size        min   max    step options                       effect      secret
  {"link",       "Adapter link",        "Adapter", F_ENUM,  OFF(link),        1,          0,    LINK_LAST, 1, LINK_OPTIONS,                  FX_LINK,    false},
  {"wifi_ssid",  "Wi-Fi SSID",          "Adapter", F_STR,   OFF(wifiSsid),    SZ(wifiSsid),0,   0,     0, nullptr,                       FX_LINK,    false},
  {"wifi_pass",  "Wi-Fi password",      "Adapter", F_STR,   OFF(wifiPass),    SZ(wifiPass),0,   0,     0, nullptr,                       FX_LINK,    true },
  {"host",       "Adapter IP",          "Adapter", F_STR,   OFF(host),        SZ(host),   0,    0,     0, nullptr,                       FX_LINK,    false},
  {"port",       "Adapter TCP port",    "Adapter", F_U16,   OFF(port),        2,          1,    65535, 1, nullptr,                       FX_LINK,    false},
#if HAS_BT_CLASSIC
  {"bt_name",    "BT adapter name",     "Adapter", F_STR,   OFF(btName),      SZ(btName), 0,    0,     0, nullptr,                       FX_LINK,    false},
  {"bt_addr",    "BT MAC (optional)",   "Adapter", F_STR,   OFF(btAddr),      SZ(btAddr), 0,    0,     0, nullptr,                       FX_LINK,    false},
  {"bt_pin",     "BT PIN",              "Adapter", F_STR,   OFF(btPin),       SZ(btPin),  0,    0,     0, nullptr,                       FX_LINK,    false},
#endif
  {"protocol",   "OBD protocol",        "Adapter", F_ENUM,  OFF(protocol),    1,          0,    9,     1, "Auto|J1850 PWM|J1850 VPW|ISO 9141-2|KWP 5-baud|KWP fast|CAN 11/500|CAN 29/500|CAN 11/250|CAN 29/250", FX_LINK, false},
  {"fast_poll",  "Fast polling (CAN)",  "Adapter", F_BOOL,  OFF(fastPoll),    1,          0,    1,     1, nullptr,                       FX_LINK,    false},
#if HAS_SSM
  {"ssm_proto",  "SSM protocol",        "Subaru SSM", F_ENUM, OFF(ssmProto),  1,          0,    2,     1, "Auto|SSM2 (K-line)|SSM1",     FX_LINK,    false},
  {"ssm1_map",   "SSM1 address map",    "Subaru SSM", F_STR, OFF(ssm1Map),    SZ(ssm1Map),0,    0,     0, nullptr,                       FX_LINK,    false},
#endif
  {"units",      "Units",               "Display", F_ENUM,  OFF(units),       1,          0,    1,     1, "Metric|Imperial",             FX_UNITS,   false},
  {"press_unit", "Pressure unit",       "Display", F_ENUM,  OFF(pressUnit),   1,          0,    2,     1, "bar|psi|kPa",                 FX_NONE,    false},
  {"brightness", "Brightness %",        "Display", F_U8,    OFF(brightness),  1,          5,    100,   5, nullptr,                       FX_DISPLAY, false},
  {"flip",       "Rotate 180",          "Display", F_BOOL,  OFF(flip),        1,          0,    1,     1, nullptr,                       FX_DISPLAY, false},
#if LCD_PANEL_ST7796
  {"panel",      "Panel colours",       "Display", F_ENUM,  OFF(panel),       1,          0,    1,     1, "Normal|Swap red/blue",        FX_REBOOT,  false},
#else
  {"panel",      "Panel driver",        "Display", F_ENUM,  OFF(panel),       1,          0,    1,     1, "ILI9341|ST7789",              FX_REBOOT,  false},
#endif
  {"invert",     "Invert colours",      "Display", F_BOOL,  OFF(invert),      1,          0,    1,     1, nullptr,                       FX_DISPLAY, false},
#if HAS_TOUCH
  {"touch",      "Touch panel",         "Display", F_BOOL,  OFF(touch),       1,          0,    1,     1, nullptr,                       FX_REBOOT,  false},
#endif
  {"rpm_max",    "Tacho max rpm",       "Gauge",   F_U16,   OFF(rpmMax),      2,          3000, 12000, 500, nullptr,                     FX_NONE,    false},
  {"redline",    "Redline rpm",         "Gauge",   F_U16,   OFF(redline),     2,          2000, 12000, 100, nullptr,                     FX_NONE,    false},
  {"shift_rpm",  "Shift light rpm",     "Gauge",   F_U16,   OFF(shiftRpm),    2,          1000, 12000, 100, nullptr,                     FX_NONE,    false},
  {"coolant_warn","Coolant alarm C",    "Gauge",   F_I16,   OFF(coolantWarn), 2,          60,   130,   1, nullptr,                       FX_NONE,    false},
  {"oil_warn",   "Oil alarm C (0=off)", "Gauge",   F_I16,   OFF(oilWarn),     2,          0,    160,   1, nullptr,                       FX_NONE,    false},
  {"volt_low",   "Low voltage alarm",   "Gauge",   F_VOLT10,OFF(voltLow),     2,          100,  140,   1, nullptr,                       FX_NONE,    false},
  {"volt_high",  "High voltage alarm",  "Gauge",   F_VOLT10,OFF(voltHigh),    2,          140,  170,   1, nullptr,                       FX_NONE,    false},
  {"buzzer",     "Buzzer",              "Gauge",   F_BOOL,  OFF(buzzer),      1,          0,    1,     1, nullptr,                       FX_NONE,    false},
  {"main1",      "Dash tile 1",         "Layout",  F_CHANNEL,OFF(mainSlots)+0,1,          0,    CH_COUNT-1, 1, nullptr,                FX_NONE,    false},
  {"main2",      "Dash tile 2",         "Layout",  F_CHANNEL,OFF(mainSlots)+1,1,          0,    CH_COUNT-1, 1, nullptr,                FX_NONE,    false},
  {"main3",      "Dash tile 3",         "Layout",  F_CHANNEL,OFF(mainSlots)+2,1,          0,    CH_COUNT-1, 1, nullptr,                FX_NONE,    false},
  {"grid1",      "Grid tile 1",         "Layout",  F_CHANNEL,OFF(gridSlots)+0,1,          0,    CH_COUNT-1, 1, nullptr,                FX_NONE,    false},
  {"grid2",      "Grid tile 2",         "Layout",  F_CHANNEL,OFF(gridSlots)+1,1,          0,    CH_COUNT-1, 1, nullptr,                FX_NONE,    false},
  {"grid3",      "Grid tile 3",         "Layout",  F_CHANNEL,OFF(gridSlots)+2,1,          0,    CH_COUNT-1, 1, nullptr,                FX_NONE,    false},
  {"grid4",      "Grid tile 4",         "Layout",  F_CHANNEL,OFF(gridSlots)+3,1,          0,    CH_COUNT-1, 1, nullptr,                FX_NONE,    false},
  {"grid5",      "Grid tile 5",         "Layout",  F_CHANNEL,OFF(gridSlots)+4,1,          0,    CH_COUNT-1, 1, nullptr,                FX_NONE,    false},
  {"grid6",      "Grid tile 6",         "Layout",  F_CHANNEL,OFF(gridSlots)+5,1,          0,    CH_COUNT-1, 1, nullptr,                FX_NONE,    false},
  {"graph",      "Graph channel",       "Layout",  F_CHANNEL,OFF(graphCh),    1,          0,    CH_COUNT-1, 1, nullptr,                FX_NONE,    false},
  {"start_page", "Start page",          "Layout",  F_ENUM,  OFF(startPage),   1,          0,    4,     1, "Dash|Grid|Graph|Perf|Codes",  FX_NONE,    false},
#if HAS_GPS
  {"speed_src",  "Speed source",        "GPS",     F_ENUM,  OFF(speedSrc),    1,          0,    2,     1, "Auto (GPS if fix)|OBD|GPS",   FX_NONE,    false},
  {"gps_fast",   "GPS 5 Hz mode",       "GPS",     F_BOOL,  OFF(gpsFast),     1,          0,    1,     1, nullptr,                       FX_REBOOT,  false},
#endif
  {"ap",         "Setup Wi-Fi hotspot", "Network", F_BOOL,  OFF(apEnabled),   1,          0,    1,     1, nullptr,                       FX_REBOOT,  false},
  {"ap_pass",    "Hotspot password",    "Network", F_STR,   OFF(apPass),      SZ(apPass), 8,    0,     0, nullptr,                       FX_REBOOT,  true },
};

int fieldCount() { return sizeof(kFields) / sizeof(kFields[0]); }
const Field& fieldAt(int i) { return kFields[i]; }

const Field* fieldFind(const char* key) {
    for (const Field& f : kFields) if (!strcmp(f.key, key)) return &f;
    return nullptr;
}

static uint8_t* ptr(const Field& f) { return (uint8_t*)&gSettings + f.offset; }

static int32_t getNum(const Field& f) {
    switch (f.type) {
        case F_U16: case F_VOLT10: return *(uint16_t*)ptr(f);
        case F_I16: return *(int16_t*)ptr(f);
        default:    return *ptr(f);
    }
}

static void setNum(const Field& f, int32_t v) {
    if (v < f.min) v = f.min;
    if (v > f.max) v = f.max;
    switch (f.type) {
        case F_U16: case F_VOLT10: *(uint16_t*)ptr(f) = (uint16_t)v; break;
        case F_I16: *(int16_t*)ptr(f) = (int16_t)v; break;
        default:    *ptr(f) = (uint8_t)v; break;
    }
}

int enumCount(const char* o) {
    if (!o) return 0;
    int n = 1;
    for (; *o; ++o) if (*o == '|') ++n;
    return n;
}

String enumName(const char* o, int idx) {
    if (!o) return String(idx);
    int i = 0;
    const char* s = o;
    while (*o) {
        if (*o == '|') { if (i == idx) return String(s).substring(0, o - s); ++i; s = o + 1; }
        ++o;
    }
    return i == idx ? String(s) : String(idx);
}

String fieldGet(const Field& f) {
    if (f.type == F_STR) return String((const char*)ptr(f));
    if (f.type == F_VOLT10) return String(getNum(f) / 10.0f, 1);
    return String(getNum(f));
}

String fieldDisplay(const Field& f) {
    switch (f.type) {
        case F_STR:     return f.secret ? String(*(const char*)ptr(f) ? "********" : "(none)")
                                        : String(*(const char*)ptr(f) ? (const char*)ptr(f) : "(none)");
        case F_BOOL:    return getNum(f) ? "On" : "Off";
        case F_ENUM:    return enumName(f.options, getNum(f));
        case F_CHANNEL: return kChannels[getNum(f)].name;
        case F_VOLT10:  return String(getNum(f) / 10.0f, 1) + " V";
        default:        return String(getNum(f));
    }
}

bool fieldSet(const Field& f, const String& raw) {
    if (f.type == F_STR) {                                 // strings are taken as typed (passwords!)
        if (raw.length() >= f.size) return false;
        if (raw.length() > 0 && (int32_t)raw.length() < f.min) return false;   // e.g. WPA2 needs 8+
        if (raw.length() == 0 && f.min > 0) return false;
        strlcpy((char*)ptr(f), raw.c_str(), f.size);
        return true;
    }
    String v = raw; v.trim();
    if (f.type == F_BOOL) {
        String l = v; l.toLowerCase();
        if (l == "1" || l == "on" || l == "true" || l == "yes")  { setNum(f, 1); return true; }
        if (l == "0" || l == "off" || l == "false" || l == "no") { setNum(f, 0); return true; }
        return false;
    }
    if (f.type == F_ENUM || f.type == F_CHANNEL) {
        // accept the index or the name
        int n = (f.type == F_ENUM) ? enumCount(f.options) : CH_COUNT;
        for (int i = 0; i < n; ++i) {
            String name = (f.type == F_ENUM) ? enumName(f.options, i) : String(kChannels[i].label);
            if (name == "-") continue;
            if (name.equalsIgnoreCase(v)) { setNum(f, i); return true; }
        }
    }
    if (v.length() == 0) return false;
    char* end = nullptr;
    if (f.type == F_VOLT10) {
        float x = strtof(v.c_str(), &end);
        if (end == v.c_str() || *end || !isfinite(x)) return false;
        long t = lroundf(x * 10);
        if (t < f.min || t > f.max) return false;
        setNum(f, t);
        return true;
    }
    long x = strtol(v.c_str(), &end, 10);
    if (end == v.c_str() || *end) return false;
    if (x < f.min || x > f.max) return false;
    if (f.type == F_ENUM && enumName(f.options, x) == "-") return false;
    setNum(f, x);
    return true;
}

void fieldStep(const Field& f, int dir) {
    if (f.type == F_STR) return;
    int32_t v = getNum(f);
    if (f.type == F_ENUM || f.type == F_CHANNEL || f.type == F_BOOL) {
        int n = (f.type == F_ENUM) ? enumCount(f.options) : (f.type == F_BOOL ? 2 : CH_COUNT);
        v = (v + dir + n) % n;
#if !HAS_BT_CLASSIC
        if (f.offset == OFF(link) && v == LINK_BT) v = (v + dir + n) % n;   // skip "-"
#endif
        setNum(f, v);
        return;
    }
    setNum(f, v + dir * f.step);
}
