/*
 * Settings.h — persistent configuration (NVS) + a key/value schema
 * ---------------------------------------------------------------------------
 * The same field table drives the on-device Settings page, the web settings
 * form and the serial console ("set <key> <value>"), so a new option only has
 * to be added in one place (kFields in Settings.cpp).
 * ---------------------------------------------------------------------------
 */
#pragma once
#include <Arduino.h>
#include "Pids.h"

enum LinkType : uint8_t { LINK_WIFI = 0, LINK_BT = 1, LINK_DEMO = 2, LINK_SSM = 3 };
enum PanelType : uint8_t { PANEL_ILI9341 = 0, PANEL_ST7789 = 1 };

static const int GRID_SLOTS = 6;
static const int MAIN_SLOTS = 3;

struct Settings {
    uint16_t version;
    // link
    uint8_t  link;
    char     wifiSsid[33];
    char     wifiPass[65];
    char     host[40];
    uint16_t port;
    char     btName[32];
    char     btAddr[18];
    char     btPin[8];
    uint8_t  protocol;      // ATSP value, 0 = auto
    uint8_t  fastPoll;      // multi-PID + response-count on CAN
    // display
    uint8_t  units;         // UnitSystem
    uint8_t  pressUnit;     // PressUnit
    uint8_t  brightness;    // 5..100 %
    uint8_t  flip;          // rotate 180 degrees
    uint8_t  panel;         // PanelType
    uint8_t  invert;        // colour inversion (ST7789 panels usually need it)
    uint8_t  touch;         // touch panel present
    // gauge
    uint16_t rpmMax;
    uint16_t redline;
    uint16_t shiftRpm;
    int16_t  coolantWarn;   // C
    int16_t  oilWarn;       // C
    uint16_t voltLow;       // tenths of a volt
    uint16_t voltHigh;
    uint8_t  buzzer;
    // layout
    uint8_t  mainSlots[MAIN_SLOTS];
    uint8_t  gridSlots[GRID_SLOTS];
    uint8_t  graphCh;
    uint8_t  startPage;
    // network
    uint8_t  apEnabled;
    char     apPass[33];
    // touch calibration (8 raw values from LovyanGFX)
    uint8_t  touchCalValid;
    uint16_t touchCal[8];
    // GPS (boards with a receiver)
    uint8_t  speedSrc;      // SpeedSource
    uint8_t  gpsFast;       // configure the u-blox for 5 Hz RMC+GGA
    // Subaru SSM (added in settings version 5; older blobs are migrated)
    uint8_t  ssmProto;      // SsmSelect: auto / SSM2 / SSM1
    char     ssm1Map[128];  // "rpm:1338:25,speed:1336:2,..." (see README)
};

enum SpeedSource : uint8_t { SPEED_AUTO = 0, SPEED_OBD = 1, SPEED_GPS = 2 };

extern Settings gSettings;

void settingsDefaults(Settings& s);
void settingsLoad();
void settingsSave();
void settingsSaveLater();        // coalesce rapid changes (tile cycling etc.)
void settingsTick();             // call from loop(); performs a pending save
DisplayUnits settingsUnits();
// Apply what a changed field affects (relink, brightness, reboot flag...).
void settingsApplyEffect(uint8_t effect);
bool settingsRebootPending();
void settingsRequestReboot();
// Link type straight from NVS (usable before settingsLoad, e.g. at core init).
uint8_t settingsPeekLink();

// Perf-timer best results (stored separately so a settings reset keeps them).
void bestsLoad(float* bests, int n);
void bestsSave(const float* bests, int n);
void bestsClearAll();

// ── Schema ───────────────────────────────────────────────────────────────
enum FieldType : uint8_t { F_STR, F_U8, F_U16, F_I16, F_BOOL, F_ENUM, F_CHANNEL, F_VOLT10 };

// Effect of changing a field (so callers know what to restart).
enum FieldEffect : uint8_t { FX_NONE = 0, FX_LINK = 1, FX_DISPLAY = 2, FX_REBOOT = 4, FX_UNITS = 8 };

struct Field {
    const char* key;
    const char* label;
    const char* group;
    FieldType   type;
    size_t      offset;
    uint16_t    size;       // string capacity
    int32_t     min, max, step;
    const char* options;    // F_ENUM: "WiFi|Bluetooth|Demo"
    uint8_t     effect;
    bool        secret;     // hide value in console/web listing
};

int          fieldCount();
const Field& fieldAt(int i);
const Field* fieldFind(const char* key);
String       fieldGet(const Field& f);                       // value as text
bool         fieldSet(const Field& f, const String& value);  // parse + range-check
String       fieldDisplay(const Field& f);                   // pretty (enum names...)
void         fieldStep(const Field& f, int dir);             // +/- on the device
// Number of options for an enum field.
int          enumCount(const char* options);
String       enumName(const char* options, int idx);
