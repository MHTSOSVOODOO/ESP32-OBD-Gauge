#include "Pids.h"
#include <math.h>

//                     pid   name                       label     unit       min    max   dec poll
const ChannelDef kChannels[CH_COUNT] = {
    /* CH_RPM        */ {0x0C, "Engine RPM",            "RPM",    U_RPM,       0,  8000, 0, POLL_FAST},
    /* CH_SPEED      */ {0x0D, "Vehicle speed",         "SPEED",  U_SPEED,     0,   240, 0, POLL_FAST},
    /* CH_COOLANT    */ {0x05, "Coolant temperature",   "COOLANT",U_TEMP,     40,   130, 0, POLL_SLOW},
    /* CH_IAT        */ {0x0F, "Intake air temp",       "IAT",    U_TEMP,    -20,    80, 0, POLL_SLOW},
    /* CH_MAP        */ {0x0B, "Manifold pressure",     "MAP",    U_KPA,       0,   250, 0, POLL_FAST},
    /* CH_BOOST      */ {0xFF, "Boost (MAP - baro)",    "BOOST",  U_BOOST,  -100,   150, 2, POLL_FAST},
    /* CH_THROTTLE   */ {0x11, "Throttle position",     "TPS",    U_PERCENT,   0,   100, 0, POLL_FAST},
    /* CH_LOAD       */ {0x04, "Engine load",           "LOAD",   U_PERCENT,   0,   100, 0, POLL_MED},
    /* CH_STFT1      */ {0x06, "Short fuel trim B1",    "STFT1",  U_PERCENT, -25,    25, 1, POLL_MED},
    /* CH_LTFT1      */ {0x07, "Long fuel trim B1",     "LTFT1",  U_PERCENT, -25,    25, 1, POLL_SLOW},
    /* CH_STFT2      */ {0x08, "Short fuel trim B2",    "STFT2",  U_PERCENT, -25,    25, 1, POLL_MED},
    /* CH_LTFT2      */ {0x09, "Long fuel trim B2",     "LTFT2",  U_PERCENT, -25,    25, 1, POLL_SLOW},
    /* CH_TIMING     */ {0x0E, "Ignition timing",       "TIMING", U_DEG,     -10,    50, 1, POLL_MED},
    /* CH_MAF        */ {0x10, "Mass air flow",         "MAF",    U_GPS,       0,   200, 1, POLL_FAST},
    /* CH_FUEL_LEVEL */ {0x2F, "Fuel level",            "FUEL",   U_PERCENT,   0,   100, 0, POLL_SLOW},
    /* CH_BARO       */ {0x33, "Barometric pressure",   "BARO",   U_KPA,      70,   110, 0, POLL_SLOW},
    /* CH_ECU_VOLT   */ {0x42, "ECU supply voltage",    "ECU V",  U_VOLT,     10,    16, 1, POLL_SLOW},
    /* CH_BATTERY    */ {0xFF, "Battery (adapter)",     "BATT",   U_VOLT,     10,    16, 1, POLL_SLOW},
    /* CH_OIL_TEMP   */ {0x5C, "Oil temperature",       "OIL",    U_TEMP,     40,   150, 0, POLL_SLOW},
    /* CH_AMBIENT    */ {0x46, "Ambient temperature",   "AMBIENT",U_TEMP,    -20,    50, 0, POLL_SLOW},
    /* CH_FUEL_RATE  */ {0x5E, "Fuel rate",             "FUEL/H", U_LPH,       0,    40, 1, POLL_MED},
    /* CH_ECONOMY    */ {0xFF, "Fuel economy",          "ECON",   U_L100,      0,    30, 1, POLL_MED},
    /* CH_PEDAL      */ {0x49, "Accelerator pedal",     "PEDAL",  U_PERCENT,   0,   100, 0, POLL_FAST},
    /* CH_LAMBDA     */ {0x44, "Commanded lambda",      "LAMBDA", U_LAMBDA,  0.7,   1.3, 2, POLL_MED},
    /* CH_RUNTIME    */ {0x1F, "Run time since start",  "RUN",    U_SEC,       0,  3600, 0, POLL_SLOW},
    /* CH_GPS_SPEED  */ {0xFF, "GPS speed",             "GPS SPD",U_SPEED,     0,   240, 0, POLL_FAST},
    /* CH_GPS_SATS   */ {0xFF, "GPS satellites",        "SATS",   U_NONE,      0,    12, 0, POLL_SLOW},
    /* CH_KNOCK      */ {0xFF, "Knock correction (SSM)","KNOCK",  U_DEG,     -10,     2, 1, POLL_FAST},
    /* CH_IPW        */ {0xFF, "Injector pulse (SSM)",  "IPW",    U_MS,        0,    20, 2, POLL_FAST},
    /* CH_LEARN_TIM. */ {0xFF, "Learned timing (SSM)",  "LRN TIM",U_DEG,     -10,    10, 1, POLL_SLOW},
    /* CH_WGDC       */ {0xFF, "Wastegate duty (SSM)",  "WGDC",   U_PERCENT,   0,   100, 0, POLL_FAST},
    /* CH_O2_FRONT   */ {0xFF, "Front O2 voltage (SSM)","O2 F",   U_VOLT,      0,   1.2, 2, POLL_MED},
    /* CH_O2_REAR    */ {0xFF, "Rear O2 voltage (SSM)", "O2 R",   U_VOLT,      0,   1.2, 2, POLL_MED},
    /* CH_MAF_VOLT   */ {0xFF, "Air flow sensor V (SSM)","MAF V", U_VOLT,      0,     5, 2, POLL_FAST},
    /* CH_TPS_VOLT   */ {0xFF, "Throttle sensor V (SSM)","TPS V", U_VOLT,      0,     5, 2, POLL_MED},
    /* CH_FUEL_TEMP  */ {0xFF, "Fuel temperature (SSM)","FUEL T", U_TEMP,     -20,    80, 0, POLL_SLOW},
    /* CH_ISC        */ {0xFF, "Idle valve duty (SSM)", "ISC",    U_PERCENT,   0,   100, 1, POLL_MED},
};

int pidDataLen(uint8_t pid) {
    static const int8_t len[0x61] = {
        // 0x00..0x0F
        4,4,2,2,1,1,1,1,1,1,1,1,2,1,1,1,
        // 0x10..0x1F
        2,1,1,1,2,2,2,2,2,2,2,2,1,1,1,2,
        // 0x20..0x2F
        4,2,2,2,4,4,4,4,4,4,4,4,1,1,1,1,
        // 0x30..0x3F
        1,2,2,1,4,4,4,4,4,4,4,4,2,2,2,2,
        // 0x40..0x4F
        4,4,2,2,2,1,1,1,1,1,1,1,1,2,2,4,
        // 0x50..0x5F
        4,1,1,2,2,2,2,2,2,2,1,1,1,2,2,1,
        // 0x60
        4,
    };
    if (pid <= 0x60) return len[pid];
    return -1;
}

bool pidDecode(uint8_t pid, const uint8_t* d, float& out) {
    const float A = d[0];
    const float AB = (pidDataLen(pid) >= 2) ? (d[0] * 256.0f + d[1]) : A;
    switch (pid) {
        case 0x04: case 0x11: case 0x2F: case 0x49:
                   out = A * 100.0f / 255.0f; return true;
        case 0x05: case 0x0F: case 0x46: case 0x5C:
                   out = A - 40.0f; return true;
        case 0x06: case 0x07: case 0x08: case 0x09:
                   out = A / 1.28f - 100.0f; return true;
        case 0x0B: case 0x0D: case 0x33:
                   out = A; return true;
        case 0x0C: out = AB / 4.0f; return true;
        case 0x0E: out = A / 2.0f - 64.0f; return true;
        case 0x10: out = AB / 100.0f; return true;
        case 0x1F: out = AB; return true;
        case 0x42: out = AB / 1000.0f; return true;
        case 0x44: out = AB * 2.0f / 65536.0f; return true;
        case 0x5E: out = AB / 20.0f; return true;
        default:   return false;
    }
}

Channel pidToChannel(uint8_t pid) {
    for (int i = 0; i < CH_COUNT; ++i)
        if (kChannels[i].pid == pid) return (Channel)i;
    return CH_COUNT;
}

ChannelMask expandDependencies(ChannelMask w) {
    if (w & chBit(CH_BOOST))   w |= chBit(CH_MAP) | chBit(CH_BARO);
    if (w & chBit(CH_ECONOMY)) w |= chBit(CH_FUEL_RATE) | chBit(CH_SPEED);
    if (w & chBit(CH_FUEL_RATE)) w |= chBit(CH_MAF);  // fallback source
    return w;
}

// Gasoline: stoichiometric AFR 14.7, density ~745 g/L.
float fuelRateFromMaf(float mafGs) {
    return mafGs * 3600.0f / (14.7f * 745.0f);
}

float economyL100(float fuelLph, float speedKmh) {
    if (speedKmh < 3.0f) return NAN;
    return fuelLph / speedKmh * 100.0f;
}

static float convert(Channel ch, float v, const DisplayUnits& u,
                     const char** suffix, uint8_t* dec) {
    const ChannelDef& d = kChannels[ch];
    const char* s = "";
    uint8_t n = d.decimals;
    switch (d.unit) {
        case U_RPM:     s = "rpm"; break;
        case U_SPEED:   if (u.sys == UNITS_IMPERIAL) { v *= 0.621371f; s = "mph"; } else s = "km/h"; break;
        case U_TEMP:    if (u.sys == UNITS_IMPERIAL) { v = v * 1.8f + 32.0f; s = "F"; } else s = "C"; break;
        case U_KPA:
        case U_BOOST:
            if (u.press == PRESS_BAR)      { v /= 100.0f;   s = "bar"; n = 2; }
            else if (u.press == PRESS_PSI) { v *= 0.145038f; s = "psi"; n = 1; }
            else                           { s = "kPa"; n = 0; }
            break;
        case U_PERCENT: s = "%"; break;
        case U_VOLT:    s = "V"; break;
        case U_DEG:     s = "deg"; break;
        case U_GPS:     s = "g/s"; break;
        case U_LPH:     if (u.sys == UNITS_IMPERIAL) { v *= 0.264172f; s = "gal/h"; n = 2; } else s = "L/h"; break;
        case U_L100:    if (u.sys == UNITS_IMPERIAL) { v = (v > 0.01f) ? 235.215f / v : NAN; s = "mpg"; } else s = "L/100"; break;
        case U_SEC:     s = "s"; break;
        case U_LAMBDA:  s = ""; break;
        case U_MS:      s = "ms"; break;
        default: break;
    }
    if (suffix) *suffix = s;
    if (dec) *dec = n;
    return v;
}

float toDisplay(Channel ch, float metric, const DisplayUnits& u,
                const char** suffix, uint8_t* decimals) {
    return convert(ch, metric, u, suffix, decimals);
}

float rangeToDisplay(Channel ch, float metric, const DisplayUnits& u) {
    // Economy in mpg is inverted; keep the metric range ordering sensible.
    if (kChannels[ch].unit == U_L100 && u.sys == UNITS_IMPERIAL)
        return (metric <= 0.01f) ? 80.0f : 235.215f / metric;
    return convert(ch, metric, u, nullptr, nullptr);
}
