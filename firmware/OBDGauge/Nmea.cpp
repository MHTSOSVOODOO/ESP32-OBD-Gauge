#include "Nmea.h"
#include <string.h>
#include <stdlib.h>

static int hexv(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

NmeaParser::Sentence NmeaParser::feed(char c) {
    if (c == '$') { _in = true; _len = 0; return NONE; }
    if (!_in) return NONE;
    if (c == '\r' || c == '\n') {
        _in = false;
        _buf[_len] = 0;
        return parse();
    }
    if (_len >= sizeof(_buf) - 1) { _in = false; return NONE; }   // overlong: drop
    _buf[_len++] = c;
    return NONE;
}

// Split into fields in place. Returns field count.
static int split(char* s, char** f, int max) {
    int n = 0;
    f[n++] = s;
    for (char* p = s; *p && n < max; ++p)
        if (*p == ',') { *p = 0; f[n++] = p + 1; }
    return n;
}

static bool parseTime(const char* s, uint32_t& ms) {
    if (strlen(s) < 6) return false;
    for (int i = 0; i < 6; ++i) if (s[i] < '0' || s[i] > '9') return false;
    int hh = (s[0] - '0') * 10 + (s[1] - '0');
    int mm = (s[2] - '0') * 10 + (s[3] - '0');
    int ss = (s[4] - '0') * 10 + (s[5] - '0');
    if (hh > 23 || mm > 59 || ss > 60) return false;
    int frac = 0;
    if (s[6] == '.') {
        // up to 3 decimals: ".2" = 200 ms, ".25" = 250 ms, ".250" = 250 ms
        int scale = 100;
        for (int i = 7; s[i] >= '0' && s[i] <= '9' && scale > 0; ++i, scale /= 10) frac += (s[i] - '0') * scale;
    }
    ms = (uint32_t)((hh * 3600 + mm * 60 + ss) * 1000 + frac);
    return true;
}

// ddmm.mmmm / dddmm.mmmm -> degrees
static double parseCoord(const char* s, const char* hemi) {
    if (!*s) return 0;
    double v = atof(s);
    int deg = (int)(v / 100);
    double d = deg + (v - deg * 100) / 60.0;
    if (*hemi == 'S' || *hemi == 'W') d = -d;
    return d;
}

NmeaParser::Sentence NmeaParser::parse() {
    // checksum: "...*HH"
    char* star = strrchr(_buf, '*');
    if (!star || hexv(star[1]) < 0 || hexv(star[2]) < 0) { ++badChecksums; return NONE; }
    uint8_t want = (uint8_t)(hexv(star[1]) << 4 | hexv(star[2]));
    uint8_t sum = 0;
    for (char* p = _buf; p < star; ++p) sum ^= (uint8_t)*p;
    if (sum != want) { ++badChecksums; return NONE; }
    *star = 0;
    ++goodSentences;
    if (strlen(_buf) < 5) return NONE;
    const char* type = _buf + 2;          // skip talker id (GP, GN, GL, GA, BD)

    char* f[20];
    if (!strncmp(type, "RMC", 3)) {
        int n = split(_buf, f, 20);
        if (n < 10) return NONE;
        uint32_t t;
        timeValid = parseTime(f[1], t);
        if (timeValid) utcMs = t;
        rmcValid = f[2][0] == 'A';
        if (rmcValid) {
            lat = parseCoord(f[3], f[4]);
            lon = parseCoord(f[5], f[6]);
            speedKmh = f[7][0] ? (float)atof(f[7]) * 1.852f : 0.0f;
            courseDeg = f[8][0] ? (float)atof(f[8]) : 0.0f;
        }
        return RMC;
    }
    if (!strncmp(type, "GGA", 3)) {
        int n = split(_buf, f, 20);
        if (n < 10) return NONE;
        fixQuality = (uint8_t)atoi(f[6]);
        sats = (uint8_t)atoi(f[7]);
        hdop = f[8][0] ? (float)atof(f[8]) : 0.0f;
        altM = f[9][0] ? (float)atof(f[9]) : 0.0f;
        return GGA;
    }
    return NONE;
}

uint64_t GpsClock::update(uint32_t utcMs) {
    if (!_have) { _have = true; _last = utcMs; _acc = utcMs; return _acc; }
    int64_t d = (int64_t)utcMs - (int64_t)_last;
    if (d < -43200000LL) d += 86400000LL;          // passed midnight
    if (d < 0) return _acc;                         // repeated / out-of-order sentence:
                                                    // keep _last, or the next step counts twice
    _acc += (uint64_t)d;
    _last = utcMs;
    return _acc;
}
