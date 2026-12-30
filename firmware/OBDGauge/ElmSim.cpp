#include "ElmSim.h"
#include <string.h>
#include <stdio.h>
#include <ctype.h>
#include <math.h>

ElmSim::ElmSim() {}

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Speed profile (km/h) over a 70 s loop.
static void profile(float t, float& speed, float& thr) {
    if (t < 6)       { speed = 0;                       thr = 0; }           // idle
    else if (t < 17) { float u = (t - 6) / 11;           // 0 -> 120 launch
                       speed = 120 * (1 - powf(1 - u, 1.6f)); thr = 100; }
    else if (t < 30) { speed = 120 - (t - 17) * 1.5f;  thr = 18; }          // lift / cruise
    else if (t < 38) { float u = (t - 30) / 8;           // rolling pull
                       speed = 100.5f + 60 * u;        thr = 100; }
    else if (t < 58) { float u = (t - 38) / 20;          // braking to stop
                       speed = 160.5f * (1 - u);       thr = 0; }
    else             { speed = 0;                       thr = 0; }
}

SimCar ElmSim::carAt(uint32_t ms) {
    SimCar c{};
    float t = fmodf(ms / 1000.0f, 70.0f);
    float spd, thr;
    profile(t, spd, thr);
    static const float kRpmPerKmh[6] = {0, 160, 98, 68, 52, 42};
    int gear = spd < 0.5f ? 0 : spd < 38 ? 1 : spd < 66 ? 2 : spd < 95 ? 3 : spd < 125 ? 4 : 5;
    float rpm = gear == 0 ? 850 + 25 * sinf(ms / 300.0f) : fmaxf(1100, spd * kRpmPerKmh[gear]);
    if (gear == 1 && thr > 50 && spd < 12) rpm = fmaxf(rpm, 3200);  // launch slip
    c.speed    = spd;
    c.rpm      = clampf(rpm, 0, 7200);
    c.throttle = thr;
    c.map      = clampf(30 + thr * 1.65f + (thr > 50 ? (c.rpm - 2500) / 60 : 0), 25, 230);
    float warm = clampf(ms / 120000.0f, 0, 1);                       // 2 min warm-up
    c.coolant  = 40 + 52 * warm + 2.0f * sinf(ms / 9000.0f);
    c.oil      = c.coolant + 6 * warm;
    c.iat      = 28 + thr * 0.08f;
    c.maf      = c.rpm * c.map * 1.8e-4f;
    c.timing   = thr > 50 ? 18 + c.rpm / 600 : 12 + c.rpm / 400;
    c.ltft     = 4.7f;
    c.stft     = 3.0f * sinf(ms / 700.0f);
    c.volts    = 14.1f + 0.1f * sinf(ms / 5000.0f);
    c.fuel     = 62.0f;
    c.lambda   = thr > 80 ? 0.84f : 1.0f;
    c.runtime  = ms / 1000;
    return c;
}

static const uint8_t kSupportedPids[] = {
    0x01, 0x04, 0x05, 0x06, 0x07, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11,
    0x1F, 0x2F, 0x33, 0x42, 0x44, 0x46, 0x49, 0x5C, 0x5E,
};

static bool simSupports(uint8_t pid) {
    for (uint8_t p : kSupportedPids) if (p == pid) return true;
    return false;
}

// Encode one PID's data bytes; returns count, 0 if unsupported.
static int encodePid(uint8_t pid, const SimCar& c, bool cleared, uint8_t* o) {
    auto u16 = [&](float v) { int x = (int)lroundf(clampf(v, 0, 65535)); o[0] = x >> 8; o[1] = x & 0xFF; return 2; };
    auto u8  = [&](float v) { o[0] = (uint8_t)lroundf(clampf(v, 0, 255)); return 1; };
    if (pid == 0x00 || pid == 0x20 || pid == 0x40) {
        uint32_t bits = 0;
        for (int j = 0; j < 32; ++j) {
            int p = pid + 1 + j;
            bool s = simSupports((uint8_t)p) || (p == pid + 32 && pid < 0x40);
            if (s) bits |= 1u << (31 - j);
        }
        o[0] = bits >> 24; o[1] = bits >> 16; o[2] = bits >> 8; o[3] = bits;
        return 4;
    }
    if (!simSupports(pid)) return 0;
    switch (pid) {
        case 0x01: o[0] = cleared ? 0x00 : 0x83; o[1] = 0x07; o[2] = 0xE5; o[3] = 0x00; return 4;
        case 0x04: return u8(c.throttle * 0.8f * 2.55f + 20);
        case 0x05: return u8(c.coolant + 40);
        case 0x06: return u8((c.stft + 100) * 1.28f);
        case 0x07: return u8((c.ltft + 100) * 1.28f);
        case 0x0B: return u8(c.map);
        case 0x0C: return u16(c.rpm * 4);
        case 0x0D: return u8(c.speed);
        case 0x0E: return u8((c.timing + 64) * 2);
        case 0x0F: return u8(c.iat + 40);
        case 0x10: return u16(c.maf * 100);
        case 0x11: return u8(c.throttle * 2.55f);
        case 0x1F: return u16((float)c.runtime);
        case 0x2F: return u8(c.fuel * 2.55f);
        case 0x33: return u8(101);
        case 0x42: return u16(c.volts * 1000);
        case 0x44: return u16(c.lambda * 32768);
        case 0x46: return u8(22 + 40);
        case 0x49: return u8(c.throttle * 2.55f);
        case 0x5C: return u8(c.oil + 40);
        case 0x5E: return u16(c.maf * 3600 / (14.7f * 745) * 20);
    }
    return 0;
}

// Format bytes like an ELM327 with CAF1 on CAN: single frame if <= 7 bytes,
// otherwise "LLL" + "0:" (6 bytes) + "N:" (7 bytes each, padded).
// maxFrames: the "expected responses" digit (0 = none given). Like the real
// chip, stop after that many lines of data, even in the middle of a message.
static size_t formatCan(const uint8_t* b, int n, bool spaces, int maxFrames, char* out, size_t cap) {
    size_t w = 0;
    auto put = [&](const char* s) { size_t l = strlen(s); if (w + l < cap) { memcpy(out + w, s, l); w += l; out[w] = 0; } };
    char tmp[12];
    auto hexb = [&](uint8_t v, bool lastInLine) {
        snprintf(tmp, sizeof tmp, spaces && !lastInLine ? "%02X " : "%02X", v); put(tmp);
    };
    if (n <= 7) {
        for (int i = 0; i < n; ++i) hexb(b[i], i == n - 1);
        put("\r");
        return w;
    }
    snprintf(tmp, sizeof tmp, "%03X\r", n); put(tmp);
    int i = 0, frame = 0;
    while (i < n && (maxFrames == 0 || frame < maxFrames)) {
        int take = frame == 0 ? 6 : 7;
        snprintf(tmp, sizeof tmp, spaces ? "%X: " : "%X:", frame & 0xF); put(tmp);
        for (int k = 0; k < take; ++k) {
            uint8_t v = (i < n) ? b[i] : 0xAA;      // ISO-TP padding
            hexb(v, k == take - 1);
            ++i;
        }
        put("\r");
        ++frame;
    }
    return w;
}

size_t ElmSim::handle(const char* cmdIn, uint32_t nowMs, char* out, size_t cap) {
    if (cap == 0) return 0;
    out[0] = 0;
    char cmd[64]; size_t n = 0;
    for (const char* p = cmdIn; *p && n < sizeof(cmd) - 1; ++p)
        if (*p != ' ' && *p != '\r' && *p != '\n') cmd[n++] = (char)toupper((unsigned char)*p);
    cmd[n] = 0;

    size_t w = 0;
    auto put = [&](const char* s) { size_t l = strlen(s); if (w + l < cap) { memcpy(out + w, s, l); w += l; out[w] = 0; } };
    if (_echo) { put(cmdIn); put("\r"); }

    if (n == 0) { put("\r>"); return w; }

    if (strncmp(cmd, "AT", 2) == 0) {
        const char* a = cmd + 2;
        if (!strcmp(a, "Z") || !strcmp(a, "WS")) { _echo = true; _spaces = true; _connected = false; put("\r\rELM327 v1.5\r\r>"); return w; }
        if (!strcmp(a, "I"))   { put("ELM327 v1.5\r\r>"); return w; }
        if (!strcmp(a, "RV"))  { char v[16]; snprintf(v, sizeof v, "%.1fV\r\r>", carAt(nowMs).volts); put(v); return w; }
        if (!strcmp(a, "DPN")) { put(_connected ? "A6\r\r>" : "A0\r\r>"); return w; }
        if (!strcmp(a, "DP"))  { put(_connected ? "AUTO, ISO 15765-4 (CAN 11/500)\r\r>" : "AUTO\r\r>"); return w; }
        if (!strcmp(a, "E0"))  _echo = false;
        if (!strcmp(a, "E1"))  _echo = true;
        if (!strcmp(a, "S0"))  _spaces = false;
        if (!strcmp(a, "S1"))  _spaces = true;
        put("OK\r\r>");
        return w;
    }

    if (n < 2) { put("?\r\r>"); return w; }
    for (size_t i = 0; i < n; ++i)
        if (!isxdigit((unsigned char)cmd[i])) { put("?\r\r>"); return w; }

    auto hx = [&](int i) { char t[3] = {cmd[i], cmd[i + 1], 0}; return (uint8_t)strtol(t, nullptr, 16); };
    uint8_t mode = hx(0);
    uint8_t buf[64]; int bn = 0;
    int maxFrames = 0;

    if (mode == 0x01) {
        if (!_connected) { put("SEARCHING...\r"); _connected = true; }
        size_t pidChars = n - 2;
        if (pidChars % 2) {                           // trailing response-count digit
            const char d = cmd[n - 1];
            maxFrames = d <= '9' ? d - '0' : d - 'A' + 10;
            --pidChars;
        }
        buf[bn++] = 0x41;
        int got = 0;
        for (size_t i = 2; i < 2 + pidChars && bn < 56; i += 2) {
            uint8_t pid = hx((int)i);
            int k = encodePid(pid, carAt(nowMs), _cleared, buf + bn + 1);
            if (k > 0) { buf[bn] = pid; bn += 1 + k; ++got; }
        }
        if (got == 0) { put("NO DATA\r\r>"); return w; }
    } else if (mode == 0x03) {
        buf[bn++] = 0x43;
        if (_cleared) buf[bn++] = 0;
        else { buf[bn++] = 3; const uint8_t c[] = {0x03, 0x01, 0x04, 0x20, 0x01, 0x71};
               memcpy(buf + bn, c, sizeof c); bn += sizeof c; }
    } else if (mode == 0x07) {
        buf[bn++] = 0x47;
        if (_cleared) buf[bn++] = 0;
        else { buf[bn++] = 1; buf[bn++] = 0x03; buf[bn++] = 0x00; }
    } else if (mode == 0x0A) {
        put("NO DATA\r\r>"); return w;
    } else if (mode == 0x04) {
        _cleared = true;
        buf[bn++] = 0x44;
    } else {
        put("NO DATA\r\r>"); return w;
    }

    char body[256];
    formatCan(buf, bn, _spaces, maxFrames, body, sizeof body);
    put(body);
    put("\r>");
    return w;
}
