#include "SsmProto.h"
#include "SsmDtcTable.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>
#include <math.h>

namespace ssm2 {

size_t buildPacket(uint8_t dst, const uint8_t* data, size_t n, uint8_t* out) {
    out[0] = 0x80;
    out[1] = dst;
    out[2] = TESTER;
    out[3] = (uint8_t)n;
    memcpy(out + 4, data, n);
    uint8_t sum = 0;
    for (size_t i = 0; i < 4 + n; ++i) sum += out[i];
    out[4 + n] = sum;
    return n + 5;
}

int findResponse(const uint8_t* buf, size_t len, uint8_t src, const uint8_t** data, size_t* dataLen) {
    for (size_t i = 0; i + 4 <= len; ++i) {
        if (buf[i] != 0x80 || buf[i + 1] != TESTER || buf[i + 2] != src) continue;
        size_t n = buf[i + 3];
        if (i + 5 + n > len) return 0;                 // header found, rest not here yet
        uint8_t sum = 0;
        for (size_t k = i; k < i + 4 + n; ++k) sum += buf[k];
        if (sum != buf[i + 4 + n]) return -1;
        *data = buf + i + 4;
        *dataLen = n;
        return (int)(i + 5 + n);
    }
    return 0;
}

bool parseInit(const uint8_t* d, size_t n, InitInfo& out) {
    if (n < 1 + 3 + 5 + 1 || d[0] != 0xFF) return false;
    memcpy(out.sysId, d + 1, 3);
    memcpy(out.romId, d + 4, 5);
    out.flags = d + 9;
    out.nflags = n - 9;
    return true;
}

namespace {
enum Conv : uint8_t { C_RPM4, C_RAW, C_PCT255, C_TEMP40, C_TRIM, C_TIMING, C_MAF100, C_VOLT008,
                     C_O2, C_IPW, C_VOLT50, C_REL128, C_HALF };

struct Param {
    Channel  ch;
    uint8_t  flagByte;     // 1-based capability byte
    uint8_t  flagBit;      // 1..8 -> mask 1 << (bit-1)
    uint32_t addr;         // first (or only) byte, big-endian for 2-byte values
    uint8_t  len;
    Conv     conv;
};

// Standard SSM2 low-RAM parameters (same layout on 1999+ ECUs).
const Param kParams[] = {
    {CH_RPM,      1, 1, 0x00000E, 2, C_RPM4},
    {CH_MAP,      1, 2, 0x00000D, 1, C_RAW},       // kPa absolute
    {CH_LTFT2,    1, 3, 0x00000C, 1, C_TRIM},      // A/F learning #2
    {CH_STFT2,    1, 4, 0x00000B, 1, C_TRIM},      // A/F correction #2
    {CH_LTFT1,    1, 5, 0x00000A, 1, C_TRIM},      // A/F learning #1
    {CH_STFT1,    1, 6, 0x000009, 1, C_TRIM},      // A/F correction #1
    {CH_COOLANT,  1, 7, 0x000008, 1, C_TEMP40},
    {CH_LOAD,     1, 8, 0x000007, 1, C_PCT255},
    {CH_O2_REAR,  2, 2, 0x000018, 2, C_O2},        // rear O2 sensor voltage
    {CH_O2_FRONT, 2, 3, 0x000016, 2, C_O2},        // front O2 sensor #1 voltage
    {CH_THROTTLE, 2, 4, 0x000015, 1, C_PCT255},
    {CH_MAF,      2, 5, 0x000013, 2, C_MAF100},
    {CH_IAT,      2, 6, 0x000012, 1, C_TEMP40},
    {CH_TIMING,   2, 7, 0x000011, 1, C_TIMING},
    {CH_SPEED,    2, 8, 0x000010, 1, C_RAW},       // km/h
    {CH_BARO,     3, 1, 0x000023, 1, C_RAW},       // atmospheric pressure, kPa
    {CH_KNOCK,    3, 2, 0x000022, 1, C_TIMING},    // knock correction, deg
    {CH_IPW,      3, 4, 0x000020, 1, C_IPW},       // injector #1 pulse, ms
    {CH_TPS_VOLT, 3, 6, 0x00001E, 1, C_VOLT50},
    {CH_MAF_VOLT, 3, 7, 0x00001D, 1, C_VOLT50},
    {CH_BATTERY,  3, 8, 0x00001C, 1, C_VOLT008},
    {CH_FUEL_TEMP,4, 2, 0x00002A, 1, C_TEMP40},
    {CH_LEARN_TIMING, 4, 4, 0x000028, 1, C_TIMING},
    {CH_BOOST,    4, 8, 0x000024, 1, C_REL128},    // manifold relative pressure, kPa
    {CH_WGDC,     5, 4, 0x000030, 1, C_PCT255},    // primary wastegate duty
    {CH_ISC,      6, 7, 0x000035, 1, C_HALF},      // ISC valve duty, %
};
const int kNParams = sizeof(kParams) / sizeof(kParams[0]);

bool flag(const InitInfo& info, uint8_t byte1, uint8_t bit1) {
    if (byte1 < 1 || (size_t)byte1 > info.nflags) return false;
    return info.flags[byte1 - 1] & (1u << (bit1 - 1));
}

float convert(Conv c, uint32_t raw) {
    switch (c) {
        case C_RPM4:    return raw / 4.0f;
        case C_PCT255:  return raw * 100.0f / 255.0f;
        case C_TEMP40:  return (float)raw - 40.0f;
        case C_TRIM:    return ((float)raw - 128.0f) * 100.0f / 128.0f;
        case C_TIMING:  return ((float)raw - 128.0f) / 2.0f;
        case C_MAF100:  return raw / 100.0f;
        case C_VOLT008: return raw * 0.08f;
        case C_O2:      return raw / 200.0f;
        case C_IPW:     return raw * 0.256f;
        case C_VOLT50:  return raw / 50.0f;
        case C_REL128:  return (float)raw - 128.0f;
        case C_HALF:    return raw / 2.0f;
        default:        return (float)raw;
    }
}

const Param* paramFor(Channel ch) {
    for (const Param& p : kParams) if (p.ch == ch) return &p;
    return nullptr;
}
} // namespace

ChannelMask supported(const InitInfo& info) {
    ChannelMask m = 0;
    for (const Param& p : kParams)
        if (flag(info, p.flagByte, p.flagBit)) m |= chBit(p.ch);
    if (m & chBit(CH_BATTERY)) m |= chBit(CH_ECU_VOLT);
    return m;
}

size_t buildRead(ChannelMask want, ChannelMask sup, uint8_t* payload, size_t cap,
                 Channel* order, int* nOrder, int maxChannels) {
    size_t n = 0;
    *nOrder = 0;
    if (cap < 2) return 0;
    payload[n++] = 0xA8;
    payload[n++] = 0x00;                          // single response
    if (want & chBit(CH_ECU_VOLT)) want |= chBit(CH_BATTERY);
    for (const Param& p : kParams) {
        if (!(want & sup & chBit(p.ch))) continue;
        if (*nOrder >= maxChannels || n + 3 * p.len > cap) break;
        for (int k = 0; k < p.len; ++k) {
            uint32_t a = p.addr + k;
            payload[n++] = (uint8_t)(a >> 16);
            payload[n++] = (uint8_t)(a >> 8);
            payload[n++] = (uint8_t)a;
        }
        order[(*nOrder)++] = p.ch;
    }
    return *nOrder ? n : 0;
}

int decodeRead(const uint8_t* d, size_t n, const Channel* order, int nOrder, ValueCb cb, void* ctx) {
    if (n < 1 || d[0] != 0xE8) return 0;
    size_t i = 1;
    int got = 0;
    for (int k = 0; k < nOrder; ++k) {
        const Param* p = paramFor(order[k]);
        if (!p || i + p->len > n) break;
        uint32_t raw = 0;
        for (int b = 0; b < p->len; ++b) raw = (raw << 8) | d[i + b];
        i += p->len;
        float v = convert(p->conv, raw);
        if (cb) {
            cb(p->ch, v, ctx);
            if (p->ch == CH_BATTERY) cb(CH_ECU_VOLT, v, ctx);
        }
        ++got;
    }
    return got;
}


// ── Trouble codes ─────────────────────────────────────────────────────────
namespace {
// FreeSSM-style flag test: 0-based capability byte, 0-based bit.
bool fb(const InitInfo& info, size_t byte0, unsigned bit0) {
    return byte0 < info.nflags && (info.flags[byte0] & (1u << bit0));
}
struct Range { uint16_t lo, hi; };
// Which current-code byte ranges this ECU has (FreeSSM's rules).
int dtcRanges(const InitInfo& info, Range* r, bool& subaru) {
    int n = 0;
    subaru = fb(info, 29, 7);
    if (subaru) { r[n++] = {0x8E, 0x98}; return n; }
    if (fb(info, 29, 4) || fb(info, 29, 6)) r[n++] = {0x8E, 0xAD};
    if (fb(info, 28, 0)) r[n++] = {0xF0, 0xF3};
    if (info.nflags > 32) {
        if (fb(info, 39, 7)) r[n++] = {0x123, 0x12A};
        if (fb(info, 39, 6)) r[n++] = {0x150, 0x154};
        if (fb(info, 39, 5)) r[n++] = {0x160, 0x164};
        if (fb(info, 39, 4)) r[n++] = {0x174, 0x17A};
        if (info.nflags > 48) {
            if (fb(info, 50, 6)) { r[n++] = {0x1C1, 0x1C6}; r[n++] = {0x20A, 0x20D}; }
            if (fb(info, 50, 5)) r[n++] = {0x263, 0x267};
        }
    }
    return n;
}
bool inRanges(uint16_t a, const Range* r, int n) {
    for (int i = 0; i < n; ++i) if (a >= r[i].lo && a <= r[i].hi) return true;
    return false;
}
} // namespace

int dtcAddresses(const InitInfo& info, uint32_t* out, int cap) {
    Range r[10];
    bool subaru;
    int nr = dtcRanges(info, r, subaru), n = 0;
    if (subaru) {
        for (const auto& row : ssm2dtc::kSubaru)
            if (inRanges(row.cur, r, nr) && n + 2 <= cap) { out[n++] = row.cur; out[n++] = row.mem; }
    } else {
        for (const auto& row : ssm2dtc::kObd)
            if (inRanges(row.cur, r, nr) && n + 2 <= cap) { out[n++] = row.cur; out[n++] = row.mem; }
    }
    return n;
}

int decodeDtcs(const InitInfo& info, const uint32_t* addrs, const uint8_t* vals, int n, Dtc* out, int cap) {
    bool subaru = fb(info, 29, 7);
    int count = 0;
    for (int i = 0; i < n && count < cap; ++i) {
        const uint8_t v = vals[i];
        if (!v) continue;
        for (int bit = 0; bit < 8 && count < cap; ++bit) {
            if (!(v & (1u << bit))) continue;
            Dtc d{};
            bool found = false;
            if (subaru) {
                for (const auto& row : ssm2dtc::kSubaru) {
                    bool cur = row.cur == addrs[i], mem = row.mem == addrs[i];
                    if ((cur || mem) && row.code[bit][0]) {
                        snprintf(d.code, sizeof d.code, "SU%s", row.code[bit]);
                        d.kind = cur ? DTC_SSM_CURRENT : DTC_SSM_MEMORIZED;
                        found = true;
                        break;
                    }
                }
            } else {
                for (const auto& row : ssm2dtc::kObd) {
                    bool cur = row.cur == addrs[i], mem = row.mem == addrs[i];
                    if ((cur || mem) && row.code[bit]) {
                        dtcFormat(row.code[bit] >> 8, row.code[bit] & 0xFF, d.code);
                        d.kind = cur ? DTC_SSM_CURRENT : DTC_SSM_MEMORIZED;
                        found = true;
                        break;
                    }
                }
            }
            if (found) out[count++] = d;
        }
    }
    return count;
}

size_t buildClearMemory(uint8_t* p) {
    p[0] = 0xB8; p[1] = 0x00; p[2] = 0x00; p[3] = 0x60; p[4] = 0x40;
    return 5;
}

// ── Switches ──────────────────────────────────────────────────────────────
// Engine-ECU on/off states worth showing (capability byte/bit, address).
const SwitchDef kSwitches[] = {
    {12, 2, 0x61,  "Test mode connector"},
    {13, 2, 0x62,  "A/C switch"},
    {13, 4, 0x62,  "Ignition"},
    {13, 7, 0x62,  "Idle switch"},
    {13, 8, 0x62,  "Neutral"},
    {14, 3, 0x63,  "Knock signal 1"},
    {14, 2, 0x63,  "Knock signal 2"},
    {14, 6, 0x63,  "Front O2 rich"},
    {14, 5, 0x63,  "Rear O2 rich"},
    {14, 7, 0x63,  "Starter"},
    {16, 4, 0x65,  "Fuel pump relay"},
    {16, 6, 0x65,  "Radiator fan 1"},
    {16, 5, 0x65,  "Radiator fan 2"},
    {16, 8, 0x65,  "A/C compressor"},
    {19, 7, 0x68,  "Oil pressure sw"},
    {38, 4, 0x121, "Brake switch"},
    {38, 8, 0x121, "Clutch switch"},
};
const int kNSwitches = sizeof(kSwitches) / sizeof(kSwitches[0]);

bool switchSupported(const InitInfo& info, const SwitchDef& s) {
    return fb(info, s.flagByte - 1u, s.flagBit - 1u);
}

} // namespace ssm2

namespace ssm1 {

static Channel channelByLabel(const char* s, size_t n) {
    for (int i = 0; i < CH_COUNT; ++i) {
        const char* l = kChannels[i].label;
        size_t k = 0, j = 0;
        bool match = true;
        // compare ignoring case and spaces in the label ("ECU V" == "ecuv")
        while (l[k] || j < n) {
            if (l[k] == ' ') { ++k; continue; }
            if (!l[k] || j >= n || tolower((unsigned char)l[k]) != tolower((unsigned char)s[j])) { match = false; break; }
            ++k; ++j;
        }
        if (match) return (Channel)i;
    }
    return CH_COUNT;
}

int parseMap(const char* s, MapEntry* out, int cap) {
    int count = 0;
    const char* p = s;
    while (p && *p && count < cap) {
        while (*p == ' ' || *p == ',' || *p == ';') ++p;
        if (!*p) break;
        const char* end = p;
        while (*end && *end != ',' && *end != ';') ++end;
        // fields: label:addr:scale[:offset]
        char item[48];
        size_t len = (size_t)(end - p) < sizeof(item) - 1 ? (size_t)(end - p) : sizeof(item) - 1;
        memcpy(item, p, len);
        item[len] = 0;
        p = end;
        char* f[4] = {nullptr, nullptr, nullptr, nullptr};
        int nf = 0;
        char* q = item;
        f[nf++] = q;
        for (; *q && nf < 4; ++q) if (*q == ':') { *q = 0; f[nf++] = q + 1; }
        if (nf < 3) continue;
        while (*f[0] == ' ') ++f[0];
        size_t ln = strlen(f[0]);
        while (ln && f[0][ln - 1] == ' ') f[0][--ln] = 0;
        Channel ch = channelByLabel(f[0], ln);
        if (ch == CH_COUNT) continue;
        char* e1 = nullptr;
        long addr = strtol(f[1], &e1, 16);
        if (e1 == f[1] || addr < 0 || addr > 0xFFFF) continue;
        char* e2 = nullptr;
        float scale = strtof(f[2], &e2);
        if (e2 == f[2]) continue;
        float offset = 0;
        if (nf > 3) {
            char* e3 = nullptr;
            offset = strtof(f[3], &e3);
            if (e3 == f[3]) continue;
        }
        if (!isfinite(scale) || !isfinite(offset)) continue;     // strtof takes "inf" / "nan"
        out[count++] = MapEntry{ch, (uint16_t)addr, scale, offset};
    }
    return count;
}

bool findFrame(const uint8_t* buf, size_t n, uint16_t addr, uint8_t& data) {
    const uint8_t hi = addr >> 8, lo = addr & 0xFF;
    // Newest frame first. A frame only counts when the frame before it is for
    // the same address too: the ECU repeats it, and this keeps a data byte
    // that happens to equal <hi> from being taken as a frame start.
    if (n < 6) return false;
    for (size_t i = n - 3; i >= 3; --i) {
        if (buf[i] == hi && buf[i + 1] == lo && buf[i - 3] == hi && buf[i - 2] == lo) {
            data = buf[i + 2];
            return true;
        }
    }
    return false;
}

// ── Built-in maps ─────────────────────────────────────────────────────────
// Only ECU families where both the addresses and the scaling come from a
// published source; everything else needs ssm1_map.
namespace {
const float K_255 = 100.0f / 255.0f, K_256 = 100.0f / 256.0f;

// 1992-93 Legacy 2.0 turbo, ROM IDs 72 34 xx / 73 34 xx. Addresses and
// scaling as documented in the FreeSSM SSM1 engine definitions.
const MapEntry kLegacyTurbo93[] = {
    {CH_RPM,      0x1338, 25.0f, 0},
    {CH_SPEED,    0x1336, 2.0f, 0},
    {CH_COOLANT,  0x1337, 1.0f, -50.0f},
    {CH_BATTERY,  0x1335, 0.08f, 0},
    {CH_MAF_VOLT, 0x1307, 0.02f, 0},
    {CH_TPS_VOLT, 0x1329, 0.02f, 0},
    {CH_IPW,      0x1306, 0.256f, 0},
    {CH_ISC,      0x1314, K_255, 0},
    {CH_O2_FRONT, 0x1310, 0.02f, 0},
    {CH_KNOCK,    0x1328, 0.25f, -32.0f},     // (x - 128) / 4
    {CH_WGDC,     0x131E, K_255, 0},
    {CH_STFT1,    0x133E, 100.0f / 128, -100.0f},   // O2 (alpha) correction
};

// 1995 JDM WRX STi version 2, ROM ID 74 40 14. Addresses from the community
// SelectMonitor.ini; they are the same as the 1993 family above for these
// values, so its scaling is used.
const MapEntry kSti95[] = {
    {CH_RPM,      0x1338, 25.0f, 0},
    {CH_SPEED,    0x1336, 2.0f, 0},
    {CH_COOLANT,  0x1337, 1.0f, -50.0f},
    {CH_BATTERY,  0x1335, 0.08f, 0},
    {CH_TPS_VOLT, 0x1329, 0.02f, 0},
    {CH_IPW,      0x1306, 0.256f, 0},
};

// 1997-99 2.0 turbo (A3 01 xx: EDM Impreza/Legacy GT, 1999 EDM Forester;
// a 1997 JDM WRX STi reported the same family). Addresses from the
// community SelectMonitor.ini, scaling as used by the P1kachu ssm1-gc8 logger.
const MapEntry kA301[] = {
    {CH_RPM,      0x0009, 25.0f, 0},
    {CH_SPEED,    0x0008, 2.0f, 0},
    {CH_COOLANT,  0x000A, 1.0f, -50.0f},
    {CH_BATTERY,  0x0007, 0.08f, 0},
    {CH_THROTTLE, 0x000F, K_256, 0},
    {CH_WGDC,     0x0022, K_256, 0},
};

bool isLegacyTurbo93(const uint8_t id[3]) { return (id[0] == 0x72 || id[0] == 0x73) && id[1] == 0x34; }

struct DtcRow { uint16_t cur, mem; uint8_t code[8]; };   // code number per bit (1..8), 0 = none
// 0x135x: 1993 Legacy turbo codes (FreeSSM). Variant A0-AF differs a little.
const DtcRow kDtc93[] = {
    {0x1346, 0x1349, {57, 42, 43, 44, 45, 49, 51, 52}},
    {0x1347, 0x134A, {21, 22, 23, 24, 31, 32, 33, 0}},
    {0x1348, 0x134B, {11, 12, 13, 14, 15, 16, 17, 0}},
};
const DtcRow kDtc93A[] = {
    {0x1346, 0x1349, {0, 42, 0, 44, 45, 49, 51, 52}},
    {0x1347, 0x134A, {21, 22, 23, 24, 31, 32, 33, 35}},
    {0x1348, 0x134B, {11, 12, 13, 14, 15, 16, 17, 0}},
};
const DtcRow* dtcTable(const uint8_t id[3], int& n) {
    n = 3;
    if (!isLegacyTurbo93(id)) { n = 0; return nullptr; }
    if ((id[2] & 0xF0) == 0x20) return kDtc93;
    if ((id[2] & 0xF0) == 0xA0) return kDtc93A;
    n = 0;
    return nullptr;
}
} // namespace

int builtinMap(const uint8_t id[3], MapEntry* out, int cap, const char** name) {
    const MapEntry* m = nullptr;
    int n = 0;
    const char* nm = "";
    if (isLegacyTurbo93(id)) { m = kLegacyTurbo93; n = sizeof kLegacyTurbo93 / sizeof *m; nm = "92-93 Legacy turbo"; }
    else if (id[0] == 0x74 && id[1] == 0x40 && id[2] == 0x14) { m = kSti95; n = sizeof kSti95 / sizeof *m; nm = "95 WRX STi"; }
    else if (id[0] == 0xA3 && id[1] == 0x01) { m = kA301; n = sizeof kA301 / sizeof *m; nm = "97-99 2.0 turbo"; }
    if (n > cap) n = cap;
    for (int i = 0; i < n; ++i) out[i] = m[i];
    if (name) *name = nm;
    return n;
}

int dtcAddresses(const uint8_t id[3], uint16_t* out, int cap) {
    int n;
    const DtcRow* t = dtcTable(id, n);
    int k = 0;
    for (int i = 0; i < n && k + 2 <= cap; ++i) { out[k++] = t[i].cur; out[k++] = t[i].mem; }
    return k;
}

int decodeDtcs(const uint8_t id[3], const uint16_t* addrs, const uint8_t* vals, int n, Dtc* out, int cap) {
    int rows;
    const DtcRow* t = dtcTable(id, rows);
    int count = 0;
    for (int i = 0; i < n && count < cap; ++i) {
        for (int r = 0; r < rows; ++r) {
            bool cur = t[r].cur == addrs[i], mem = t[r].mem == addrs[i];
            if (!cur && !mem) continue;
            for (int bit = 0; bit < 8 && count < cap; ++bit) {
                if (!(vals[i] & (1u << bit)) || !t[r].code[bit]) continue;
                Dtc d{};
                snprintf(d.code, sizeof d.code, "SU%u", t[r].code[bit]);
                d.kind = cur ? DTC_SSM_CURRENT : DTC_SSM_MEMORIZED;
                out[count++] = d;
            }
        }
    }
    return count;
}

bool findRomId(const uint8_t* buf, size_t n, uint8_t id[3], uint16_t probeAddr) {
    if (n < 6) return false;
    const uint8_t phi = probeAddr >> 8, plo = probeAddr & 0xFF;
    for (size_t i = n - 6; ; --i) {
        uint8_t b0 = buf[i];
        bool plausible = (b0 & 0xF0) == 0x70 || ((b0 & 0xF0) == 0xA0 && (buf[i + 1] == 0x01 || buf[i + 1] == 0x10));
        bool streamFrame = buf[i + 1] == phi && buf[i + 2] == plo;     // <data hi lo> of the probe
        if (plausible && !streamFrame &&
            buf[i + 3] == b0 && buf[i + 4] == buf[i + 1] && buf[i + 5] == buf[i + 2]) {
            id[0] = b0; id[1] = buf[i + 1]; id[2] = buf[i + 2];
            return true;
        }
        if (i == 0) break;
    }
    return false;
}

} // namespace ssm1
