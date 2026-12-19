#include "SsmProto.h"
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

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
enum Conv : uint8_t { C_RPM4, C_RAW, C_PCT255, C_TEMP40, C_TRIM, C_TIMING, C_MAF100, C_VOLT008 };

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
    {CH_THROTTLE, 2, 4, 0x000015, 1, C_PCT255},
    {CH_MAF,      2, 5, 0x000013, 2, C_MAF100},
    {CH_IAT,      2, 6, 0x000012, 1, C_TEMP40},
    {CH_TIMING,   2, 7, 0x000011, 1, C_TIMING},
    {CH_SPEED,    2, 8, 0x000010, 1, C_RAW},       // km/h
    {CH_BARO,     3, 1, 0x000023, 1, C_RAW},       // atmospheric pressure, kPa
    {CH_BATTERY,  3, 8, 0x00001C, 1, C_VOLT008},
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
