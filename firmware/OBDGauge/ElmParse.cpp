#include "ElmParse.h"
#include "Pids.h"
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

static int hexVal(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static bool allHex(const char* s, size_t n) {
    if (n == 0) return false;
    for (size_t i = 0; i < n; ++i) if (hexVal(s[i]) < 0) return false;
    return true;
}

static void appendHex(ElmMsg& m, const char* s, size_t n) {
    for (size_t i = 0; i + 1 < n && m.len < ELM_MAX_BYTES; i += 2)
        m.d[m.len++] = (uint8_t)(hexVal(s[i]) << 4 | hexVal(s[i + 1]));
}

void elmParse(const char* text, ElmReply& out) {
    out = ElmReply();
    bool sawOk = false, noData = false, unable = false, busErr = false;
    bool stopped = false, unknown = false, error = false;

    int  multiIdx = -1;      // message index of the ISO-TP message being built
    int  multiLen = 0;       // its declared byte count
    int  multiLens[ELM_MAX_MSGS] = {0};

    char line[160];
    const char* p = text ? text : "";
    while (*p) {
        // Grab one line, dropping spaces, uppercasing.
        size_t n = 0;
        while (*p && *p != '\r' && *p != '\n') {
            char c = *p++;
            if (c == ' ' || c == '\t' || c == '>') continue;
            if (n < sizeof(line) - 1) line[n++] = (char)toupper((unsigned char)c);
        }
        while (*p == '\r' || *p == '\n') ++p;
        line[n] = 0;
        if (n == 0) continue;

        if (strncmp(line, "SEARCHING", 9) == 0) continue;
        if (strncmp(line, "BUSINIT", 7) == 0) {
            if (strstr(line, "ERROR")) busErr = true;
            continue;
        }
        if (strcmp(line, "OK") == 0)               { sawOk = true; continue; }
        if (strcmp(line, "NODATA") == 0)           { noData = true; continue; }
        if (strstr(line, "UNABLETOCONNECT"))       { unable = true; continue; }
        if (strcmp(line, "STOPPED") == 0)          { stopped = true; continue; }
        if (strcmp(line, "?") == 0)                { unknown = true; continue; }
        if (strstr(line, "BUFFERFULL") || strstr(line, "BUSBUSY") ||
            (strstr(line, "ERROR") && strcmp(line, "ERROR") != 0)) { busErr = true; continue; }
        if (strcmp(line, "ERROR") == 0)            { error = true; continue; }

        // ISO-TP frame "N:hexbytes" (N = 0..F)
        if (n >= 3 && hexVal(line[0]) >= 0 && line[1] == ':') {
            if (multiIdx < 0 && line[0] != '0') continue;   // orphan continuation frame
            if (multiIdx < 0) {              // first frame without a length line
                if (out.count >= ELM_MAX_MSGS) continue;
                multiIdx = out.count++;
                multiLen = 0;
            }
            if (allHex(line + 2, n - 2)) appendHex(out.msg[multiIdx], line + 2, n - 2);
            continue;
        }
        // ISO-TP length line: exactly 3 hex digits, e.g. "014"
        if (n == 3 && allHex(line, 3)) {
            if (out.count >= ELM_MAX_MSGS) continue;
            multiIdx = out.count++;
            multiLen = (int)strtol(line, nullptr, 16);
            multiLens[multiIdx] = multiLen;
            continue;
        }
        // Plain single-frame data line (possibly another ECU answering while an
        // ISO-TP message is still being received: keep that message open).
        if ((n % 2) == 0 && allHex(line, n)) {
            if (multiIdx >= 0 && (multiLen == 0 || out.msg[multiIdx].len >= multiLen)) multiIdx = -1;
            if (out.count >= ELM_MAX_MSGS) continue;
            appendHex(out.msg[out.count++], line, n);
            continue;
        }
        // Anything else ("ELM327 v1.5", "12.4V", echo...) is ignored here.
    }

    // Drop ISO-TP padding beyond the declared length.
    for (int i = 0; i < out.count; ++i)
        if (multiLens[i] > 0 && out.msg[i].len > multiLens[i]) out.msg[i].len = (uint8_t)multiLens[i];

    if (out.count > 0)  out.status = ElmStatus::Ok;
    else if (unable)    out.status = ElmStatus::Unable;
    else if (busErr)    out.status = ElmStatus::BusError;
    else if (noData)    out.status = ElmStatus::NoData;
    else if (stopped)   out.status = ElmStatus::Stopped;
    else if (unknown)   out.status = ElmStatus::Unknown;
    else if (error)     out.status = ElmStatus::Error;
    else if (sawOk)     out.status = ElmStatus::Ok;
    else                out.status = ElmStatus::Empty;
}

const char* elmStatusName(ElmStatus s) {
    switch (s) {
        case ElmStatus::Ok:       return "OK";
        case ElmStatus::NoData:   return "NO DATA";
        case ElmStatus::Unable:   return "UNABLE TO CONNECT";
        case ElmStatus::BusError: return "BUS ERROR";
        case ElmStatus::Stopped:  return "STOPPED";
        case ElmStatus::Unknown:  return "?";
        case ElmStatus::Error:    return "ERROR";
        default:                  return "EMPTY";
    }
}

int elmForEachPid(const ElmReply& r, PidCallback cb, void* ctx) {
    int found = 0;
    for (int m = 0; m < r.count; ++m) {
        const ElmMsg& msg = r.msg[m];
        // Headers are off, so a reply message starts with the service byte.
        // (A message that doesn't is a stray continuation frame: skip it.)
        if (msg.len < 2 || msg.d[0] != 0x41) continue;
        int i = 1;
        while (i < msg.len) {
            uint8_t pid = msg.d[i];
            if (pid == 0x41) { ++i; continue; }          // a second concatenated reply
            int L = pidDataLen(pid);
            if (L < 0 || i + 1 + L > msg.len) break;
            if (cb) cb(pid, &msg.d[i + 1], ctx);
            ++found;
            i += 1 + L;
        }
    }
    return found;
}

int elmExpectedLines(const uint8_t* pids, int n, int ecus) {
    int bytes = 1;                                           // service byte
    for (int i = 0; i < n; ++i) {
        int L = pidDataLen(pids[i]);
        if (L < 0) return 0;
        bytes += 1 + L;
        if (pids[i] >= 0x06 && pids[i] <= 0x09) ++bytes;     // trims may carry a second bank
    }
    int lines = bytes <= 7 ? 1 : 1 + (bytes - 6 + 6) / 7;    // first frame 6 bytes, then 7 each
    lines *= ecus < 1 ? 1 : ecus;
    return lines <= 15 ? lines : 0;
}

struct SupCtx { uint8_t base; uint8_t* map; bool hit; };

bool elmSupportedPids(const ElmReply& r, uint8_t base, uint8_t supported[32]) {
    SupCtx c{base, supported, false};
    elmForEachPid(r, [](uint8_t pid, const uint8_t* d, void* vp) {
        SupCtx* c = (SupCtx*)vp;
        if (pid != c->base) return;
        c->hit = true;
        for (int j = 0; j < 32; ++j) {
            if (d[j >> 3] & (0x80 >> (j & 7))) {
                int p = c->base + 1 + j;
                if (p <= 0xFF) c->map[p >> 3] |= (uint8_t)(0x80 >> (p & 7));
            }
        }
    }, &c);
    return c.hit;
}

void dtcFormat(uint8_t a, uint8_t b, char out[6]) {
    static const char sys[4] = {'P', 'C', 'B', 'U'};
    static const char hx[] = "0123456789ABCDEF";
    out[0] = sys[a >> 6];
    out[1] = hx[(a >> 4) & 0x3];
    out[2] = hx[a & 0xF];
    out[3] = hx[b >> 4];
    out[4] = hx[b & 0xF];
    out[5] = 0;
}

int elmParseDtcs(const ElmReply& r, uint8_t mode, bool isCan, Dtc* out, int cap) {
    int n = 0;
    const uint8_t sid = (uint8_t)(0x40 + mode);
    for (int m = 0; m < r.count; ++m) {
        const ElmMsg& msg = r.msg[m];
        if (msg.len < 1 || msg.d[0] != sid) continue;
        int i = 1;
        int pairs;
        if (isCan) {
            if (i >= msg.len) continue;
            pairs = msg.d[i++];
            int avail = (msg.len - i) / 2;
            if (pairs > avail) pairs = avail;
        } else {
            pairs = (msg.len - i) / 2;
        }
        for (int k = 0; k < pairs && n < cap; ++k, i += 2) {
            uint8_t a = msg.d[i], b = msg.d[i + 1];
            if (a == 0 && b == 0) continue;                // padding
            char code[6];
            dtcFormat(a, b, code);
            bool dup = false;                              // several ECUs may repeat
            for (int q = 0; q < n; ++q)
                if (out[q].kind == mode && strcmp(out[q].code, code) == 0) dup = true;
            if (dup) continue;
            memcpy(out[n].code, code, 6);
            out[n].kind = mode;
            ++n;
        }
    }
    return n;
}

bool elmHasService(const ElmReply& r, uint8_t sid) {
    for (int m = 0; m < r.count; ++m)
        if (r.msg[m].len >= 1 && r.msg[m].d[0] == sid) return true;
    return false;
}

struct MonCtx { bool hit; bool mil; uint8_t cnt; };

bool elmParseMonitorStatus(const ElmReply& r, bool& milOn, uint8_t& dtcCount) {
    MonCtx c{false, false, 0};
    elmForEachPid(r, [](uint8_t pid, const uint8_t* d, void* vp) {
        MonCtx* c = (MonCtx*)vp;
        if (pid != 0x01) return;
        c->hit = true;
        c->mil = c->mil || (d[0] & 0x80);
        c->cnt = (uint8_t)(c->cnt + (d[0] & 0x7F));   // sum over ECUs
    }, &c);
    if (c.hit) { milOn = c.mil; dtcCount = c.cnt; }
    return c.hit;
}

bool elmParseVoltage(const char* text, float& volts) {
    if (!text) return false;
    for (const char* p = text; *p; ++p) {
        if (isdigit((unsigned char)*p)) {
            char* end = nullptr;
            float v = strtof(p, &end);
            if (end && (*end == 'V' || *end == 'v') && v > 0.0f && v < 40.0f) {
                volts = v;
                return true;
            }
            p = end ? end : p;
            if (!*p) break;
        }
    }
    return false;
}

int elmParseProtocolNumber(const char* text) {
    if (!text) return 0;
    // Take the last non-empty line, so an echoed "ATDPN" is skipped.
    const char* last = nullptr;
    const char* p = text;
    while (*p) {
        while (*p == '\r' || *p == '\n' || *p == ' ' || *p == '>') ++p;
        if (!*p) break;
        last = p;
        while (*p && *p != '\r' && *p != '\n') ++p;
    }
    if (!last) return 0;
    char t[8]; size_t n = 0;
    for (p = last; *p && *p != '\r' && *p != '\n'; ++p) {
        char c = (char)toupper((unsigned char)*p);
        if (c == ' ' || c == '>') continue;
        if (hexVal(c) < 0 || n >= sizeof(t) - 1) return 0;
        t[n++] = c;
    }
    t[n] = 0;
    if (n == 2 && t[0] == 'A') return hexVal(t[1]);   // "A6" = auto, now 6
    if (n == 1) return hexVal(t[0]);
    return 0;
}

bool elmProtocolIsCan(int p) { return p >= 6 && p <= 9; }

const char* elmProtocolName(int p) {
    switch (p) {
        case 1:  return "J1850 PWM";
        case 2:  return "J1850 VPW";
        case 3:  return "ISO 9141-2";
        case 4:  return "KWP2000 5-baud";
        case 5:  return "KWP2000 fast";
        case 6:  return "CAN 11bit 500k";
        case 7:  return "CAN 29bit 500k";
        case 8:  return "CAN 11bit 250k";
        case 9:  return "CAN 29bit 250k";
        case 10: return "J1939";
        default: return "unknown";
    }
}

bool elmParseVersion(const char* text, char* out, size_t cap) {
    if (!text || !out || cap == 0) return false;
    const char* s = strstr(text, "ELM327");
    if (!s) {   // clones sometimes answer with something else; use first line
        s = text;
        while (*s == '\r' || *s == '\n' || *s == ' ') ++s;
    }
    size_t n = 0;
    while (s[n] && s[n] != '\r' && s[n] != '\n' && s[n] != '>' && n < cap - 1) ++n;
    memcpy(out, s, n);
    out[n] = 0;
    while (n > 0 && out[n - 1] == ' ') out[--n] = 0;
    return n > 0;
}
