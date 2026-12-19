#include "Ssm.h"
#if HAS_SSM
#include "SsmProto.h"
#include "LiveData.h"

namespace {

HardwareSerial& U = Serial2;
enum Mode : uint8_t { M_CLOSED, M_SSM1, M_SSM2 };
Mode s_mode = M_CLOSED;

ChannelMask    s_sup = 0;
uint8_t        s_flags[128];             // SSM2 capability bytes from the init reply
ssm2::InitInfo s_info{};
ssm1::MapEntry s_map[16];
int            s_mapN = 0;
int            s_next = 0;               // SSM1 round-robin position
uint8_t        s_romId1[3] = {0, 0, 0};  // SSM1 ROM ID (0 = unknown)
uint8_t        s_rx[600];
size_t         s_rxLen = 0;

void idlePins() {
    // RX pins have external pull-ups; TX pins idle high (= UART idle) so a
    // buffer input never floats and the K-line stays released.
    pinMode(PIN_SSM1_RX, INPUT);
    pinMode(PIN_SSM2_RX, INPUT);
    pinMode(PIN_SSM1_TX, INPUT_PULLUP);
    pinMode(PIN_SSM2_TX, INPUT_PULLUP);
}

void openMode(Mode m) {
    if (s_mode == m) return;
    if (s_mode != M_CLOSED) U.end();
    idlePins();
    U.setRxBufferSize(1024);
    if (m == M_SSM2) U.begin(4800, SERIAL_8N1, PIN_SSM2_RX, PIN_SSM2_TX);
    else             U.begin(1953, SERIAL_8E1, PIN_SSM1_RX, PIN_SSM1_TX);
    s_mode = m;
    delay(20);
    while (U.available() > 0) U.read();
}

void drain() { while (U.available() > 0) U.read(); }

// ── SSM2 ──────────────────────────────────────────────────────────────────
// Send one request; returns the reply payload length (command byte first), or -1.
int ssm2Request(const uint8_t* payload, size_t n, const uint8_t** reply, uint32_t timeoutMs) {
    static uint8_t pkt[ssm2::MAX_PACKET];
    if (n > 255) return -1;
    drain();
    size_t len = ssm2::buildPacket(ssm2::ECU, payload, n, pkt);
    U.write(pkt, len);
    s_rxLen = 0;
    uint32_t t0 = millis();
    while (millis() - t0 < timeoutMs) {
        bool fresh = false;
        while (U.available() > 0 && s_rxLen < sizeof s_rx) { s_rx[s_rxLen++] = (uint8_t)U.read(); fresh = true; }
        if (fresh) {
            // The K-line transceiver echoes our request first. Skip it, so
            // request bytes that happen to look like a reply header (raw reads
            // of odd addresses) can't be mistaken for one.
            size_t skip = 0;
            size_t cmp = s_rxLen < len ? s_rxLen : len;
            if (memcmp(s_rx, pkt, cmp) == 0) {
                if (s_rxLen < len) { vTaskDelay(1); continue; }   // echo still arriving
                skip = len;
            }
            size_t dl = 0;
            int r = ssm2::findResponse(s_rx + skip, s_rxLen - skip, ssm2::ECU, reply, &dl);
            if (r > 0) return (int)dl;
            if (r < 0) return -1;                          // checksum error
        }
        vTaskDelay(1);
    }
    return -1;
}

bool ssm2Connect(SsmInfo& info) {
    openMode(M_SSM2);
    const uint8_t bf = 0xBF;
    const uint8_t* d;
    for (int attempt = 0; attempt < 2; ++attempt) {
        int n = ssm2Request(&bf, 1, &d, 1200);
        ssm2::InitInfo ii;
        if (n > 0 && ssm2::parseInit(d, (size_t)n, ii)) {
            info.ssm2 = true;
            snprintf(info.romId, sizeof info.romId, "ROM %02X%02X%02X%02X%02X",
                     ii.romId[0], ii.romId[1], ii.romId[2], ii.romId[3], ii.romId[4]);
            info.supported = ssm2::supported(ii);
            size_t nf = ii.nflags < sizeof s_flags ? ii.nflags : sizeof s_flags;
            memcpy(s_flags, ii.flags, nf);
            s_info = ii;
            s_info.flags = s_flags;
            s_info.nflags = nf;
            return true;
        }
        delay(200);
    }
    return false;
}

struct GotCtx { ChannelMask got; uint32_t now; };
void onValue(Channel ch, float v, void* p) {
    GotCtx* c = (GotCtx*)p;
    gLive.set(ch, v, c->now);
    c->got |= chBit(ch);
}

ChannelMask ssm2Poll(ChannelMask due, ChannelMask* asked) {
    uint8_t payload[2 + 3 * 40];
    Channel order[32];
    int n = 0;
    size_t len = ssm2::buildRead(due, s_sup, payload, sizeof payload, order, &n);
    *asked = 0;
    if (!len) return 0;
    for (int i = 0; i < n; ++i) *asked |= chBit(order[i]);
    if (*asked & chBit(CH_BATTERY)) *asked |= chBit(CH_ECU_VOLT);
    const uint8_t* d;
    int rn = ssm2Request(payload, len, &d, SSM2_REPLY_TIMEOUT_MS);
    if (rn <= 0) return 0;
    GotCtx c{0, millis()};
    ssm2::decodeRead(d, (size_t)rn, order, n, onValue, &c);
    return c.got;
}

// ── SSM1 ──────────────────────────────────────────────────────────────────
void s1Collect() {
    while (U.available() > 0) {
        if (s_rxLen == sizeof s_rx) {                      // keep the newest half
            memmove(s_rx, s_rx + sizeof s_rx / 2, sizeof s_rx / 2);
            s_rxLen = sizeof s_rx / 2;
        }
        s_rx[s_rxLen++] = (uint8_t)U.read();
    }
}

// Point the ECU at addr and wait for its stream to confirm a value.
bool ssm1Read(uint16_t addr, uint8_t& data, uint32_t timeoutMs) {
    uint8_t cmd[4];
    ssm1::readCmd(addr, cmd);
    drain();
    U.write(cmd, 4);
    s_rxLen = 0;
    uint32_t t0 = millis();
    while (millis() - t0 < timeoutMs) {
        s1Collect();
        if (ssm1::findFrame(s_rx, s_rxLen, addr, data)) return true;
        vTaskDelay(2);
    }
    return false;
}

bool ssm1Connect(const char* map, SsmInfo& info, char* err, size_t errLen) {
    openMode(M_SSM1);
    U.write(ssm1::STOP, 4);
    delay(60);
    drain();
    uint8_t d;
    if (!ssm1Read(0x8000, d, 800)) return false;            // ECU streaming = it's there
    U.write(ssm1::ROMID, 4);                                // only works while streaming
    s_rxLen = 0;
    uint8_t id[3];
    bool haveId = false;
    uint32_t t0 = millis();
    while (millis() - t0 < 700 && !haveId) {
        s1Collect();
        haveId = ssm1::findRomId(s_rx, s_rxLen, id, 0x8000);
        vTaskDelay(5);
    }
    U.write(ssm1::STOP, 4);
    delay(40);
    drain();
    info.ssm2 = false;
    if (haveId) snprintf(info.romId, sizeof info.romId, "ROM %02X%02X%02X", id[0], id[1], id[2]);
    else strlcpy(info.romId, "ROM ID ?", sizeof info.romId);
    if (haveId) memcpy(s_romId1, id, 3); else memset(s_romId1, 0, 3);
    // Your own ssm1_map wins; otherwise a built-in map for a known ROM ID.
    s_mapN = ssm1::parseMap(map, s_map, sizeof s_map / sizeof s_map[0]);
    if (!s_mapN && haveId) {
        const char* nm = "";
        s_mapN = ssm1::builtinMap(id, s_map, sizeof s_map / sizeof s_map[0], &nm);
        if (s_mapN) strlcpy(info.mapName, nm, sizeof info.mapName);
    }
    s_next = 0;
    info.supported = 0;
    for (int i = 0; i < s_mapN; ++i) info.supported |= chBit(s_map[i].ch);
    if (!s_mapN) snprintf(err, errLen, "Unknown SSM1 ECU: set ssm1_map");
    return true;
}

ChannelMask ssm1Poll(ChannelMask due, ChannelMask* asked) {
    *asked = 0;
    // SSM1 reads one address at a time, so a long map would leave rpm and
    // speed (tacho, shift light) seconds old. Every other read goes to them.
    static bool priTurn = false;
    static int  priNext = 0;
    const ChannelMask pri = chBit(CH_RPM) | chBit(CH_SPEED);
    priTurn = !priTurn;
    int pick = -1;
    if (priTurn && (due & pri)) {
        for (int k = 0; k < s_mapN && pick < 0; ++k) {
            int i = (priNext + k) % s_mapN;
            if (due & pri & chBit(s_map[i].ch)) { pick = i; priNext = (i + 1) % s_mapN; }
        }
    }
    for (int k = 0; k < s_mapN && pick < 0; ++k) {
        int i = (s_next + k) % s_mapN;
        if (due & chBit(s_map[i].ch)) { pick = i; s_next = (i + 1) % s_mapN; }
    }
    if (pick >= 0) {
        const ssm1::MapEntry& e = s_map[pick];
        *asked = chBit(e.ch);
        uint8_t raw;
        if (!ssm1Read(e.addr, raw, SSM1_FRAME_TIMEOUT_MS)) return 0;
        gLive.set(e.ch, raw * e.scale + e.offset, millis());
        return chBit(e.ch);
    }
    return 0;
}

} // namespace

bool ssmConnect(uint8_t select, const char* map, SsmInfo& info, char* err, size_t errLen) {
    err[0] = 0;
    info = SsmInfo();
    bool ok = false;
    if (select != SSMSEL_1) ok = ssm2Connect(info);
    if (!ok && select != SSMSEL_2) ok = ssm1Connect(map, info, err, errLen);
    if (!ok) {
        snprintf(err, errLen, select == SSMSEL_2 ? "No SSM2 reply - ignition on?"
                            : select == SSMSEL_1 ? "No SSM1 reply - ignition on?"
                            : "No SSM1/SSM2 reply - ignition on?");
        ssmClose();
        return false;
    }
    s_sup = info.supported;
    return true;
}

ChannelMask ssmPoll(ChannelMask due, ChannelMask* asked) {
    if (s_mode == M_SSM2) return ssm2Poll(due, asked);
    if (s_mode == M_SSM1) return ssm1Poll(due, asked);
    *asked = 0;
    return 0;
}

String ssmRawRead(const char* args) {
    if (s_mode == M_CLOSED) return "(no SSM connection)";
    uint32_t addr[16];
    int n = 0;
    const char* p = args;
    while (*p && n < 16) {
        while (*p && !isxdigit((unsigned char)*p)) {
            if (!strncasecmp(p, "read", 4)) p += 4; else ++p;
        }
        if (!*p) break;
        char* end;
        unsigned long a = strtoul(p, &end, 16);
        if (end == p) break;
        p = end;
        addr[n++] = (uint32_t)a;
    }
    if (!n) return "usage: <hex address> [more...]   e.g. 1338 1336 or 0E 0F";
    String out;
    if (s_mode == M_SSM2) {
        uint8_t payload[2 + 3 * 16];
        size_t len = 0;
        payload[len++] = 0xA8;
        payload[len++] = 0x00;
        for (int i = 0; i < n; ++i) {
            payload[len++] = (uint8_t)(addr[i] >> 16);
            payload[len++] = (uint8_t)(addr[i] >> 8);
            payload[len++] = (uint8_t)addr[i];
        }
        const uint8_t* d;
        int rn = ssm2Request(payload, len, &d, 800);
        if (rn <= 0 || d[0] != 0xE8) return "(no reply)";
        for (int i = 0; i < n && 1 + i < rn; ++i) {
            char b[20];
            snprintf(b, sizeof b, "%s%06lX=%02X", i ? " " : "", (unsigned long)addr[i], d[1 + i]);
            out += b;
        }
        return out;
    }
    for (int i = 0; i < n; ++i) {
        uint8_t v;
        char b[20];
        if (addr[i] > 0xFFFF) snprintf(b, sizeof b, "%s%lX=bad", i ? " " : "", (unsigned long)addr[i]);
        else if (ssm1Read((uint16_t)addr[i], v, 800)) snprintf(b, sizeof b, "%s%04lX=%02X", i ? " " : "", (unsigned long)addr[i], v);
        else snprintf(b, sizeof b, "%s%04lX=--", i ? " " : "", (unsigned long)addr[i]);
        out += b;
    }
    return out;
}

// Read a list of addresses with A8, in chunks small enough for one packet.
bool ssm2ReadList(const uint32_t* addrs, int n, uint8_t* vals) {
    const int CHUNK = 40;
    for (int base = 0; base < n; base += CHUNK) {
        int m = n - base < CHUNK ? n - base : CHUNK;
        uint8_t payload[2 + 3 * CHUNK];
        size_t len = 0;
        payload[len++] = 0xA8;
        payload[len++] = 0x00;
        for (int i = 0; i < m; ++i) {
            uint32_t a = addrs[base + i];
            payload[len++] = (uint8_t)(a >> 16);
            payload[len++] = (uint8_t)(a >> 8);
            payload[len++] = (uint8_t)a;
        }
        const uint8_t* d;
        int rn = ssm2Request(payload, len, &d, 1500);
        if (rn < 1 + m || d[0] != 0xE8) return false;
        memcpy(vals + base, d + 1, m);
    }
    return true;
}

bool ssmIsSsm2() { return s_mode == M_SSM2; }

int ssmReadDtcs(Dtc* out, int cap) {
    if (s_mode == M_SSM1) {
        uint16_t a[16];
        uint8_t v[16];
        int n = ssm1::dtcAddresses(s_romId1, a, 16);
        if (!n) return -2;
        for (int i = 0; i < n; ++i)
            if (!ssm1Read(a[i], v[i], 800)) return -1;
        U.write(ssm1::STOP, 4);
        return ssm1::decodeDtcs(s_romId1, a, v, n, out, cap);
    }
    if (s_mode != M_SSM2) return -1;
    static uint32_t addrs[200];
    static uint8_t vals[200];
    int n = ssm2::dtcAddresses(s_info, addrs, 200);
    if (n == 0) return 0;
    if (!ssm2ReadList(addrs, n, vals)) return -1;
    return ssm2::decodeDtcs(s_info, addrs, vals, n, out, cap);
}

bool ssmClearMemory() {
    if (s_mode != M_SSM2) return false;
    uint8_t payload[5];
    size_t len = ssm2::buildClearMemory(payload);
    const uint8_t* d;
    int rn = ssm2Request(payload, len, &d, 1500);
    return rn >= 1 && d[0] == 0xF8;
}

String ssmSwitchText() {
    if (s_mode != M_SSM2) return "(switches: SSM2 only)";
    uint32_t addrs[16];
    int na = 0;
    for (int i = 0; i < ssm2::kNSwitches; ++i) {
        const auto& s = ssm2::kSwitches[i];
        if (!ssm2::switchSupported(s_info, s)) continue;
        bool have = false;
        for (int k = 0; k < na; ++k) if (addrs[k] == s.addr) have = true;
        if (!have && na < 16) addrs[na++] = s.addr;
    }
    if (!na) return "(the ECU reports no switches)";
    uint8_t vals[16];
    if (!ssm2ReadList(addrs, na, vals)) return "(no reply)";
    String out;
    for (int i = 0; i < ssm2::kNSwitches; ++i) {
        const auto& s = ssm2::kSwitches[i];
        if (!ssm2::switchSupported(s_info, s)) continue;
        for (int k = 0; k < na; ++k) {
            if (addrs[k] != s.addr) continue;
            out += s.name;
            out += ssm2::switchOn(s, vals[k]) ? ": ON\n" : ": off\n";
        }
    }
    return out;
}

void ssmClose() {
    if (s_mode == M_SSM1) { U.write(ssm1::STOP, 4); U.flush(); }
    if (s_mode != M_CLOSED) U.end();
    s_mode = M_CLOSED;
    idlePins();
    s_sup = 0;
    s_mapN = 0;
}

#endif // HAS_SSM
