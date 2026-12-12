#include "Obd.h"
#include "Config.h"
#include "Settings.h"
#include "LiveData.h"
#include "Transport.h"

namespace {

enum CmdType : uint8_t { CMD_DTC_READ, CMD_DTC_CLEAR, CMD_RAW };
struct Cmd { CmdType type; char text[48]; };

QueueHandle_t     s_queue = nullptr;
SemaphoreHandle_t s_lock = nullptr;

ObdStatus s_status;
DtcReport s_dtc;
String    s_raw;
uint32_t  s_rawSeq = 0;

volatile ChannelMask s_wanted = 0;
volatile bool s_perf = false;
volatile bool s_relink = false;

Transport* s_link = nullptr;
uint8_t  s_supported[32];
bool     s_supportedKnown = false;
uint8_t  s_miss[CH_COUNT];
uint32_t s_lastPoll[CH_COUNT];
bool     s_isCan = false, s_multiOk = false, s_countOk = false;
uint8_t  s_multiFail = 0;
int      s_timeouts = 0;
uint32_t s_rateCount = 0, s_rateT0 = 0;
uint32_t s_lastMon = 0, s_lastRv = 0;
char     s_buf[1024];
ElmReply s_reply;              // big; keep it off the task stack

struct Lock {
    Lock()  { xSemaphoreTake(s_lock, portMAX_DELAY); }
    ~Lock() { xSemaphoreGive(s_lock); }
};

void setState(ObdState st, const char* err = nullptr) {
    Lock l;
    s_status.state = st;
    if (err) strlcpy(s_status.error, err, sizeof s_status.error);
    else if (st == OBD_RUNNING) s_status.error[0] = 0;
}

ObdState curState() { Lock l; return s_status.state; }

// Send one command and collect the reply up to the '>' prompt.
bool elmCmd(const char* cmd, uint32_t timeoutMs) {
    s_buf[0] = 0;
    if (!s_link || !s_link->connected()) return false;
    while (s_link->available() > 0) s_link->read();      // drop stale bytes
    s_link->write((const uint8_t*)cmd, strlen(cmd));
    s_link->write((const uint8_t*)"\r", 1);
    size_t n = 0;
    uint32_t t0 = millis();
    while (millis() - t0 < timeoutMs) {
        int a = s_link->available();
        if (a <= 0) {
            if (!s_link->connected()) break;
            vTaskDelay(1);
            continue;
        }
        while (a-- > 0) {
            int c = s_link->read();
            if (c < 0) break;
            if (c == '>') { s_buf[n] = 0; return true; }
            if (c != 0 && n < sizeof(s_buf) - 1) s_buf[n++] = (char)c;
        }
    }
    s_buf[n] = 0;
    return false;
}

bool replyHasOk() { return strstr(s_buf, "OK") != nullptr; }

void closeLink() {
    if (s_link) {
        s_link->disconnect();
        delete s_link;
        s_link = nullptr;
    }
    s_supportedKnown = false;
}

void waitRetry() {
    uint32_t t0 = millis();
    while (millis() - t0 < ELM_RETRY_MS && !s_relink) vTaskDelay(pdMS_TO_TICKS(50));
}

bool elmInit() {
    bool ok = false;
    for (int i = 0; i < 2 && !ok; ++i) ok = elmCmd("ATZ", ELM_RESET_TIMEOUT_MS);
    if (!ok && !elmCmd("ATI", ELM_CMD_TIMEOUT_MS)) return false;
    char ver[24];
    if (elmParseVersion(s_buf, ver, sizeof ver)) { Lock l; strlcpy(s_status.elm, ver, sizeof s_status.elm); }
    vTaskDelay(pdMS_TO_TICKS(200));

    const char* must[] = {"ATE0", "ATL0", "ATS0", "ATH0"};
    for (const char* c : must) {
        if (!elmCmd(c, ELM_CMD_TIMEOUT_MS)) return false;
    }
    // Optional: not every clone knows these; ignore '?'.
    elmCmd("ATCAF1", ELM_CMD_TIMEOUT_MS);
    elmCmd(gSettings.fastPoll ? "ATAT2" : "ATAT1", ELM_CMD_TIMEOUT_MS);
    char sp[8];
    snprintf(sp, sizeof sp, "ATSP%X", gSettings.protocol);
    if (!elmCmd(sp, ELM_CMD_TIMEOUT_MS) || !replyHasOk()) return false;
    return true;
}

void readRange(uint8_t base) {
    char req[6];
    snprintf(req, sizeof req, "01%02X", base);
    if (elmCmd(req, ELM_CMD_TIMEOUT_MS * 2)) {
        elmParse(s_buf, s_reply);
        elmSupportedPids(s_reply, base, s_supported);
    }
}

bool ecuConnect() {
    memset(s_supported, 0, sizeof s_supported);
    s_supportedKnown = false;
    if (!elmCmd("0100", ELM_SEARCH_TIMEOUT_MS)) {
        setState(OBD_NO_ECU, "No reply to 0100");
        return false;
    }
    elmParse(s_buf, s_reply);
    if (!elmSupportedPids(s_reply, 0x00, s_supported)) {
        char e[48];
        snprintf(e, sizeof e, "%s - ignition on?", elmStatusName(s_reply.status));
        setState(OBD_NO_ECU, e);
        return false;
    }
    if (pidSupported(s_supported, 0x20)) readRange(0x20);
    if (pidSupported(s_supported, 0x40)) readRange(0x40);
    int proto = 0;
    if (elmCmd("ATDPN", ELM_CMD_TIMEOUT_MS)) proto = elmParseProtocolNumber(s_buf);
    s_isCan = elmProtocolIsCan(proto);
    s_multiOk = s_isCan && gSettings.fastPoll;
    s_countOk = gSettings.fastPoll;
    s_multiFail = 0;
    s_timeouts = 0;
    memset(s_miss, 0, sizeof s_miss);
    memset(s_lastPoll, 0, sizeof s_lastPoll);
    s_supportedKnown = true;
    {
        Lock l;
        s_status.protoNum = proto;
        strlcpy(s_status.protocol, elmProtocolName(proto), sizeof s_status.protocol);
        s_status.multiPid = s_multiOk;
    }
    return true;
}

uint32_t intervalFor(Channel ch) {
    if (s_perf) return 0;
    switch (kChannels[ch].poll) {
        case POLL_FAST: return 0;
        case POLL_MED:  return 250;
        default:        return 1000;
    }
}

bool pollable(Channel ch) {
    uint8_t pid = kChannels[ch].pid;
    if (pid == 0xFF) return false;
    if (!pidSupported(s_supported, pid)) return false;
    return s_miss[ch] < 5;
}

struct DecodeCtx { ChannelMask got; int n; uint32_t now; };

void onPid(uint8_t pid, const uint8_t* d, void* vp) {
    DecodeCtx* c = (DecodeCtx*)vp;
    Channel ch = pidToChannel(pid);
    if (ch == CH_COUNT) return;
    float v;
    if (!pidDecode(pid, d, v)) return;
    gLive.set(ch, v, c->now);
    c->got |= chBit(ch);
    c->n++;
}

void derive(uint32_t now, ChannelMask want) {
    if (want & chBit(CH_BOOST)) {
        ChannelValue map = gLive.get(CH_MAP);
        if (map.valid() && now - map.stamp < 1000) {
            ChannelValue baro = gLive.get(CH_BARO);
            float b = baro.valid() ? baro.value : 101.3f;
            gLive.set(CH_BOOST, map.value - b, now);
        }
    }
    bool rateFromPid = pidSupported(s_supported, 0x5E) && s_miss[CH_FUEL_RATE] < 5;
    if ((want & chBit(CH_FUEL_RATE)) && !rateFromPid) {
        ChannelValue maf = gLive.get(CH_MAF);
        if (maf.valid() && now - maf.stamp < 1500) gLive.set(CH_FUEL_RATE, fuelRateFromMaf(maf.value), now);
    }
    if (want & chBit(CH_ECONOMY)) {
        ChannelValue fr = gLive.get(CH_FUEL_RATE), sp = gLive.get(CH_SPEED);
        if (fr.valid() && sp.valid() && now - fr.stamp < 2000 && now - sp.stamp < 2000)
            gLive.set(CH_ECONOMY, economyL100(fr.value, sp.value), now);
    }
}

void onTimeout() {
    if (++s_timeouts >= ELM_MAX_TIMEOUTS || !s_link->connected()) {
        setState(OBD_LINK_FAIL, "Adapter stopped answering");
        closeLink();
    }
}

void pollOnce() {
    const uint32_t now = millis();
    ChannelMask want = s_perf ? (chBit(CH_SPEED) | chBit(CH_RPM)) : expandDependencies(s_wanted);

    // Battery voltage straight from the adapter, once a second.
    if ((want & chBit(CH_BATTERY)) && now - s_lastRv >= 1000) {
        s_lastRv = now;
        if (!elmCmd("ATRV", ELM_CMD_TIMEOUT_MS)) { onTimeout(); return; }
        float v;
        if (elmParseVoltage(s_buf, v)) gLive.set(CH_BATTERY, v, millis());
        return;
    }
    // MIL + DTC count every 10 s.
    if (!s_perf && now - s_lastMon >= 10000) {
        s_lastMon = now;
        if (!elmCmd("0101", ELM_CMD_TIMEOUT_MS)) { onTimeout(); return; }
        elmParse(s_buf, s_reply);
        bool mil; uint8_t cnt;
        if (elmParseMonitorStatus(s_reply, mil, cnt)) {
            Lock l;
            s_status.milKnown = true; s_status.milOn = mil; s_status.dtcCount = cnt;
        }
        return;
    }

    // Pick the most overdue channels (up to 6 per request on CAN).
    const int maxBatch = s_multiOk ? 6 : 1;
    Channel pick[6]; int32_t score[6]; int n = 0;
    for (int i = 0; i < CH_COUNT; ++i) {
        Channel ch = (Channel)i;
        if (!(want & chBit(ch)) || !pollable(ch)) continue;
        int32_t over = (int32_t)(now - s_lastPoll[ch]) - (int32_t)intervalFor(ch);
        if (over < 0) continue;
        if (n < maxBatch) { pick[n] = ch; score[n] = over; ++n; continue; }
        int worst = 0;
        for (int k = 1; k < n; ++k) if (score[k] < score[worst]) worst = k;
        if (over > score[worst]) { pick[worst] = ch; score[worst] = over; }
    }
    if (n == 0) { vTaskDelay(pdMS_TO_TICKS(4)); return; }

    char req[24] = "01";
    for (int k = 0; k < n; ++k) {
        char h[3];
        snprintf(h, sizeof h, "%02X", kChannels[pick[k]].pid);
        strlcat(req, h, sizeof req);
    }
    if (s_countOk) strlcat(req, "1", sizeof req);

    if (!elmCmd(req, ELM_CMD_TIMEOUT_MS)) { onTimeout(); return; }
    s_timeouts = 0;
    elmParse(s_buf, s_reply);

    if (s_reply.status == ElmStatus::Unknown && s_countOk) { s_countOk = false; return; }
    if (s_reply.status == ElmStatus::Unable) { setState(OBD_SEARCHING, "Car stopped answering"); return; }

    DecodeCtx ctx{0, 0, millis()};
    elmForEachPid(s_reply, onPid, &ctx);
    for (int k = 0; k < n; ++k) s_lastPoll[pick[k]] = now;

    const bool multiBroken = (n > 1 && ctx.n <= 1);
    if (n > 1) {
        if (multiBroken) {
            if (++s_multiFail >= 3) { s_multiOk = false; Lock l; s_status.multiPid = false; }
        } else s_multiFail = 0;
    }
    if (!multiBroken) {
        for (int k = 0; k < n; ++k) {
            if (ctx.got & chBit(pick[k])) s_miss[pick[k]] = 0;
            else if (s_miss[pick[k]] < 255) s_miss[pick[k]]++;
        }
    }
    s_rateCount += ctx.n;
    derive(ctx.now, want);
}

void storeRaw(const char* cmd, bool ok) {
    String r = String("> ") + cmd + "\n";
    String body = ok ? String(s_buf) : String(s_buf) + "\n(timeout)";
    body.replace("\r", "\n");
    while (body.indexOf("\n\n") >= 0) body.replace("\n\n", "\n");
    body.trim();
    r += body;
    Serial.println(r);
    Lock l;
    s_raw = r;
    ++s_rawSeq;
}

void doDtcRead() {
    static DtcReport rep;
    rep = DtcReport();
    ObdState st = curState();
    if (st != OBD_RUNNING) {
        strlcpy(rep.message, "No connection to the car", sizeof rep.message);
    } else {
        if (elmCmd("0101", 3000)) {
            elmParse(s_buf, s_reply);
            bool mil; uint8_t cnt;
            if (elmParseMonitorStatus(s_reply, mil, cnt)) { rep.milKnown = true; rep.milOn = mil; rep.milCount = cnt; }
        }
        const uint8_t modes[] = {0x03, 0x07, 0x0A};
        for (uint8_t m : modes) {
            char req[4];
            snprintf(req, sizeof req, "%02X", m);
            if (!elmCmd(req, 6000)) continue;
            elmParse(s_buf, s_reply);
            if (m == 0x03 && (s_reply.status == ElmStatus::Ok || s_reply.status == ElmStatus::NoData)) rep.ok = true;
            rep.count += elmParseDtcs(s_reply, m, s_isCan, rep.codes + rep.count, MAX_DTCS - rep.count);
        }
        if (!rep.ok) strlcpy(rep.message, "Could not read codes", sizeof rep.message);
        else if (rep.count == 0) strlcpy(rep.message, "No trouble codes", sizeof rep.message);
        else snprintf(rep.message, sizeof rep.message, "%d code%s", rep.count, rep.count == 1 ? "" : "s");
        if (rep.milKnown) { Lock l; s_status.milKnown = true; s_status.milOn = rep.milOn; s_status.dtcCount = rep.milCount; }
    }
    Lock l;
    uint32_t seq = s_dtc.seq;
    s_dtc = rep;
    s_dtc.seq = seq + 1;
    s_dtc.busy = false;
}

void doDtcClear() {
    if (curState() != OBD_RUNNING) {
        Lock l; strlcpy(s_dtc.message, "No connection to the car", sizeof s_dtc.message);
        s_dtc.busy = false; s_dtc.seq++;
        return;
    }
    bool ok = elmCmd("04", 8000);
    elmParse(s_buf, s_reply);
    bool acked = false;
    for (int i = 0; i < s_reply.count; ++i)
        for (int k = 0; k < s_reply.msg[i].len; ++k) if (s_reply.msg[i].d[k] == 0x44) acked = true;
    doDtcRead();
    Lock l;
    if (!ok || !acked) strlcpy(s_dtc.message, "Clear refused (engine running?)", sizeof s_dtc.message);
    else if (s_dtc.count == 0) strlcpy(s_dtc.message, "Codes cleared", sizeof s_dtc.message);
}

void processCommands() {
    Cmd c;
    while (xQueueReceive(s_queue, &c, 0) == pdTRUE) {
        switch (c.type) {
            case CMD_RAW: {
                bool ok = s_link && s_link->connected() && elmCmd(c.text, 5000);
                if (!s_link || !s_link->connected()) strlcpy(s_buf, "link down", sizeof s_buf);
                storeRaw(c.text, ok);
                break;
            }
            case CMD_DTC_READ:  doDtcRead();  break;
            case CMD_DTC_CLEAR: doDtcClear(); break;
        }
    }
}

void obdTask(void*) {
    uint8_t curLink = 0xFF;
    for (;;) {
        if (s_relink) {
            s_relink = false;
            closeLink();
            curLink = 0xFF;
        }
        if (!s_link || curLink != gSettings.link) {
            closeLink();
            curLink = gSettings.link;
            s_link = transportCreate(curLink);
            Lock l;
            s_status = ObdStatus();
            strlcpy(s_status.link, s_link->name(), sizeof s_status.link);
            strlcpy(s_status.detail, s_link->detail().c_str(), sizeof s_status.detail);
            s_status.state = OBD_LINKING;
        }

        switch (curState()) {
            case OBD_LINKING:
            case OBD_LINK_FAIL:
                setState(OBD_LINKING);
                if (s_link->connect(ELM_LINK_TIMEOUT_MS)) {
                    setState(OBD_INIT);
                } else {
                    setState(OBD_LINK_FAIL, s_link->error());
                    waitRetry();
                }
                break;

            case OBD_INIT:
                if (elmInit()) setState(OBD_SEARCHING);
                else {
                    setState(OBD_LINK_FAIL, "Adapter not responding to AT");
                    s_link->disconnect();
                    waitRetry();
                }
                break;

            case OBD_SEARCHING:
            case OBD_NO_ECU:
                processCommands();
                if (!s_link->connected()) { setState(OBD_LINK_FAIL, "Link lost"); break; }
                if (ecuConnect()) {
                    setState(OBD_RUNNING);
                } else {
                    if (elmCmd("ATRV", ELM_CMD_TIMEOUT_MS)) {     // still show battery
                        float v;
                        if (elmParseVoltage(s_buf, v)) gLive.set(CH_BATTERY, v, millis());
                    }
                    waitRetry();
                }
                break;

            case OBD_RUNNING:
                processCommands();
                if (!s_link) break;
                pollOnce();
                if (s_link && !s_link->connected()) setState(OBD_LINK_FAIL, "Link lost");
                break;
        }
        if (!s_link) { setState(OBD_LINK_FAIL); }

        uint32_t now = millis();
        if (now - s_rateT0 >= 1000) {
            float r = s_rateCount * 1000.0f / (now - s_rateT0);
            s_rateCount = 0;
            s_rateT0 = now;
            Lock l;
            s_status.rate = r;
        }
    }
}

} // namespace

void obdBegin() {
    s_lock = xSemaphoreCreateMutex();
    s_queue = xQueueCreate(6, sizeof(Cmd));
#if CONFIG_FREERTOS_UNICORE
    xTaskCreate(obdTask, "obd", 8192, nullptr, 2, nullptr);
#else
    xTaskCreatePinnedToCore(obdTask, "obd", 8192, nullptr, 2, nullptr, 0);
#endif
}

void obdSetWanted(ChannelMask m, bool perf) { s_wanted = m; s_perf = perf; }
void obdRelink() { s_relink = true; }

ObdStatus obdStatus() { Lock l; return s_status; }

const char* obdStateName(ObdState s) {
    switch (s) {
        case OBD_LINKING:   return "Connecting";
        case OBD_LINK_FAIL: return "No adapter";
        case OBD_INIT:      return "Adapter init";
        case OBD_SEARCHING: return "Searching ECU";
        case OBD_NO_ECU:    return "No ECU";
        case OBD_RUNNING:   return "Live";
    }
    return "?";
}

bool obdChannelSupported(Channel ch) {
    if (!s_supportedKnown) return true;
    switch (ch) {
        case CH_BATTERY: return true;
        case CH_BOOST:   return pidSupported(s_supported, 0x0B);
        case CH_FUEL_RATE:
            return pidSupported(s_supported, 0x5E) || pidSupported(s_supported, 0x10);
        case CH_ECONOMY:
            return (pidSupported(s_supported, 0x5E) || pidSupported(s_supported, 0x10)) &&
                   pidSupported(s_supported, 0x0D);
        default: {
            uint8_t pid = kChannels[ch].pid;
            return pid != 0xFF && pidSupported(s_supported, pid) && s_miss[ch] < 5;
        }
    }
}

static void enqueue(CmdType t, const char* text = "") {
    Cmd c;
    c.type = t;
    strlcpy(c.text, text, sizeof c.text);
    xQueueSend(s_queue, &c, 0);
}

void obdReadDtcs()  { { Lock l; s_dtc.busy = true; } enqueue(CMD_DTC_READ); }
void obdClearDtcs() { { Lock l; s_dtc.busy = true; } enqueue(CMD_DTC_CLEAR); }
void obdDtcReport(DtcReport& out) { Lock l; out = s_dtc; }
void obdRaw(const char* cmd) { enqueue(CMD_RAW, cmd); }

String obdRawReply(uint32_t* seq) {
    Lock l;
    if (seq) *seq = s_rawSeq;
    return s_raw;
}
