#include "Obd.h"
#include "Config.h"
#include "Settings.h"
#include "LiveData.h"
#include "Transport.h"
#include "Net.h"
#include "Ssm.h"

namespace {

enum CmdType : uint8_t { CMD_DTC_READ, CMD_DTC_CLEAR, CMD_RAW };
struct Cmd { CmdType type; char text[48]; };
enum CmdResult : uint8_t { CR_OK, CR_TIMEOUT, CR_STOPPED, CR_NOLINK };

QueueHandle_t     s_queue = nullptr;
SemaphoreHandle_t s_lock = nullptr;

ObdStatus s_status;
DtcReport s_dtc;
String    s_raw;
uint32_t  s_rawSeq = 0;

ChannelMask s_wanted = 0;           // 64-bit: written by the UI task, read here -> s_wantMux
portMUX_TYPE s_wantMux = portMUX_INITIALIZER_UNLOCKED;
ChannelMask wantedNow() {
    portENTER_CRITICAL(&s_wantMux);
    ChannelMask m = s_wanted;
    portEXIT_CRITICAL(&s_wantMux);
    return m;
}
volatile bool s_perf = false;
volatile bool s_relink = false;

Transport* s_link = nullptr;
uint8_t  s_bootLink = LINK_WIFI;   // Bluetooth on/off can only change with a reboot
uint8_t  s_supported[32];
volatile bool s_supportedKnown = false;
uint8_t  s_miss[CH_COUNT];
uint32_t s_lastPoll[CH_COUNT];
bool     s_isCan = false, s_multiOk = false, s_countOk = false;
bool     s_multiBanned = false;          // multi-PID failed on this link: stays off across reconnects
uint8_t  s_ecuCount = 1;           // ECUs that answered 0100 (for the "expected responses" digit)
uint8_t  s_multiFail = 0, s_countStrikes = 0, s_silent = 0;
int      s_timeouts = 0;
uint32_t s_lastGood = 0;           // last time any PID decoded
uint32_t s_missClearAt = 0;
uint32_t s_rateCount = 0, s_rateT0 = 0;
uint32_t s_lastMon = 0, s_lastRv = 0;
char     s_buf[1024];
ElmReply s_reply;                  // big; keep it off the task stack
volatile bool s_ssmMode = false;   // talking Subaru SSM directly (no ELM327)
ChannelMask   s_ssmSup = 0;

struct Lock {
    Lock()  { xSemaphoreTake(s_lock, portMAX_DELAY); }
    ~Lock() { xSemaphoreGive(s_lock); }
};

void disableMulti() {
    s_multiOk = false;
    s_multiBanned = true;
    Lock l;
    s_status.multiPid = false;
}

// "Never polled": far enough back that every channel is due, without the
// signed age going negative once millis() passes 2^31 (~24.8 days).
void resetPollTimes() {
    const uint32_t past = millis() - 0x10000000u;
    for (auto& t : s_lastPoll) t = past;
}

void setState(ObdState st, const char* err = nullptr) {
    Lock l;
    s_status.state = st;
    if (err) strlcpy(s_status.error, err, sizeof s_status.error);
    else if (st == OBD_RUNNING) s_status.error[0] = 0;
}

ObdState curState() { Lock l; return s_status.state; }

// Read and discard until the line has been quiet for quietMs (max maxMs).
void drainQuiet(uint32_t quietMs, uint32_t maxMs) {
    uint32_t t0 = millis(), last = millis();
    while (millis() - t0 < maxMs && s_link && s_link->connected()) {
        if (s_link->available() > 0) { s_link->read(); last = millis(); continue; }
        if (millis() - last >= quietMs) return;
        vTaskDelay(1);
    }
}

// After a timeout or an interrupted command: wait for the adapter's '>'
// prompt (it may still be busy), then for silence, so the next command is
// not swallowed as an "interrupt" character and replies stay in step.
void resync() {
    uint32_t t0 = millis();
    while (millis() - t0 < 2500 && s_link && s_link->connected()) {
        if (s_link->available() > 0) {
            if (s_link->read() == '>') break;
        } else vTaskDelay(1);
    }
    drainQuiet(60, 400);
}

// Send one command and collect the reply up to the '>' prompt.
CmdResult elmTx(const char* cmd, uint32_t timeoutMs) {
    s_buf[0] = 0;
    if (!s_link || !s_link->connected()) return CR_NOLINK;
    if (s_link->available() > 0) drainQuiet(15, 150);    // stray bytes from a late reply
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
            if (c == '>') {
                s_buf[n] = 0;
                if (strstr(s_buf, "STOPPED")) { drainQuiet(60, 400); return CR_STOPPED; }
                return CR_OK;
            }
            if (c != 0 && n < sizeof(s_buf) - 1) s_buf[n++] = (char)c;
        }
    }
    s_buf[n] = 0;
    resync();
    return CR_TIMEOUT;
}

bool elmCmd(const char* cmd, uint32_t timeoutMs) { return elmTx(cmd, timeoutMs) == CR_OK; }

bool replyHasOk() { return strstr(s_buf, "OK") != nullptr; }

void closeLink() {
    s_supportedKnown = false;
    if (s_link) {
        s_link->disconnect();
        delete s_link;
        s_link = nullptr;
    }
}

void processCommands();

void waitRetry() {
    uint32_t t0 = millis();
    uint32_t wait = ELM_RETRY_MS;
    // Retrying a Wi-Fi join makes the radio leave the hotspot's channel; back
    // off while a phone is connected to the setup hotspot.
    if (gSettings.link == LINK_WIFI && netApClients() > 0) wait = 20000;
    while (millis() - t0 < wait && !s_relink) {
        processCommands();
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

bool elmInit() {
    drainQuiet(50, 500);
    bool ok = false;
    for (int i = 0; i < 2 && !ok; ++i) ok = elmCmd("ATZ", ELM_RESET_TIMEOUT_MS) && strstr(s_buf, "ELM");
    if (!ok) {
        vTaskDelay(pdMS_TO_TICKS(300));
        if (!elmCmd("ATI", ELM_CMD_TIMEOUT_MS)) return false;
    }
    char ver[24];
    if (elmParseVersion(s_buf, ver, sizeof ver)) { Lock l; strlcpy(s_status.elm, ver, sizeof s_status.elm); }
    vTaskDelay(pdMS_TO_TICKS(200));
    drainQuiet(30, 300);

    const char* must[] = {"ATE0", "ATL0", "ATS0", "ATH0"};
    for (const char* c : must) {
        if (!elmCmd(c, ELM_CMD_TIMEOUT_MS)) return false;
    }
    // Optional: not every clone knows these; ignore '?'.
    elmCmd("ATCAF1", ELM_CMD_TIMEOUT_MS);
    elmCmd(gSettings.fastPoll ? "ATAT2" : "ATAT1", ELM_CMD_TIMEOUT_MS);
    // ATSP writes the adapter's EEPROM; for a fixed protocol use "try protocol".
    char sp[8];
    if (gSettings.protocol == 0) strlcpy(sp, "ATSP0", sizeof sp);
    else snprintf(sp, sizeof sp, "ATTP%X", gSettings.protocol);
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
    s_supportedKnown = false;
    memset(s_supported, 0, sizeof s_supported);
    elmCmd("ATE0", ELM_CMD_TIMEOUT_MS);            // in case the adapter reset itself
    CmdResult cr = elmTx("0100", ELM_SEARCH_TIMEOUT_MS);
    if (cr != CR_OK) {
        setState(OBD_NO_ECU, cr == CR_NOLINK ? "Link lost" : "No reply to 0100");
        return false;
    }
    elmParse(s_buf, s_reply);
    if (!elmSupportedPids(s_reply, 0x00, s_supported)) {
        char e[48];
        snprintf(e, sizeof e, "%s - ignition on?", elmStatusName(s_reply.status));
        setState(OBD_NO_ECU, e);
        return false;
    }
    int ecus = 0;
    for (int i = 0; i < s_reply.count; ++i)
        if (s_reply.msg[i].len >= 2 && s_reply.msg[i].d[0] == 0x41 && s_reply.msg[i].d[1] == 0x00) ++ecus;
    s_ecuCount = (uint8_t)(ecus < 1 ? 1 : ecus > 9 ? 9 : ecus);

    if (pidSupported(s_supported, 0x20)) readRange(0x20);
    if (pidSupported(s_supported, 0x40)) readRange(0x40);
    int proto = 0;
    if (elmCmd("ATDPN", ELM_CMD_TIMEOUT_MS)) proto = elmParseProtocolNumber(s_buf);
    if (proto == 0 && elmCmd("ATDP", ELM_CMD_TIMEOUT_MS) &&
        (strstr(s_buf, "15765") || strstr(s_buf, "CAN"))) proto = 6;   // CAN, exact variant unknown
    s_isCan = elmProtocolIsCan(proto);
    s_multiOk = s_isCan && gSettings.fastPoll && !s_multiBanned;
    s_countOk = gSettings.fastPoll;
    s_multiFail = s_countStrikes = s_silent = 0;
    s_timeouts = 0;
    s_lastGood = millis();
    s_missClearAt = millis() + 60000;
    memset(s_miss, 0, sizeof s_miss);
    resetPollTimes();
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
    if (s_perf && (ch == CH_SPEED || ch == CH_RPM)) return 0;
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

// Fuel trims 06-09 may come back in a 2-byte (bank 1 + bank 3) form, which
// would throw off the parsing of anything after them in a multi-PID reply.
bool variableLength(uint8_t pid) { return pid >= 0x06 && pid <= 0x09; }

struct DecodeCtx { ChannelMask req; ChannelMask got; int n; uint32_t now; };

void onPid(uint8_t pid, const uint8_t* d, void* vp) {
    DecodeCtx* c = (DecodeCtx*)vp;
    Channel ch = pidToChannel(pid);
    if (ch == CH_COUNT) return;
    if (!(c->req & chBit(ch))) return;           // not what we asked for: stale/misaligned reply
    if (c->got & chBit(ch)) return;              // second ECU repeating the same PID
    float v;
    if (!pidDecode(pid, d, v)) return;
    gLive.set(ch, v, c->now);
    c->got |= chBit(ch);
    c->n++;
}

bool recent(const ChannelValue& v, uint32_t now, uint32_t ms) {
    return v.valid() && (int32_t)(now - v.stamp) < (int32_t)ms;
}

void derive(uint32_t now, ChannelMask want) {
    // Boost from MAP - baro, unless the Subaru ECU reports it directly.
    const bool directBoost = s_ssmMode && (s_ssmSup & chBit(CH_BOOST));
    if ((want & chBit(CH_BOOST)) && !directBoost) {
        ChannelValue map = gLive.get(CH_MAP);
        if (recent(map, now, 1000)) {
            ChannelValue baro = gLive.get(CH_BARO);
            float b = baro.valid() ? baro.value : 101.3f;
            gLive.set(CH_BOOST, map.value - b, now);
        }
    }
    bool rateFromPid = pidSupported(s_supported, 0x5E) && s_miss[CH_FUEL_RATE] < 5;
    if ((want & chBit(CH_FUEL_RATE)) && !rateFromPid) {
        ChannelValue maf = gLive.get(CH_MAF);
        if (recent(maf, now, 1500)) gLive.set(CH_FUEL_RATE, fuelRateFromMaf(maf.value), now);
    }
    if (want & chBit(CH_ECONOMY)) {
        ChannelValue fr = gLive.get(CH_FUEL_RATE), sp = gLive.get(CH_SPEED);
        if (recent(fr, now, 2000) && recent(sp, now, 2000))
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
    ChannelMask want;
    if (s_perf) {
        // Speed as fast as possible; keep the alarm channels alive slowly.
        want = chBit(CH_SPEED) | chBit(CH_RPM) | chBit(CH_COOLANT) | chBit(CH_OIL_TEMP) | chBit(CH_BATTERY);
    } else {
        ChannelMask direct = wantedNow();
        want = expandDependencies(direct);
        // MAF is only needed for fuel rate when the car lacks PID 5E.
        if (!(direct & chBit(CH_MAF)) && pidSupported(s_supported, 0x5E) && s_miss[CH_FUEL_RATE] < 5)
            want &= ~chBit(CH_MAF);
    }

    // Give channels the car refused another chance now and then.
    if ((int32_t)(now - s_missClearAt) >= 0) { memset(s_miss, 0, sizeof s_miss); s_missClearAt = now + 60000; }

    // Battery voltage straight from the adapter, once a second.
    if ((want & chBit(CH_BATTERY)) && now - s_lastRv >= 1000) {
        s_lastRv = now;
        CmdResult cr = elmTx("ATRV", ELM_CMD_TIMEOUT_MS);
        if (cr == CR_TIMEOUT || cr == CR_NOLINK) { onTimeout(); return; }
        float v;
        if (cr == CR_OK && elmParseVoltage(s_buf, v)) gLive.set(CH_BATTERY, v, millis());
        return;
    }
    // MIL + DTC count every 10 s.
    if (!s_perf && now - s_lastMon >= 10000) {
        s_lastMon = now;
        CmdResult cr = elmTx("0101", ELM_CMD_TIMEOUT_MS);
        if (cr == CR_TIMEOUT || cr == CR_NOLINK) { onTimeout(); return; }
        if (cr != CR_OK) return;
        elmParse(s_buf, s_reply);
        bool mil; uint8_t cnt;
        if (elmParseMonitorStatus(s_reply, mil, cnt)) {
            Lock l;
            s_status.milKnown = true; s_status.milOn = mil; s_status.dtcCount = cnt;
        }
        return;
    }

    // Pick the most overdue channels (up to 6 per request on CAN). At most one
    // variable-length fuel-trim PID per batch, and it goes last.
    const int maxBatch = s_multiOk ? 6 : 1;
    Channel pick[6]; int32_t score[6]; int n = 0;
    for (int i = 0; i < CH_COUNT; ++i) {
        Channel ch = (Channel)i;
        if (!(want & chBit(ch)) || !pollable(ch)) continue;
        int32_t over = (int32_t)(now - s_lastPoll[ch]) - (int32_t)intervalFor(ch);
        if (over < 0) continue;
        if (maxBatch > 1 && variableLength(kChannels[ch].pid)) {
            int k = 0;
            while (k < n && !variableLength(kChannels[pick[k]].pid)) ++k;
            if (k < n) {                                   // already have one: keep the more overdue
                if (over > score[k]) { pick[k] = ch; score[k] = over; }
                continue;
            }
        }
        if (n < maxBatch) { pick[n] = ch; score[n] = over; ++n; continue; }
        int worst = 0;
        for (int k = 1; k < n; ++k) if (score[k] < score[worst]) worst = k;
        if (over > score[worst]) {
            if (variableLength(kChannels[ch].pid)) {       // don't end up with two of them
                bool have = false;
                for (int k = 0; k < n; ++k) if (k != worst && variableLength(kChannels[pick[k]].pid)) have = true;
                if (have) continue;
            }
            pick[worst] = ch; score[worst] = over;
        }
    }
    if (n == 0) { vTaskDelay(pdMS_TO_TICKS(4)); return; }
    for (int k = 0; k < n - 1; ++k) {                       // move the fuel trim to the end
        if (variableLength(kChannels[pick[k]].pid)) {
            Channel t = pick[k]; pick[k] = pick[n - 1]; pick[n - 1] = t;
            break;
        }
    }

    char req[24] = "01";
    ChannelMask reqMask = 0;
    uint8_t pids[6];
    for (int k = 0; k < n; ++k) {
        char h[3];
        pids[k] = kChannels[pick[k]].pid;
        snprintf(h, sizeof h, "%02X", kChannels[pick[k]].pid);
        strlcat(req, h, sizeof req);
        reqMask |= chBit(pick[k]);
    }
    if (s_countOk) {
        // Counts lines of data, not ECUs: a multi-PID reply takes several CAN frames.
        const int lines = elmExpectedLines(pids, n, s_ecuCount);
        char h[2] = {"0123456789ABCDEF"[lines], 0};
        if (lines) strlcat(req, h, sizeof req);
    }

    CmdResult cr = elmTx(req, ELM_CMD_TIMEOUT_MS);
    for (int k = 0; k < n; ++k) s_lastPoll[pick[k]] = now;
    if (cr == CR_TIMEOUT || cr == CR_NOLINK) { onTimeout(); return; }
    if (cr == CR_STOPPED) return;
    s_timeouts = 0;
    elmParse(s_buf, s_reply);

    if (s_reply.status == ElmStatus::Unknown && s_countOk) {
        if (++s_countStrikes >= 3) s_countOk = false;          // adapter doesn't know the digit
        return;
    }
    if (s_reply.status == ElmStatus::Unable) { setState(OBD_SEARCHING, "Car stopped answering"); return; }

    DecodeCtx ctx{reqMask, 0, 0, millis()};
    elmForEachPid(s_reply, onPid, &ctx);

    if (ctx.n == 0) {
        const bool replied = s_reply.status == ElmStatus::NoData || s_reply.status == ElmStatus::Unknown ||
                             s_reply.status == ElmStatus::Error;
        // Nothing usable. Unless the car answered other requests just now,
        // assume it went quiet (key off, cranking) rather than blaming PIDs.
        if ((int32_t)(ctx.now - s_lastGood) > 2000) {
            if (++s_silent >= 8 && (int32_t)(ctx.now - s_lastGood) > 5000) {
                // Before giving up on the car, check it still answers 0100:
                // if it does, it's these PIDs that are dead, not the car.
                ElmReply& r = s_reply;
                if (elmTx("0100", ELM_CMD_TIMEOUT_MS) == CR_OK && (elmParse(s_buf, r), elmHasService(r, 0x41))) {
                    for (int k = 0; k < n; ++k) s_miss[pick[k]] = 5;
                    if (n > 1) disableMulti();
                    s_silent = 0;
                    s_lastGood = millis();
                    return;
                }
                setState(OBD_SEARCHING, "Car stopped answering");
                return;
            }
            return;
        }
        if (n > 1 && replied) {                                 // ECU rejects multi-PID requests
            if (++s_multiFail >= 3) disableMulti();
            return;
        }
        if (s_reply.status == ElmStatus::NoData && n == 1 && s_miss[pick[0]] < 255) s_miss[pick[0]]++;
        return;
    }
    s_silent = 0;
    s_lastGood = ctx.now;
    if (s_countOk) s_countStrikes = 0;

    // Only the first PID answered: either the ECU ignores the rest of a
    // multi-PID request, or the others are dead PIDs. Blame multi-PID only
    // when it was the first one that came back.
    const bool onlyFirst = n > 1 && ctx.n == 1 && (ctx.got & chBit(pick[0]));
    if (n > 1) {
        if (onlyFirst) {
            if (++s_multiFail >= 3) disableMulti();
        } else s_multiFail = 0;
    }
    if (!onlyFirst) {
        for (int k = 0; k < n; ++k) {
            if (ctx.got & chBit(pick[k])) s_miss[pick[k]] = 0;
            else if (s_miss[pick[k]] < 255) s_miss[pick[k]]++;
        }
    }
    s_rateCount += ctx.n;
    derive(ctx.now, want);
}

void storeRaw(const char* cmd, const char* note) {
    String r = String("> ") + cmd + "\n";
    String body = String(s_buf);
    if (note) body += String("\n") + note;
    body.replace("\r", "\n");
    while (body.indexOf("\n\n") >= 0) body.replace("\n\n", "\n");
    body.trim();
    r += body;
    Serial.println(r);
    Lock l;
    s_raw = r;
    ++s_rawSeq;
}

// AT commands that only read something and leave the adapter setup alone.
bool harmlessAt(const char* c) {
    static const char* ok[] = {"ATI", "ATRV", "ATDP", "ATDPN", "AT@1", "AT@2", "ATIGN", "ATCS", "ATPPS"};
    for (const char* o : ok) if (!strcasecmp(c, o)) return true;
    return false;
}

void doRaw(const char* cmd) {
#if HAS_SSM
    if (s_ssmMode) {
        bool at = (cmd[0] == 'a' || cmd[0] == 'A') && (cmd[1] == 't' || cmd[1] == 'T');
        bool sw = !strcasecmp(cmd, "sw") || !strcasecmp(cmd, "switches");
        String r = String("> ") + cmd + "\n" +
                   (at ? String("(no ELM327 on the SSM link - send hex ECU addresses, e.g. 0E 0F, or sw)")
                       : sw ? ssmSwitchText() : ssmRawRead(cmd));
        Serial.println(r);
        Lock l;
        s_raw = r;
        ++s_rawSeq;
        return;
    }
#endif
    char c[48]; size_t n = 0;                   // strip spaces: "at rv" -> "ATRV"
    for (const char* p = cmd; *p && n < sizeof(c) - 1; ++p) if (*p != ' ') c[n++] = (char)toupper((unsigned char)*p);
    c[n] = 0;
    if (!n) return;
    if (!strcmp(c, "ATMA") || !strncmp(c, "ATMR", 4) || !strncmp(c, "ATMT", 4)) {
        strlcpy(s_buf, "", sizeof s_buf);
        storeRaw(cmd, "(monitor commands are not allowed here: they never return)");
        return;
    }
    CmdResult cr = elmTx(cmd, 5000);
    if (cr == CR_NOLINK) strlcpy(s_buf, "", sizeof s_buf);
    storeRaw(cmd, cr == CR_NOLINK ? "(no adapter link)" : cr == CR_TIMEOUT ? "(timeout)" : nullptr);
    // A setup-changing AT command (ATZ, ATH1, ATE1, ATSP...) breaks what the
    // poller relies on: initialise the adapter again.
    if (cr != CR_NOLINK && !strncmp(c, "AT", 2) && !harmlessAt(c)) {
        ObdState st = curState();
        if (st == OBD_SEARCHING || st == OBD_NO_ECU || st == OBD_RUNNING) setState(OBD_INIT, "Re-initialising after raw AT command");
    }
}

void finishDtc(DtcReport& rep) {
    Lock l;
    uint32_t seq = s_dtc.seq;
    s_dtc = rep;
    s_dtc.seq = seq + 1;
    s_dtc.busy = false;
}

void doDtcRead() {
    static DtcReport rep;
    rep = DtcReport();
    ObdState st = curState();
#if HAS_SSM
    if (s_ssmMode) {
        if (st != OBD_RUNNING) strlcpy(rep.message, "No connection to the ECU", sizeof rep.message);
        else {
            int n = ssmReadDtcs(rep.codes, MAX_DTCS);
            if (n == -2) { strlcpy(rep.message, "Code bytes unknown for this ECU", sizeof rep.message); finishDtc(rep); return; }
            rep.ok = n >= 0;
            if (n > 0) rep.count = n;
            if (!rep.ok) strlcpy(rep.message, "Could not read codes", sizeof rep.message);
            else if (rep.count == 0) strlcpy(rep.message, "No trouble codes", sizeof rep.message);
            else snprintf(rep.message, sizeof rep.message, "%d code%s", rep.count, rep.count == 1 ? "" : "s");
        }
        finishDtc(rep);
        return;
    }
#endif
    if (st != OBD_RUNNING || !s_link) {
        strlcpy(rep.message, "No connection to the car", sizeof rep.message);
        finishDtc(rep);
        return;
    }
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
        if (m == 0x03 && (elmHasService(s_reply, 0x43) || s_reply.status == ElmStatus::NoData)) rep.ok = true;
        rep.count += elmParseDtcs(s_reply, m, s_isCan, rep.codes + rep.count, MAX_DTCS - rep.count);
    }
    if (!rep.ok) strlcpy(rep.message, "Could not read codes", sizeof rep.message);
    else if (rep.count == 0) strlcpy(rep.message, "No trouble codes", sizeof rep.message);
    else snprintf(rep.message, sizeof rep.message, "%d code%s", rep.count, rep.count == 1 ? "" : "s");
    if (rep.milKnown) { Lock l; s_status.milKnown = true; s_status.milOn = rep.milOn; s_status.dtcCount = rep.milCount; }
    finishDtc(rep);
}

void doDtcClear() {
#if HAS_SSM
    if (s_ssmMode) {
        const bool ssm2 = ssmIsSsm2(), up = curState() == OBD_RUNNING;
        bool ok = up && ssm2 && ssmClearMemory();
        doDtcRead();
        if (!up) return;                       // doDtcRead() already said "No connection"
        Lock l;
        if (!ssm2) strlcpy(s_dtc.message, "SSM1: clear by battery disconnect", sizeof s_dtc.message);
        else if (!ok) strlcpy(s_dtc.message, "Clear failed", sizeof s_dtc.message);
        else strlcpy(s_dtc.message, "Cleared: ignition off 10 s", sizeof s_dtc.message);
        return;
    }
#endif
    if (curState() != OBD_RUNNING || !s_link) {
        static DtcReport rep;
        rep = DtcReport();
        strlcpy(rep.message, "No connection to the car", sizeof rep.message);
        finishDtc(rep);
        return;
    }
    bool ok = elmCmd("04", 8000);
    bool acked = false;
    if (ok) { elmParse(s_buf, s_reply); acked = elmHasService(s_reply, 0x44); }
    doDtcRead();
    Lock l;
    if (!ok || !acked) strlcpy(s_dtc.message, "Clear refused (engine running?)", sizeof s_dtc.message);
    else if (s_dtc.count == 0) strlcpy(s_dtc.message, "Codes cleared", sizeof s_dtc.message);
}

void processCommands() {
    Cmd c;
    while (xQueueReceive(s_queue, &c, 0) == pdTRUE) {
        switch (c.type) {
            case CMD_RAW:       doRaw(c.text); break;
            case CMD_DTC_READ:  doDtcRead();   break;
            case CMD_DTC_CLEAR: doDtcClear();  break;
        }
    }
}

// Bluetooth Classic can only be switched on or off with a reboot (its memory
// is released at boot when it isn't used, and running it next to a Wi-Fi
// station with power saving off is not allowed).
void updateRate() {
    uint32_t now = millis();
    if (now - s_rateT0 >= 1000) {
        float r = s_rateCount * 1000.0f / (now - s_rateT0);
        s_rateCount = 0;
        s_rateT0 = now;
        Lock l;
        s_status.rate = r;
    }
}

#if HAS_SSM
// ── Subaru SSM: the gauge is the scan tool, no adapter ────────────────────
int s_ssmFails = 0;

void ssmPollOnce() {
    const uint32_t now = millis();
    const ChannelMask shown = wantedNow();
    ChannelMask want = s_perf ? (chBit(CH_SPEED) | chBit(CH_RPM) | chBit(CH_COOLANT) | chBit(CH_BATTERY))
                              : expandDependencies(shown);
    // The ECU reports boost itself: don't spend K-line time on MAP and baro
    // just to work it out, unless they're on screen in their own right.
    if (!s_perf && (s_ssmSup & chBit(CH_BOOST)))
        want &= ~((chBit(CH_MAP) | chBit(CH_BARO)) & ~shown);
    // Boost, fuel rate and economy aren't read from the ECU: they're worked
    // out from MAP/MAF/speed by derive(), which needs them left in `want`.
    const ChannelMask readable = want & s_ssmSup;
    ChannelMask due = 0;
    for (int i = 0; i < CH_COUNT; ++i) {
        Channel ch = (Channel)i;
        if ((readable & chBit(ch)) && (int32_t)(now - s_lastPoll[ch]) >= (int32_t)intervalFor(ch)) due |= chBit(ch);
    }
    if (!due) { vTaskDelay(pdMS_TO_TICKS(5)); return; }
    ChannelMask asked = 0;
    ChannelMask got = ssmPoll(due, &asked);
    for (int i = 0; i < CH_COUNT; ++i) if (asked & chBit((Channel)i)) s_lastPoll[i] = now;
    if (!asked) { vTaskDelay(pdMS_TO_TICKS(5)); return; }
    if (!got) {
        if (++s_ssmFails >= SSM_MAX_FAILS) setState(OBD_SEARCHING, "ECU stopped answering");
        return;
    }
    s_ssmFails = 0;
    s_rateCount += chCount(got & ~chBit(CH_ECU_VOLT));
    derive(millis(), want);
}

// Runs until a relink is requested (settings changed).
void runSsm() {
    s_ssmMode = true;
    s_supportedKnown = false;
    memset(s_supported, 0, sizeof s_supported);     // fuel rate etc. come from MAF
    {
        Lock l;
        char lastErr[sizeof s_status.error];
        strlcpy(lastErr, s_status.error, sizeof lastErr);
        s_status = ObdStatus();
        strlcpy(s_status.error, lastErr, sizeof s_status.error);
        strlcpy(s_status.link, "SSM", sizeof s_status.link);
        strlcpy(s_status.detail, gSettings.ssmProto == SSMSEL_2 ? "SSM2 K-line" :
                                 gSettings.ssmProto == SSMSEL_1 ? "SSM1" : "SSM2/SSM1 auto", sizeof s_status.detail);
        s_status.state = OBD_SEARCHING;
    }
    while (!s_relink) {
        processCommands();
        if (curState() != OBD_RUNNING) {
            static char map[sizeof gSettings.ssm1Map];
            strlcpy(map, gSettings.ssm1Map, sizeof map);
            SsmInfo info;
            char err[48];
            if (ssmConnect(gSettings.ssmProto, map, info, err, sizeof err)) {
                s_ssmSup = info.supported;
                s_ssmFails = 0;
                resetPollTimes();
                s_supportedKnown = true;
                setState(OBD_RUNNING);
                Lock l;
                strlcpy(s_status.elm, info.romId, sizeof s_status.elm);
                strlcpy(s_status.protocol, info.ssm2 ? "SSM2 4800" : "SSM1 1953", sizeof s_status.protocol);
                if (info.mapName[0]) snprintf(s_status.detail, sizeof s_status.detail, "SSM1 map: %s", info.mapName);
                if (err[0]) strlcpy(s_status.error, err, sizeof s_status.error);
            } else {
                s_supportedKnown = false;
                setState(OBD_NO_ECU, err);
                waitRetry();
            }
        } else {
            ssmPollOnce();
        }
        updateRate();
    }
    ssmClose();
    s_ssmMode = false;
    s_supportedKnown = false;
    s_ssmSup = 0;
}
#endif

uint8_t usableLink(uint8_t current) {
    uint8_t want = gSettings.link;
    if ((want == LINK_BT) != (s_bootLink == LINK_BT)) {
        settingsRequestReboot();
        return current != 0xFF ? current : s_bootLink;
    }
    return want;
}

void obdTask(void*) {
    uint8_t curLink = 0xFF;
    for (;;) {
        if (s_relink) {
            s_relink = false;
            closeLink();
        }
        // The link type is picked up when (re)linking only, so stepping
        // through options in the settings editor doesn't churn connections.
        if (!s_link) {
            curLink = usableLink(curLink);
#if HAS_SSM
            if (curLink == LINK_SSM) { runSsm(); continue; }   // returns on relink
#endif
            s_multiBanned = false;
            s_link = transportCreate(curLink);
            Lock l;
            char lastErr[sizeof s_status.error];
            strlcpy(lastErr, s_status.error, sizeof lastErr);
            s_status = ObdStatus();
            strlcpy(s_status.error, lastErr, sizeof s_status.error);
            strlcpy(s_status.link, s_link->name(), sizeof s_status.link);
            strlcpy(s_status.detail, s_link->detail().c_str(), sizeof s_status.detail);
            s_status.state = OBD_LINKING;
        }

        processCommands();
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
                pollOnce();
                if (s_link && !s_link->connected()) setState(OBD_LINK_FAIL, "Link lost");
                break;
        }
        if (!s_link) setState(OBD_LINK_FAIL);
        updateRate();
    }
}

} // namespace

void obdBegin() {
    s_bootLink = gSettings.link;
    s_lock = xSemaphoreCreateMutex();
    s_queue = xQueueCreate(6, sizeof(Cmd));
#if CONFIG_FREERTOS_UNICORE
    xTaskCreate(obdTask, "obd", 8192, nullptr, 2, nullptr);
#else
    xTaskCreatePinnedToCore(obdTask, "obd", 8192, nullptr, 2, nullptr, 0);
#endif
}

void obdSetWanted(ChannelMask m, bool perf) {
    portENTER_CRITICAL(&s_wantMux);
    s_wanted = m;
    portEXIT_CRITICAL(&s_wantMux);
    s_perf = perf;
}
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
    if (ch == CH_GPS_SPEED || ch == CH_GPS_SATS) return HAS_GPS;
    if (!HAS_SSM && ch >= CH_KNOCK && ch <= CH_ISC) return false;   // SSM-only channels
    if (!s_supportedKnown) return true;
    if (s_ssmMode) {
        ChannelMask sup = s_ssmSup;
        switch (ch) {
            case CH_BOOST:     return sup & (chBit(CH_MAP) | chBit(CH_BOOST));
            case CH_FUEL_RATE: return sup & chBit(CH_MAF);
            case CH_ECONOMY:   return (sup & chBit(CH_MAF)) && (sup & chBit(CH_SPEED));
            default:           return sup & chBit(ch);
        }
    }
    switch (ch) {
        case CH_BATTERY: return true;
        case CH_GPS_SPEED:
        case CH_GPS_SATS: return HAS_GPS;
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

static bool enqueue(CmdType t, const char* text = "") {
    Cmd c;
    c.type = t;
    strlcpy(c.text, text, sizeof c.text);
    return xQueueSend(s_queue, &c, 0) == pdTRUE;
}

static void dtcRequest(CmdType t) {
    { Lock l; if (s_dtc.busy) return; s_dtc.busy = true; }
    if (!enqueue(t)) {
        Lock l;
        s_dtc.busy = false;
        strlcpy(s_dtc.message, "Busy - try again", sizeof s_dtc.message);
        s_dtc.seq++;
    }
}

void obdReadDtcs()  { dtcRequest(CMD_DTC_READ); }
void obdClearDtcs() { dtcRequest(CMD_DTC_CLEAR); }
void obdDtcReport(DtcReport& out) { Lock l; out = s_dtc; }
void obdRaw(const char* cmd) { enqueue(CMD_RAW, cmd); }

String obdRawReply(uint32_t* seq) {
    Lock l;
    if (seq) *seq = s_rawSeq;
    return s_raw;
}
