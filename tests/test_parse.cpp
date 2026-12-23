// Host-side unit tests for the protocol code (no ESP32 needed).
//   (from the repo root)
//   g++ -std=c++17 -Ifirmware/OBDGauge -o test_parse tests/test_parse.cpp firmware/OBDGauge/{ElmParse,Pids,ElmSim,Perf,Nmea,SsmProto}.cpp && ./test_parse
#include <cstdio>
#include <cstring>
#include <cmath>
#include "ElmParse.h"
#include "Pids.h"
#include "ElmSim.h"
#include "Perf.h"
#include "Nmea.h"
#include "SsmProto.h"
#include "Scale43.h"
#include "Shrink916.h"
#include <vector>
#include <string>

static int g_fail = 0, g_pass = 0;
#define CHECK(c) do { if (c) ++g_pass; else { ++g_fail; std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); } } while (0)
#define NEAR(a, b, eps) CHECK(std::fabs((a) - (b)) <= (eps))

struct Collected { int n = 0; uint8_t pid[16]; float val[16]; };
static void collect(uint8_t pid, const uint8_t* d, void* ctx) {
    auto* c = (Collected*)ctx;
    float v = NAN; pidDecode(pid, d, v);
    if (c->n < 16) { c->pid[c->n] = pid; c->val[c->n] = v; ++c->n; }
}

static void testSingle() {
    ElmReply r; elmParse("41 0C 1A F8 \r\r", r);
    CHECK(r.status == ElmStatus::Ok);
    Collected c; elmForEachPid(r, collect, &c);
    CHECK(c.n == 1 && c.pid[0] == 0x0C);
    NEAR(c.val[0], 1726.0f, 0.01f);
}

static void testSearchingAndTwoEcus() {
    ElmReply r; elmParse("SEARCHING...\r410D32\r410D32\r\r", r);
    CHECK(r.status == ElmStatus::Ok && r.count == 2);
    Collected c; elmForEachPid(r, collect, &c);
    CHECK(c.n == 2); NEAR(c.val[0], 50.0f, 0.01f);
}

static void testMultiFrameMultiPid() {
    // 010C0D05110B0F -> 41 0C 1A F8 0D 32 05 7B 11 40 0B 64 0F 46 (14 bytes)
    ElmReply r; elmParse("00E\r0:410C1AF80D32\r1:057B11400B640F\r2:46AAAAAAAAAAAA\r\r", r);
    CHECK(r.status == ElmStatus::Ok && r.count == 1 && r.msg[0].len == 14);
    Collected c; elmForEachPid(r, collect, &c);
    CHECK(c.n == 6);
    NEAR(c.val[0], 1726.0f, 0.01f);   // rpm
    NEAR(c.val[1], 50.0f, 0.01f);     // speed
    NEAR(c.val[2], 83.0f, 0.01f);     // coolant 0x7B-40
    NEAR(c.val[3], 25.1f, 0.1f);      // throttle
    NEAR(c.val[4], 100.0f, 0.01f);    // MAP
    NEAR(c.val[5], 30.0f, 0.01f);     // IAT
}

static void testStatuses() {
    ElmReply r;
    elmParse("NO DATA\r\r", r);              CHECK(r.status == ElmStatus::NoData);
    elmParse("SEARCHING...\rUNABLE TO CONNECT\r", r); CHECK(r.status == ElmStatus::Unable);
    elmParse("CAN ERROR\r", r);              CHECK(r.status == ElmStatus::BusError);
    elmParse("BUS INIT: ...ERROR\r", r);     CHECK(r.status == ElmStatus::BusError);
    elmParse("?\r", r);                      CHECK(r.status == ElmStatus::Unknown);
    elmParse("OK\r", r);                     CHECK(r.status == ElmStatus::Ok && r.count == 0);
    elmParse("STOPPED\r", r);                CHECK(r.status == ElmStatus::Stopped);
    elmParse("", r);                         CHECK(r.status == ElmStatus::Empty);
    elmParse("BUS INIT: ...OK\r41 05 7B\r", r); CHECK(r.status == ElmStatus::Ok && r.count == 1);
}

static void testSupported() {
    uint8_t map[32] = {0};
    ElmReply r; elmParse("4100BE3FA813\r", r);
    CHECK(elmSupportedPids(r, 0x00, map));
    CHECK(pidSupported(map, 0x01));
    CHECK(!pidSupported(map, 0x02));
    CHECK(pidSupported(map, 0x0C) && pidSupported(map, 0x0D));
    CHECK(pidSupported(map, 0x20));   // next range available (bit 32)
}

static void testDtcs() {
    Dtc d[8];
    ElmReply r; elmParse("008\r0:430301330420\r1:0171AAAAAAAAAA\r", r);
    int n = elmParseDtcs(r, 3, true, d, 8);
    CHECK(n == 3);
    CHECK(!strcmp(d[0].code, "P0133") && !strcmp(d[1].code, "P0420") && !strcmp(d[2].code, "P0171"));
    // Non-CAN: 3 codes per frame, zero padded, two frames
    elmParse("43 01 33 00 00 00 00\r43 C1 23 00 00 00 00\r", r);
    n = elmParseDtcs(r, 3, false, d, 8);
    CHECK(n == 2 && !strcmp(d[0].code, "P0133") && !strcmp(d[1].code, "U0123"));
    elmParse("4300\r", r);
    CHECK(elmParseDtcs(r, 3, true, d, 8) == 0);
    bool mil; uint8_t cnt;
    elmParse("41 01 83 07 E5 00\r", r);
    CHECK(elmParseMonitorStatus(r, mil, cnt) && mil && cnt == 3);
}

static void testMisc() {
    float v = 0; CHECK(elmParseVoltage("12.6V\r", v)); NEAR(v, 12.6f, 0.001f);
    CHECK(!elmParseVoltage("?\r", v));
    CHECK(elmParseProtocolNumber("A6\r") == 6);
    CHECK(elmParseProtocolNumber("3") == 3);
    CHECK(elmProtocolIsCan(6) && !elmProtocolIsCan(3));
    char ver[24]; CHECK(elmParseVersion("\r\rELM327 v1.5\r\r", ver, sizeof ver)); CHECK(!strcmp(ver, "ELM327 v1.5"));
    char code[6]; dtcFormat(0x03, 0x01, code); CHECK(!strcmp(code, "P0301"));
    dtcFormat(0x41, 0x00, code); CHECK(!strcmp(code, "C0100"));
    dtcFormat(0x9A, 0xBC, code); CHECK(!strcmp(code, "B1ABC"));
}

static void testPidDecode() {
    uint8_t d[2]; float v;
    d[0] = 0x80; CHECK(pidDecode(0x07, d, v)); NEAR(v, 0.0f, 0.01f);      // fuel trim 0 %
    d[0] = 0x00; pidDecode(0x07, d, v); NEAR(v, -100.0f, 0.01f);
    d[0] = 0x31; d[1] = 0x2C; pidDecode(0x42, d, v); NEAR(v, 12.588f, 0.001f);
    d[0] = 0x80; d[1] = 0x00; pidDecode(0x44, d, v); NEAR(v, 1.0f, 0.001f);
    CHECK(pidDataLen(0x0C) == 2 && pidDataLen(0x0D) == 1 && pidDataLen(0x00) == 4);
    CHECK(pidToChannel(0x0C) == CH_RPM && pidToChannel(0x99) == CH_COUNT);
    ChannelMask m = expandDependencies(chBit(CH_BOOST));
    CHECK((m & chBit(CH_MAP)) && (m & chBit(CH_BARO)));
    NEAR(economyL100(6.0f, 100.0f), 6.0f, 0.001f);
    CHECK(std::isnan(economyL100(1.0f, 0.0f)));
    DisplayUnits imp{UNITS_IMPERIAL, PRESS_PSI};
    const char* s; uint8_t dec;
    NEAR(toDisplay(CH_SPEED, 100.0f, imp, &s, &dec), 62.137f, 0.01f); CHECK(!strcmp(s, "mph"));
    NEAR(toDisplay(CH_BOOST, 100.0f, imp, &s, &dec), 14.5f, 0.05f);  CHECK(!strcmp(s, "psi"));
    NEAR(toDisplay(CH_COOLANT, 100.0f, imp, &s, &dec), 212.0f, 0.01f);
}

// Drive the simulator through the real parser, like the firmware does.
static void testSimRoundTrip() {
    ElmSim sim; char out[512];
    sim.handle("ATZ", 0, out, sizeof out);       CHECK(strstr(out, "ELM327"));
    sim.handle("ATE0", 0, out, sizeof out);
    sim.handle("ATS0", 0, out, sizeof out);      CHECK(strstr(out, "OK"));
    sim.handle("0100", 0, out, sizeof out);
    ElmReply r; elmParse(out, r);
    uint8_t map[32] = {0};
    CHECK(elmSupportedPids(r, 0, map));
    CHECK(pidSupported(map, 0x0C) && pidSupported(map, 0x20));
    sim.handle("0140", 0, out, sizeof out); elmParse(out, r);
    CHECK(elmSupportedPids(r, 0x40, map) && pidSupported(map, 0x5C));
    sim.handle("ATDPN", 0, out, sizeof out);     CHECK(elmParseProtocolNumber(out) == 6);

    // Multi-PID at full throttle (t = 12 s)
    sim.handle("010C0D050B11103", 12000, out, sizeof out);
    elmParse(out, r);
    Collected c; elmForEachPid(r, collect, &c);
    CHECK(c.n == 6);
    SimCar car = ElmSim::carAt(12000);
    NEAR(c.val[0], car.rpm, 0.5f);
    NEAR(c.val[1], car.speed, 1.0f);

    sim.handle("03", 0, out, sizeof out); elmParse(out, r);
    Dtc d[8]; CHECK(elmParseDtcs(r, 3, true, d, 8) == 3);
    sim.handle("04", 0, out, sizeof out); elmParse(out, r); CHECK(r.status == ElmStatus::Ok);
    sim.handle("03", 0, out, sizeof out); elmParse(out, r); CHECK(elmParseDtcs(r, 3, true, d, 8) == 0);
    sim.handle("0199", 0, out, sizeof out); elmParse(out, r); CHECK(r.status == ElmStatus::NoData);
    sim.handle("ATRV", 0, out, sizeof out); float v; CHECK(elmParseVoltage(out, v));
    sim.handle("XYZ", 0, out, sizeof out); elmParse(out, r); CHECK(r.status == ElmStatus::Unknown);
}

static void testPerf() {
    PerfTimer p; p.setTargets(false);
    uint32_t t = 0;
    for (int i = 0; i < 20; ++i, t += 100) p.feed(0, t);           // standing still -> READY
    CHECK(p.state() == PerfTimer::READY);
    // constant 10 km/h/s acceleration (2.78 m/s^2) sampled at 10 Hz
    for (int i = 1; i <= 130; ++i) { t += 100; p.feed(i * 1.0f, t); }
    CHECK(p.state() == PerfTimer::RUNNING);
    // 0-100 should be ~10.0 s (launch interpolation gives ~ +-0.1)
    NEAR(p.result(1), 10.0f, 0.15f);
    NEAR(p.result(0), 5.0f, 0.15f);       // 0-50
    // braking ends the run
    for (int i = 0; i < 10; ++i) { t += 100; p.feed(120.0f - i * 3, t); }
    CHECK(p.state() == PerfTimer::DONE);
    // 0-400 m: s = 0.5*a*t^2 with a = 2.778 -> t = 16.97 s, speed would be 169 > 130 so not reached
    CHECK(std::isnan(p.result(3)));
    // rolling 80-120 = 4.0 s
    NEAR(p.result(2), 4.0f, 0.15f);
}


// ── Regression tests for the review fixes ─────────────────────────────────
static void testInterleavedEcus() {
    // ECM multi-frame with a TCM single frame in between
    ElmReply r; elmParse("00E\r0:410C1AF80D32\r410D32\r1:057B11400B640F\r2:46AAAAAAAAAAAA\r", r);
    CHECK(r.status == ElmStatus::Ok && r.count == 2);
    CHECK(r.msg[0].len == 14);
    Collected c; elmForEachPid(r, collect, &c);
    CHECK(c.n == 7);                       // 6 from the ECM + speed from the TCM
}

static void testStrayContinuation() {
    // continuation frames without a first frame must not be decoded (0x41 inside data)
    ElmReply r; elmParse("1:41050B64AAAAAA\r", r);
    Collected c; elmForEachPid(r, collect, &c);
    CHECK(c.n == 0);
    Dtc d[4];
    elmParse("4101830700\r", r);
    CHECK(elmParseDtcs(r, 3, true, d, 4) == 0);      // a mode 01 reply is not a DTC list
    CHECK(!elmHasService(r, 0x43) && elmHasService(r, 0x41));
}

static void testProtocolWithEcho() {
    CHECK(elmParseProtocolNumber("ATDPN\rA6\r\r") == 6);
    CHECK(elmParseProtocolNumber("A8") == 8);
    CHECK(elmParseProtocolNumber("?\r") == 0);
    CHECK(elmParseProtocolNumber("STOPPED\r") == 0);
}

static void testPerfGaps() {
    PerfTimer p; p.setTargets(false);
    uint32_t t = 0;
    for (int i = 0; i < 20; ++i, t += 100) p.feed(0, t);
    CHECK(p.state() == PerfTimer::READY);
    // page left for 5 minutes, back while moving: no launch
    t += 300000; p.feed(60, t);
    CHECK(p.state() == PerfTimer::WAIT_STOP);
    CHECK(std::isnan(p.result(0)) && std::isnan(p.best(0)));
    // proper run interrupted by a 3 s data gap: ends, nothing invented afterwards
    for (int i = 0; i < 20; ++i) { t += 100; p.feed(0, t); }
    CHECK(p.state() == PerfTimer::READY);
    for (int i = 1; i <= 60; ++i) { t += 100; p.feed(i * 1.0f, t); }
    NEAR(p.result(0), 5.0f, 0.15f);
    t += 3000; p.feed(110, t);
    CHECK(p.state() == PerfTimer::DONE);
    CHECK(std::isnan(p.result(1)));
    p.abort();
    CHECK(p.state() == PerfTimer::DONE);
}

static void testSimShortCommand() {
    ElmSim sim; char out[128];
    sim.handle("ATE0", 0, out, sizeof out);
    sim.handle("1", 0, out, sizeof out);
    CHECK(strstr(out, "?") != nullptr);
}

// ── NMEA / GPS ────────────────────────────────────────────────────────────
static std::string nmea(const char* body) {
    unsigned char sum = 0;
    for (const char* p = body; *p; ++p) sum ^= (unsigned char)*p;
    char tail[8]; std::snprintf(tail, sizeof tail, "*%02X\r\n", sum);
    return std::string("$") + body + tail;
}
static NmeaParser::Sentence feedAll(NmeaParser& p, const std::string& s) {
    NmeaParser::Sentence last = NmeaParser::NONE;
    for (char c : s) { auto r = p.feed(c); if (r != NmeaParser::NONE) last = r; }
    return last;
}

static void testNmea() {
    NmeaParser p;
    CHECK(feedAll(p, nmea("GPRMC,123519.20,A,4807.038,N,01131.000,E,054.0,084.4,230394,003.1,W")) == NmeaParser::RMC);
    CHECK(p.rmcValid);
    NEAR(p.speedKmh, 100.008f, 0.01f);                 // 54 kn
    CHECK(p.utcMs == (12 * 3600 + 35 * 60 + 19) * 1000u + 200u);
    NEAR(p.lat, 48.1173, 1e-4); NEAR(p.lon, 11.5167, 1e-4);
    CHECK(feedAll(p, nmea("GNGGA,123519.20,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,")) == NmeaParser::GGA);
    CHECK(p.sats == 8 && p.fixQuality == 1);
    NEAR(p.altM, 545.4f, 0.01f);
    // no fix: status V, empty fields
    CHECK(feedAll(p, nmea("GPRMC,000001.00,V,,,,,,,,,,N")) == NmeaParser::RMC);
    CHECK(!p.rmcValid && p.timeValid);
    // bad checksum ignored
    std::string bad = nmea("GPRMC,123520.00,A,4807.038,N,01131.000,E,010.0,084.4,230394,,");
    bad[bad.size() - 4] = bad[bad.size() - 4] == '0' ? '1' : '0';
    uint32_t before = p.badChecksums;
    CHECK(feedAll(p, bad) == NmeaParser::NONE && p.badChecksums == before + 1);
    // other sentences / garbage don't break it
    CHECK(feedAll(p, nmea("GPGSV,3,1,11,03,03,111,00,04,15,270,00,06,01,010,00,13,06,292,00")) == NmeaParser::NONE);
    CHECK(feedAll(p, "\xff\x00garbage$$GP\r\n") == NmeaParser::NONE);
    CHECK(feedAll(p, nmea("GPRMC,235959.80,A,4807.038,N,01131.000,E,000.0,,230394,,")) == NmeaParser::RMC);
    NEAR(p.speedKmh, 0.0f, 0.001f);

    GpsClock clk;
    uint64_t a = clk.update(86399800u);                 // 23:59:59.8
    uint64_t b = clk.update(0u);                        // 00:00:00.0
    CHECK(b - a == 200);
    CHECK(clk.update(0u) == b);                         // repeated time: no step back
    GpsClock c2;                                         // out-of-order sentence must not add time later
    c2.update(1000); c2.update(1200);
    CHECK(c2.update(1000) == 1200);
    CHECK(c2.update(1400) == 1400);
}

// ── Subaru SSM ────────────────────────────────────────────────────────────
static std::vector<uint8_t> ssmReply(const std::vector<uint8_t>& payload) {
    std::vector<uint8_t> p = {0x80, 0xF0, 0x10, (uint8_t)payload.size()};
    p.insert(p.end(), payload.begin(), payload.end());
    uint8_t sum = 0; for (uint8_t b : p) sum += b;
    p.push_back(sum);
    return p;
}
struct SsmVals { float v[CH_COUNT]; bool got[CH_COUNT] = {false}; };
static void ssmCb(Channel ch, float v, void* ctx) { auto* s = (SsmVals*)ctx; s->v[ch] = v; s->got[ch] = true; }

static void testSsm2() {
    // request packet + checksum
    uint8_t req[16]; const uint8_t bf = 0xBF;
    size_t n = ssm2::buildPacket(ssm2::ECU, &bf, 1, req);
    CHECK(n == 6 && req[0] == 0x80 && req[1] == 0x10 && req[2] == 0xF0 && req[3] == 1 && req[4] == 0xBF);
    CHECK(req[5] == (uint8_t)(0x80 + 0x10 + 0xF0 + 1 + 0xBF));

    // init reply: FF + sysid + romid + 32 flag bytes
    std::vector<uint8_t> init = {0xFF, 0xA2, 0x10, 0x11, 0x1E, 0x10, 0x52, 0x21, 0x06};
    std::vector<uint8_t> flags(32, 0);
    flags[0] = 0xFF;           // byte 1: rpm, MAP, trims, coolant, load
    flags[1] = 0xF8;           // byte 2: TPS, MAF, IAT, timing, speed
    flags[2] = 0x80;           // byte 3: battery only (no baro)
    init.insert(init.end(), flags.begin(), flags.end());
    std::vector<uint8_t> line(req, req + n);           // our echo first
    auto rep = ssmReply(init);
    line.insert(line.end(), rep.begin(), rep.end());
    const uint8_t* data; size_t dlen;
    int used = ssm2::findResponse(line.data(), line.size(), ssm2::ECU, &data, &dlen);
    CHECK(used == (int)line.size() && dlen == init.size());
    ssm2::InitInfo info;
    CHECK(ssm2::parseInit(data, dlen, info));
    CHECK(info.romId[0] == 0x1E && info.romId[4] == 0x06);
    ChannelMask sup = ssm2::supported(info);
    CHECK((sup & chBit(CH_RPM)) && (sup & chBit(CH_SPEED)) && (sup & chBit(CH_BATTERY)) && (sup & chBit(CH_ECU_VOLT)));
    CHECK(!(sup & chBit(CH_BARO)));

    // read request for rpm + coolant + speed + battery
    uint8_t pay[128]; Channel order[24]; int no;
    ChannelMask want = chBit(CH_RPM) | chBit(CH_COOLANT) | chBit(CH_SPEED) | chBit(CH_ECU_VOLT) | chBit(CH_BARO);
    size_t pl = ssm2::buildRead(want, sup, pay, sizeof pay, order, &no);
    CHECK(no == 4);                                   // baro unsupported
    CHECK(pl == 2 + 3 * 5);                           // rpm is 2 addresses
    CHECK(pay[0] == 0xA8 && pay[2] == 0 && pay[3] == 0 && pay[4] == 0x0E && pay[7] == 0x0F);
    // reply: rpm 0x1AF8/4 = 1726, coolant 0x7B-40 = 83, speed 50, battery 0xB0*0.08 = 14.08
    auto rr = ssmReply({0xE8, 0x1A, 0xF8, 0x7B, 0x32, 0xB0});
    used = ssm2::findResponse(rr.data(), rr.size(), ssm2::ECU, &data, &dlen);
    CHECK(used > 0);
    SsmVals vals;
    CHECK(ssm2::decodeRead(data, dlen, order, no, ssmCb, &vals) == 4);
    NEAR(vals.v[CH_RPM], 1726.0f, 0.01f);
    NEAR(vals.v[CH_COOLANT], 83.0f, 0.01f);
    NEAR(vals.v[CH_SPEED], 50.0f, 0.01f);
    NEAR(vals.v[CH_BATTERY], 14.08f, 0.01f);
    CHECK(vals.got[CH_ECU_VOLT]);
    // bad checksum / incomplete
    rr.back() ^= 1;
    CHECK(ssm2::findResponse(rr.data(), rr.size(), ssm2::ECU, &data, &dlen) == -1);
    CHECK(ssm2::findResponse(rr.data(), 5, ssm2::ECU, &data, &dlen) == 0);
}

static void testSsm1() {
    ssm1::MapEntry m[8];
    int n = ssm1::parseMap(" rpm:1338:25, speed:1336:2 ,coolant:1337:1:-50; batt:1335:0.08, bogus:1:1, rpm:zz:1", m, 8);
    CHECK(n == 4);
    CHECK(m[0].ch == CH_RPM && m[0].addr == 0x1338 && m[0].scale == 25.0f);
    CHECK(m[2].ch == CH_COOLANT && m[2].offset == -50.0f);
    CHECK(m[3].ch == CH_BATTERY);
    ssm1::MapEntry e[2];
    CHECK(ssm1::parseMap("ecuv:1335:0.08", e, 2) == 1 && e[0].ch == CH_ECU_VOLT);

    // stream starting mid-frame, address 0x1338 repeating with data 0x44
    const uint8_t s[] = {0x38, 0x41, 0x13, 0x38, 0x42, 0x13, 0x38, 0x44, 0x13};
    uint8_t d = 0;
    CHECK(ssm1::findFrame(s, sizeof s, 0x1338, d) && d == 0x44);
    CHECK(!ssm1::findFrame(s, sizeof s, 0x1336, d));

    const uint8_t id[] = {0x13, 0x38, 0x72, 0x25, 0x10, 0x72, 0x25, 0x10, 0x72};
    uint8_t rid[3];
    CHECK(ssm1::findRomId(id, sizeof id, rid, 0x8000) && rid[0] == 0x72 && rid[1] == 0x25 && rid[2] == 0x10);
    const uint8_t noid[] = {0x13, 0x38, 0x44, 0x13, 0x38, 0x44};
    CHECK(!ssm1::findRomId(noid, sizeof noid, rid, 0x8000));
    // probe stream whose data byte looks like an ID (0x75), then the real ID
    const uint8_t mixed[] = {0x00, 0x75, 0x80, 0x00, 0x75, 0x80, 0x00, 0x75, 0x72, 0x25, 0x10, 0x72, 0x25, 0x10};
    CHECK(ssm1::findRomId(mixed, sizeof mixed, rid, 0x8000) && rid[0] == 0x72 && rid[1] == 0x25 && rid[2] == 0x10);
    const uint8_t only[] = {0x75, 0x80, 0x00, 0x75, 0x80, 0x00, 0x75, 0x80, 0x00};
    CHECK(!ssm1::findRomId(only, sizeof only, rid, 0x8000));
}

static void testSsm2Extras() {
    // capability bytes: OBD-format codes in 0x8E-0xAD (byte 30 bit 5), knock, IPW, WGDC, rel. boost
    std::vector<uint8_t> f(48, 0);
    f[0] = 0xFF; f[1] = 0xFC; f[2] = 0xFF; f[3] = 0x8A; f[4] = 0x08; f[5] = 0x40;
    f[29] = 0x10;                                   // FreeSSM byte 29 bit 4: codes 0x8E-0xAD
    f[12] = 0x02 | 0x40 | 0x80;                     // switches: A/C, idle, neutral (byte 13)
    std::vector<uint8_t> init = {0xFF, 0xA2, 0x10, 0x11, 0x1E, 0x10, 0x52, 0x21, 0x06};
    init.insert(init.end(), f.begin(), f.end());
    ssm2::InitInfo info;
    CHECK(ssm2::parseInit(init.data(), init.size(), info));
    ChannelMask sup = ssm2::supported(info);
    CHECK(sup & chBit(CH_KNOCK)); CHECK(sup & chBit(CH_IPW)); CHECK(sup & chBit(CH_WGDC));
    CHECK(sup & chBit(CH_BOOST)); CHECK(sup & chBit(CH_O2_FRONT)); CHECK(sup & chBit(CH_ISC));
    CHECK(sup & chBit(CH_LEARN_TIMING)); CHECK(sup & chBit(CH_FUEL_TEMP));
    CHECK(!(sup & chBit(CH_O2_REAR)));               // byte 2 bit 2 clear
    // decode knock 0x7A -> -3 deg, IPW 0x0A -> 2.56 ms, boost 0xD0 -> +80 kPa, WGDC 0x80 -> 50.2 %
    uint8_t pay[160]; Channel order[32]; int no;
    ChannelMask want = chBit(CH_KNOCK) | chBit(CH_IPW) | chBit(CH_BOOST) | chBit(CH_WGDC) | chBit(CH_O2_FRONT);
    size_t pl = ssm2::buildRead(want, sup, pay, sizeof pay, order, &no);
    CHECK(no == 5 && pl == 2 + 3 * 6);
    // order follows the parameter table: O2 front(2 bytes), knock, IPW, boost, WGDC
    const uint8_t rep[] = {0xE8, 0x00, 0x96, 0x7A, 0x0A, 0xD0, 0x80};
    SsmVals v;
    CHECK(ssm2::decodeRead(rep, sizeof rep, order, no, ssmCb, &v) == 5);
    NEAR(v.v[CH_O2_FRONT], 0.75f, 0.001f); NEAR(v.v[CH_KNOCK], -3.0f, 0.001f); NEAR(v.v[CH_IPW], 2.56f, 0.001f);
    NEAR(v.v[CH_BOOST], 80.0f, 0.001f); NEAR(v.v[CH_WGDC], 50.2f, 0.1f);

    // trouble codes, OBD format: 32 current + 32 memorized bytes
    uint32_t addrs[200];
    int na = ssm2::dtcAddresses(info, addrs, 200);
    CHECK(na == 64 && addrs[0] == 0x8E && addrs[1] == 0xAE);
    std::vector<uint8_t> vals(na, 0);
    vals[0] = 0x01;                                  // 0x8E bit 1: P0335 current
    vals[3] = 0x02;                                  // 0x8F memorized (0xAF) bit 2: P0103
    Dtc d[8];
    int nd = ssm2::decodeDtcs(info, addrs, vals.data(), na, d, 8);
    CHECK(nd == 2);
    CHECK(!strcmp(d[0].code, "P0335") && d[0].kind == DTC_SSM_CURRENT);
    CHECK(!strcmp(d[1].code, "P0103") && d[1].kind == DTC_SSM_MEMORIZED);
    // old Subaru 2-digit format (byte 29 bit 7)
    f[29] = 0x80;
    std::vector<uint8_t> init2(init.begin(), init.begin() + 9); init2.insert(init2.end(), f.begin(), f.end());
    ssm2::InitInfo info2;
    CHECK(ssm2::parseInit(init2.data(), init2.size(), info2));
    na = ssm2::dtcAddresses(info2, addrs, 200);
    CHECK(na == 20 && addrs[0] == 0x8E && addrs[1] == 0xA4);
    std::vector<uint8_t> v2(na, 0);
    v2[0] = 0x80; v2[1] = 0x08;                       // code 11 current, code 21 memorized
    nd = ssm2::decodeDtcs(info2, addrs, v2.data(), na, d, 8);
    CHECK(nd == 2 && !strcmp(d[0].code, "SU11") && !strcmp(d[1].code, "SU21"));
    CHECK(d[0].kind == DTC_SSM_CURRENT && d[1].kind == DTC_SSM_MEMORIZED);
    // clear memory packet and switches
    uint8_t cm[5];
    CHECK(ssm2::buildClearMemory(cm) == 5 && cm[0] == 0xB8 && cm[3] == 0x60 && cm[4] == 0x40);
    int nsw = 0;
    for (int i = 0; i < ssm2::kNSwitches; ++i) if (ssm2::switchSupported(info, ssm2::kSwitches[i])) ++nsw;
    CHECK(nsw == 3);
}

static void testSsm1Builtin() {
    ssm1::MapEntry m[16];
    const char* nm = nullptr;
    const uint8_t legacy93[3] = {0x73, 0x34, 0x25};
    int n = ssm1::builtinMap(legacy93, m, 16, &nm);
    CHECK(n == 12 && !strcmp(nm, "92-93 Legacy turbo"));
    CHECK(m[0].ch == CH_RPM && m[0].addr == 0x1338);
    // knock: raw 0x78 -> (120-128)/4 = -2 deg ; alpha raw 0x90 -> +12.5 %
    for (int i = 0; i < n; ++i) {
        if (m[i].ch == CH_KNOCK) NEAR(0x78 * m[i].scale + m[i].offset, -2.0f, 0.001f);
        if (m[i].ch == CH_STFT1) NEAR(0x90 * m[i].scale + m[i].offset, 12.5f, 0.001f);
        if (m[i].ch == CH_COOLANT) NEAR(0x87 * m[i].scale + m[i].offset, 85.0f, 0.001f);
    }
    const uint8_t a301[3] = {0xA3, 0x01, 0x13};
    n = ssm1::builtinMap(a301, m, 16, &nm);
    CHECK(n == 6 && !strcmp(nm, "97-99 2.0 turbo") && m[0].addr == 0x0009);
    const uint8_t sti95[3] = {0x74, 0x40, 0x14};
    CHECK(ssm1::builtinMap(sti95, m, 16, &nm) == 6);
    const uint8_t svx[3] = {0x72, 0x25, 0x10};
    CHECK(ssm1::builtinMap(svx, m, 16, &nm) == 0);
    // codes
    uint16_t a[8];
    CHECK(ssm1::dtcAddresses(svx, a, 8) == 0);
    n = ssm1::dtcAddresses(legacy93, a, 8);
    CHECK(n == 6 && a[0] == 0x1346 && a[1] == 0x1349);
    uint8_t v[6] = {0x01, 0, 0, 0x04, 0x01, 0};          // 57 current, 23 memorized, 11 current
    Dtc d[8];
    int nd = ssm1::decodeDtcs(legacy93, a, v, n, d, 8);
    CHECK(nd == 3);
    CHECK(!strcmp(d[0].code, "SU57") && d[0].kind == DTC_SSM_CURRENT);
    CHECK(!strcmp(d[1].code, "SU23") && d[1].kind == DTC_SSM_MEMORIZED);
    CHECK(!strcmp(d[2].code, "SU11") && d[2].kind == DTC_SSM_CURRENT);
    const uint8_t legacy93A[3] = {0x73, 0x34, 0xA2};          // A-variant: bit 1 of 0x1346 unused
    nd = ssm1::decodeDtcs(legacy93A, a, v, n, d, 8);
    CHECK(nd == 2);
}

static uint16_t sw16(uint16_t v) { return (uint16_t)((v >> 8) | (v << 8)); }
static void testScale43() {
    CHECK(scale43::outSize(320) == 427 && scale43::outSize(3) == 4 && scale43::outSize(240) == 320);
    // flat colour stays exactly that colour everywhere
    const int W = 320, R = 24;
    std::vector<uint16_t> src(W * (R + 1), sw16(0xF800)), out(427 * 32, 0), line(2 * 427);
    scale43::strip(src.data(), W, R, out.data(), line.data());
    bool flat = true; for (uint16_t v : out) flat &= v == sw16(0xF800);
    CHECK(flat);
    // a black/white vertical edge: exact pixels at 3->4 anchor points, blend in between
    std::vector<uint16_t> e(W * (R + 1));
    for (int y = 0; y <= R; ++y) for (int x = 0; x < W; ++x) e[y * W + x] = sw16(x < 1 ? 0x0000 : 0xFFFF);
    scale43::strip(e.data(), W, R, out.data(), line.data());
    CHECK(out[0] == 0x0000);                                   // out col 0 = src col 0
    CHECK(sw16(out[1]) != 0x0000 && sw16(out[1]) != 0xFFFF);   // out col 1 = 0.25 src0 + 0.75 src1
    CHECK(out[4] == sw16(0xFFFF));                             // out col 4 = src col 3
    CHECK(out[426] == sw16(0xFFFF));                           // right edge clamps, no overrun
    // horizontal edge across the strip join: last out row blends with the extra row
    std::vector<uint16_t> h(W * (R + 1), sw16(0x0000));
    for (int x = 0; x < W; ++x) h[R * W + x] = sw16(0xFFFF);  // the next strip's first row is white
    scale43::strip(h.data(), W, R, out.data(), line.data());
    CHECK(out[0] == 0x0000 && out[30 * 427] == 0x0000);
    uint16_t last = sw16(out[31 * 427]);
    CHECK(last != 0x0000 && last != 0xFFFF);                   // 0.75 row 23 + 0.25 row 24
    // touch mapping back to the UI
    CHECK(scale43::toUi(26, 26, 320) == 0 && scale43::toUi(452, 26, 320) == 319);
    CHECK(scale43::toUi(0, 26, 320) == 0 && scale43::toUi(479, 26, 320) == 319);
    CHECK(scale43::toUi(160, 0, 240) == 120);
}

static void testShrink916() {
    CHECK(shrink916::outSize(320) == 180 && shrink916::outSize(240) == 135 && shrink916::outSize(48) == 27);
    const int W = 320, R = 48, OW = 180, OR = 27;
    // exact-size buffers: ASan catches any read past the strip
    std::vector<uint16_t> src(W * R, sw16(0x07E0)), out(OW * OR, 0);
    shrink916::strip(src.data(), W, R, out.data());
    bool flat = true; for (uint16_t v : out) flat &= v == sw16(0x07E0);
    CHECK(flat);                                               // flat colour stays exact
    // a white block over source columns 0..15 maps exactly onto output columns 0..8
    for (int y = 0; y < R; ++y) for (int x = 0; x < W; ++x) src[y * W + x] = sw16(x < 16 ? 0xFFFF : 0x0000);
    shrink916::strip(src.data(), W, R, out.data());
    CHECK(out[0] == sw16(0xFFFF) && out[8] == sw16(0xFFFF) && out[9] == 0x0000 && out[OW - 1] == 0x0000);
    // a 1-pixel line is kept as a partial (grey) pixel, not dropped
    for (int y = 0; y < R; ++y) for (int x = 0; x < W; ++x) src[y * W + x] = sw16(x == 20 ? 0xFFFF : 0x0000);
    shrink916::strip(src.data(), W, R, out.data());
    int lit = 0; for (int c = 0; c < OW; ++c) if (out[c]) ++lit;
    CHECK(lit >= 1 && lit <= 2 && sw16(out[11]) != 0xFFFF);  // src 20 -> out ~11.25
    // area averaging keeps the mean brightness (random picture)
    uint32_t seed = 12345; double ms = 0, mo = 0;
    for (auto& v : src) { seed = seed * 1103515245u + 12345u; v = sw16((uint16_t)(seed >> 16)); ms += sw16(v) >> 11; }
    shrink916::strip(src.data(), W, R, out.data());
    for (uint16_t v : out) mo += sw16(v) >> 11;
    ms /= src.size(); mo /= out.size();
    CHECK(std::fabs(ms - mo) < 0.6);
}

// Multi-PID requests with the digit the poller sends must come back whole.
static void testExpectedLines() {
    const uint8_t one[] = {0x0C}, two[] = {0x0C, 0x0D}, six[] = {0x0C, 0x0D, 0x05, 0x0B, 0x0F, 0x11};
    CHECK(elmExpectedLines(one, 1, 1) == 1);
    CHECK(elmExpectedLines(one, 1, 2) == 2);
    CHECK(elmExpectedLines(two, 2, 1) == 1);             // 41 0C xx xx 0D xx = 6 bytes
    CHECK(elmExpectedLines(six, 6, 1) == 3);             // 14 bytes = 6 + 7 + 1
    CHECK(elmExpectedLines(six, 6, 9) == 0);             // doesn't fit one digit
    const uint8_t all[] = {0x04, 0x05, 0x06, 0x07, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11, 0x1F, 0x2F, 0x33, 0x42, 0x44, 0x46, 0x49, 0x5C, 0x5E};
    const int N = sizeof all;
    ElmSim sim; char out[600];
    sim.handle("ATE0", 0, out, sizeof out); sim.handle("ATS0", 0, out, sizeof out); sim.handle("0100", 0, out, sizeof out);
    int bad = 0;
    for (int n = 1; n <= 6; ++n) for (int st = 0; st < N; ++st) for (int step = 1; step < N; ++step) {
        uint8_t p[6]; char req[24] = "01"; bool dup = false;
        for (int k = 0; k < n; ++k) {
            p[k] = all[(st + k * step) % N];
            for (int q = 0; q < k; ++q) dup |= p[q] == p[k];
            char h[4]; snprintf(h, sizeof h, "%02X", p[k]); strcat(req, h);
        }
        if (dup) continue;
        int lines = elmExpectedLines(p, n, 1);
        char h[2] = {"0123456789ABCDEF"[lines], 0};
        strcat(req, h);
        sim.handle(req, 20000, out, sizeof out);
        ElmReply r; elmParse(out, r);
        if (elmForEachPid(r, nullptr, nullptr) != n) ++bad;
    }
    CHECK(bad == 0);
    // what used to go wrong: digit 1 (one ECU) keeps only the first frame
    sim.handle("010C0D050B0F111", 20000, out, sizeof out);
    ElmReply r; elmParse(out, r);
    CHECK(elmForEachPid(r, nullptr, nullptr) == 2);
    ssm1::MapEntry e[4];
    CHECK(ssm1::parseMap("rpm:1338:inf,speed:1336:2:nan,coolant:1337:1:-50", e, 4) == 1 && e[0].ch == CH_COOLANT);
}

int main() {
    testSingle(); testSearchingAndTwoEcus(); testMultiFrameMultiPid(); testStatuses();
    testSupported(); testDtcs(); testMisc(); testPidDecode(); testSimRoundTrip(); testPerf();
    testInterleavedEcus(); testStrayContinuation(); testProtocolWithEcho(); testPerfGaps(); testSimShortCommand();
    testNmea(); testSsm2(); testSsm1(); testSsm2Extras(); testSsm1Builtin(); testScale43(); testShrink916(); testExpectedLines();
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
