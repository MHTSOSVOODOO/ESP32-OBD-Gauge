// Host-side unit tests for the protocol code (no ESP32 needed).
//   (from the repo root)
//   g++ -std=c++17 -Ifirmware/OBDGauge -o test_parse tests/test_parse.cpp firmware/OBDGauge/{ElmParse,Pids,ElmSim,Perf}.cpp && ./test_parse
#include <cstdio>
#include <cstring>
#include <cmath>
#include "ElmParse.h"
#include "Pids.h"
#include "ElmSim.h"
#include "Perf.h"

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
    sim.handle("010C0D050B11101", 12000, out, sizeof out);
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

int main() {
    testSingle(); testSearchingAndTwoEcus(); testMultiFrameMultiPid(); testStatuses();
    testSupported(); testDtcs(); testMisc(); testPidDecode(); testSimRoundTrip(); testPerf();
    testInterleavedEcus(); testStrayContinuation(); testProtocolWithEcho(); testPerfGaps(); testSimShortCommand();
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
