// Runs the real Ssm.cpp (SSM1/SSM2 link code) against simulated Subaru ECUs on a
// virtual clock. Built by tests/run_ssm_sim.sh.
#include "Ssm.h"
#include "SsmProto.h"
#include "LiveData.h"
#include <map>
#include <cmath>
uint64_t g_us = 0;
HardwareSerial Serial2;
SimLive gLive;
void simAdvance(uint64_t us) { g_us += us; }
static int fails = 0, passes = 0;
#define CHECK(c) do { if (c) ++passes; else { ++fails; printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); } } while (0)

struct Ssm2Ecu : SimEcu {
    std::map<uint32_t, uint8_t> mem; std::vector<uint8_t> in; std::deque<std::pair<uint64_t, uint8_t>> out;
    bool silent = false; int replyDelayMs = 20; int requests = 0;
    std::vector<uint8_t> flags = std::vector<uint8_t>(48, 0);
    int clears = 0;
    Ssm2Ecu() { mem[0x0E] = 0x1A; mem[0x0F] = 0xF8; mem[0x08] = 0x7B; mem[0x10] = 0x32; mem[0x1C] = 0xB0;
                mem[0x0D] = 0xB4; mem[0x23] = 0x65; mem[0x80F010] = 0x55; }
    void reply(const std::vector<uint8_t>& p) {
        std::vector<uint8_t> pk = {0x80, 0xF0, 0x10, (uint8_t)p.size()}; pk.insert(pk.end(), p.begin(), p.end());
        uint8_t s = 0; for (uint8_t b : pk) s += b; pk.push_back(s);
        uint64_t t = g_us + replyDelayMs * 1000ull; for (uint8_t b : pk) { t += 2083; out.push_back({t, b}); }
    }
    void onByte(uint8_t b) override {
        if (Serial2.baud != 4800 || Serial2.cfg != SERIAL_8N1) return;
        in.push_back(b);
        if (in.size() >= 4 && in[0] != 0x80) { in.erase(in.begin()); return; }
        if (in.size() < 4 || in.size() < (size_t)in[3] + 5) return;
        std::vector<uint8_t> d(in.begin() + 4, in.begin() + 4 + in[3]); in.clear(); ++requests;
        if (silent) return;
        if (d[0] == 0xBF) { std::vector<uint8_t> r = {0xFF, 0xA2, 0x10, 0x11, 0x1E, 0x10, 0x52, 0x21, 0x06};
                            std::vector<uint8_t> f = flags; f[0] |= 0xFF; f[1] |= 0xF8; f[2] |= 0x81; r.insert(r.end(), f.begin(), f.end()); reply(r); }
        else if (d[0] == 0xB8 && d.size() == 5) {
            uint32_t a = (d[1] << 16) | (d[2] << 8) | d[3];
            if (a == 0x60 && d[4] == 0x40) { ++clears; for (uint32_t x = 0x8E; x <= 0xCD; ++x) mem[x] = 0; }
            reply({0xF8, d[4]}); }
        else if (d[0] == 0xA8) { std::vector<uint8_t> r = {0xE8}; for (size_t i = 2; i + 2 < d.size(); i += 3) r.push_back(mem[(d[i] << 16) | (d[i + 1] << 8) | d[i + 2]]); reply(r); }
    }
    void tick() override { while (!out.empty() && out.front().first <= g_us) { Serial2.rx.push_back(out.front().second); out.pop_front(); } }
};

struct Ssm1Ecu : SimEcu {
    std::map<uint16_t, uint8_t> mem; std::vector<uint8_t> cmd; bool streaming = false, romMode = false, romSupported = true;
    uint16_t addr = 0; uint64_t start = 0, lastByte = 0; uint64_t emitted = 0;
    uint8_t rom[3] = {0x72, 0x25, 0x10};
    Ssm1Ecu() { mem[0x1338] = 0x2C; mem[0x1336] = 0x19; mem[0x1337] = 0x87; mem[0x8000] = 0x12; }
    void onByte(uint8_t b) override {
        if (Serial2.baud != 1953 || Serial2.cfg != SERIAL_8E1) return;
        cmd.push_back(b); if (cmd.size() < 4) return;
        uint8_t c0 = cmd[0], c1 = cmd[1], c2 = cmd[2]; cmd.clear();
        tick();
        if (c0 == 0x12) { streaming = false; romMode = false; return; }
        if (c0 == 0x78) { streaming = true; romMode = false; addr = (c1 << 8) | c2; start = g_us + 12000; emitted = 0; return; }
        if (c0 == 0x00 && c1 == 0x46 && streaming && romSupported) { romMode = true; start = g_us + 12000; emitted = 0; return; }
    }
    void tick() override {
        if (!streaming) return;
        while (g_us >= start && (g_us - start) / 5632 >= emitted) {
            uint8_t frame[3];
            if (romMode) { frame[0] = rom[0]; frame[1] = rom[1]; frame[2] = rom[2]; }
            else { frame[0] = addr >> 8; frame[1] = addr & 0xFF; frame[2] = mem[addr]; }
            Serial2.rx.push_back(frame[emitted % 3]); ++emitted;
        }
    }
};

static String raw(const char* s) { return ssmRawRead(s); }

int main() {
    char err[48]; SsmInfo info; ChannelMask asked;
    // ── SSM2 ECU, auto ──
    { Ssm2Ecu ecu; Serial2.ecu = &ecu; memset(&gLive, 0, sizeof gLive);
      bool ok = ssmConnect(SSMSEL_AUTO, "", info, err, sizeof err);
      CHECK(ok && info.ssm2); CHECK(!strcmp(info.romId, "ROM 1E10522106")); CHECK(err[0] == 0);
      CHECK(info.supported & chBit(CH_RPM)); CHECK(info.supported & chBit(CH_BARO)); CHECK(info.supported & chBit(CH_ECU_VOLT));
      ChannelMask due = chBit(CH_RPM) | chBit(CH_COOLANT) | chBit(CH_SPEED) | chBit(CH_ECU_VOLT) | chBit(CH_MAP) | chBit(CH_BARO);
      ChannelMask got = ssmPoll(due, &asked);
      CHECK(got == (due | chBit(CH_BATTERY))); CHECK(asked == got);
      CHECK(fabs(gLive.v[CH_RPM] - 1726) < 0.01); CHECK(fabs(gLive.v[CH_COOLANT] - 83) < 0.01); CHECK(fabs(gLive.v[CH_SPEED] - 50) < 0.01);
      CHECK(fabs(gLive.v[CH_ECU_VOLT] - 14.08) < 0.01); CHECK(fabs(gLive.v[CH_MAP] - 180) < 0.01); CHECK(fabs(gLive.v[CH_BARO] - 101) < 0.01);
      uint64_t t0 = g_us; int n = 0; for (int i = 0; i < 40; ++i) if (ssmPoll(chBit(CH_RPM) | chBit(CH_SPEED) | chBit(CH_MAP), &asked)) ++n;
      printf("SSM2: 3-channel request %.1f/s\n", n / ((g_us - t0) / 1e6));
      CHECK(n == 40);
      String r = raw("0E 0F"); printf("SSM2 raw: %s\n", r.c_str()); CHECK(r == String("00000E=1A 00000F=F8"));
      r = raw("read 80F010"); printf("SSM2 raw echo-lookalike: %s\n", r.c_str()); CHECK(r == String("80F010=55"));
      r = raw("zz"); CHECK(r.find("usage") == 0);
      ecu.silent = true; uint64_t s0 = g_us; got = ssmPoll(chBit(CH_RPM), &asked);
      CHECK(got == 0 && asked == chBit(CH_RPM)); printf("SSM2 silent poll took %llu ms\n", (unsigned long long)((g_us - s0) / 1000));
      ssmClose(); CHECK(raw("0E") == String("(no SSM connection)"));
    }
    // ── SSM2 trouble codes, clear memory, switches ──
    { Ssm2Ecu ecu; Serial2.ecu = &ecu;
      ecu.flags[29] = 0x10;                       // OBD-format codes 0x8E-0xAD
      ecu.flags[12] = 0x40 | 0x80;                // idle + neutral switches
      ecu.mem[0x8E] = 0x01;                       // P0335 current
      ecu.mem[0xAF] = 0x02;                       // P0103 memorized
      ecu.mem[0x62] = 0x40;                       // idle switch on, neutral off
      CHECK(ssmConnect(SSMSEL_2, "", info, err, sizeof err));
      Dtc d[24];
      uint64_t t0 = g_us;
      int n = ssmReadDtcs(d, 24);
      printf("SSM2 codes: %d read in %llu ms:", n, (unsigned long long)((g_us - t0) / 1000));
      for (int i = 0; i < n; ++i) printf(" %s(%s)", d[i].code, d[i].kind == DTC_SSM_CURRENT ? "cur" : "mem");
      printf("\n");
      CHECK(n == 2 && !strcmp(d[0].code, "P0335") && !strcmp(d[1].code, "P0103"));
      String sw = ssmSwitchText(); printf("SSM2 switches:\n%s", sw.c_str());
      CHECK(sw == String("Idle switch: ON\nNeutral: off\n"));
      CHECK(ssmClearMemory()); CHECK(ecu.clears == 1);
      CHECK(ssmReadDtcs(d, 24) == 0);
      ssmClose(); CHECK(ssmReadDtcs(d, 24) == -1); }
    // ── SSM1 ECU, auto (SSM2 tried first) ──
    { Ssm1Ecu ecu; Serial2.ecu = &ecu; memset(&gLive, 0, sizeof gLive);
      uint64_t t0 = g_us;
      bool ok = ssmConnect(SSMSEL_AUTO, "rpm:1338:25, speed:1336:2, coolant:1337:1:-50", info, err, sizeof err);
      printf("SSM1 auto connect took %llu ms, rom=%s err='%s'\n", (unsigned long long)((g_us - t0) / 1000), info.romId, err);
      CHECK(ok && !info.ssm2); CHECK(!strcmp(info.romId, "ROM 722510"));
      CHECK(info.supported == (chBit(CH_RPM) | chBit(CH_SPEED) | chBit(CH_COOLANT)));
      ChannelMask due = info.supported; int got = 0; t0 = g_us;
      for (int i = 0; i < 30; ++i) { if (ssmPoll(due, &asked)) ++got; }
      printf("SSM1: %.1f reads/s\n", got / ((g_us - t0) / 1e6));
      CHECK(got == 30); printf("SSM1 reads: rpm %d speed %d coolant %d\n", gLive.n[CH_RPM], gLive.n[CH_SPEED], gLive.n[CH_COOLANT]);
      CHECK(gLive.n[CH_RPM] + gLive.n[CH_SPEED] >= 20 && gLive.n[CH_COOLANT] >= 5);
      CHECK(fabs(gLive.v[CH_RPM] - 44 * 25) < 0.01); CHECK(fabs(gLive.v[CH_SPEED] - 50) < 0.01); CHECK(fabs(gLive.v[CH_COOLANT] - 85) < 0.01);
      String r = raw("1338 1336 FFFFF"); printf("SSM1 raw: %s\n", r.c_str()); CHECK(r == String("1338=2C 1336=19 FFFFF=bad"));
      ecu.mem[0x1338] = 0x2C; // data byte equal to an address byte must not confuse sync
      ecu.mem[0x1336] = 0x13; ok = ssmPoll(chBit(CH_SPEED), &asked); CHECK(ok && fabs(gLive.v[CH_SPEED] - 0x13 * 2) < 0.01);
      ssmClose();
    }
    // ── SSM1 with a long map: rpm must stay fresh ──
    { Ssm1Ecu ecu; Serial2.ecu = &ecu; memset(&gLive, 0, sizeof gLive);
      for (uint16_t a = 0x1300; a < 0x1308; ++a) ecu.mem[a] = 0x40;
      bool ok = ssmConnect(SSMSEL_1, "iat:1300:1, tps:1301:1, load:1302:1, timing:1303:1, maf:1304:1, map:1305:1, rpm:1338:25, baro:1306:1, coolant:1337:1:-50", info, err, sizeof err);
      CHECK(ok);
      uint32_t worst = 0, last = 0; uint64_t end = g_us + 20000000ull;
      while (g_us < end) { ChannelMask a; ssmPoll(info.supported, &a); if (gLive.n[CH_RPM]) { uint32_t age = millis() - gLive.t[CH_RPM]; if (last && age > worst) worst = age; last = 1; } }
      printf("SSM1 9-entry map: worst rpm age %u ms\n", worst); CHECK(worst < 400);
      ssmClose(); }
    // ── SSM1 1993 Legacy turbo: built-in map and trouble codes ──
    { Ssm1Ecu ecu; ecu.rom[0] = 0x73; ecu.rom[1] = 0x34; ecu.rom[2] = 0x25; Serial2.ecu = &ecu; memset(&gLive, 0, sizeof gLive);
      ecu.mem[0x1338] = 0x20; ecu.mem[0x1337] = 0x87; ecu.mem[0x1328] = 0x78;
      ecu.mem[0x1348] = 0x01; ecu.mem[0x134A] = 0x04;              // code 11 current, 23 memorized
      bool ok = ssmConnect(SSMSEL_1, "", info, err, sizeof err);
      CHECK(ok && !strcmp(info.romId, "ROM 733425") && !strcmp(info.mapName, "92-93 Legacy turbo") && err[0] == 0);
      CHECK(info.supported & chBit(CH_KNOCK));
      ChannelMask a;
      for (int i = 0; i < 40; ++i) ssmPoll(chBit(CH_RPM) | chBit(CH_COOLANT) | chBit(CH_KNOCK), &a);
      CHECK(fabs(gLive.v[CH_RPM] - 800) < 0.01 && fabs(gLive.v[CH_COOLANT] - 85) < 0.01 && fabs(gLive.v[CH_KNOCK] + 2) < 0.01);
      Dtc d[8];
      int n = ssmReadDtcs(d, 8);
      printf("SSM1 93 Legacy codes: %d", n); for (int i = 0; i < n; ++i) printf(" %s", d[i].code); printf("\n");
      CHECK(n == 2 && !strcmp(d[0].code, "SU23") && !strcmp(d[1].code, "SU11"));
      CHECK(!ssmClearMemory());                       // SSM2 only
      ssmClose(); }
    // ── user map beats the built-in; unknown ECU without codes ──
    { Ssm1Ecu ecu; ecu.rom[0] = 0xA3; ecu.rom[1] = 0x01; ecu.rom[2] = 0x13; Serial2.ecu = &ecu;
      CHECK(ssmConnect(SSMSEL_1, "", info, err, sizeof err) && !strcmp(info.mapName, "97-99 2.0 turbo"));
      Dtc d[4]; CHECK(ssmReadDtcs(d, 4) == -2); ssmClose();
      CHECK(ssmConnect(SSMSEL_1, "rpm:1338:25", info, err, sizeof err) && info.mapName[0] == 0 && info.supported == chBit(CH_RPM));
      ssmClose(); }
    // ── SSM1 forced, no ROM ID support, empty map ──
    { Ssm1Ecu ecu; ecu.romSupported = false; Serial2.ecu = &ecu;
      bool ok = ssmConnect(SSMSEL_1, "", info, err, sizeof err);
      CHECK(ok && !strcmp(info.romId, "ROM ID ?")); CHECK(!strcmp(err, "Unknown SSM1 ECU: set ssm1_map")); CHECK(info.supported == 0);
      ssmClose(); }
    // ── nothing connected ──
    { Serial2.ecu = nullptr; uint64_t t0 = g_us; bool ok = ssmConnect(SSMSEL_AUTO, "", info, err, sizeof err);
      CHECK(!ok); printf("no ECU: '%s' after %llu ms\n", err, (unsigned long long)((g_us - t0) / 1000)); }
    // ── SSM2 forced against an SSM1 ECU ──
    { Ssm1Ecu ecu; Serial2.ecu = &ecu; CHECK(!ssmConnect(SSMSEL_2, "", info, err, sizeof err)); }
    printf("%d passed, %d failed\n", passes, fails);
    return fails != 0;
}
