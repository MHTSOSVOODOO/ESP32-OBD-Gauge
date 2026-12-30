#include "Console.h"
#include "Config.h"
#include "Settings.h"
#include "LiveData.h"
#include "Obd.h"
#include "Net.h"
#include "Gps.h"

static String s_line;

static void printHelp() {
    Serial.println(F(
        "\nOBD Gauge console\n"
        "  status              link / adapter / protocol\n"
        "  live                current values\n"
        "  get [key]           show settings (all, or one)\n"
        "  set <key> <value>   change a setting (saved immediately)\n"
        "  raw <cmd>           send to the ELM327, e.g. raw ATRV / raw 010C\n"
        "                      SSM link: read ECU addresses, e.g. raw 0E 0F / raw 1338\n"
        "  dtc | cleardtc      read / clear trouble codes\n"
        "  codes               show the last read result\n"
        "  relink              reconnect to the adapter\n"
        "  gps                 GPS receiver status\n"
        "  reboot | factory    restart / reset all settings\n"));
}

static void printStatus() {
    ObdStatus s = obdStatus();
    Serial.printf("link=%s (%s) state=%s err=\"%s\"\n", s.link, s.detail, obdStateName(s.state), s.error);
    Serial.printf("elm=\"%s\" protocol=%s multi=%d rate=%.1f/s mil=%s dtc=%u\n", s.elm, s.protocol,
                  s.multiPid, s.rate, s.milKnown ? (s.milOn ? "on" : "off") : "?", s.dtcCount);
    Serial.printf("sta=%s ap=%s %s heap=%u\n", netStaIp().c_str(), netApSsid().c_str(), netApIp().c_str(),
                  (unsigned)ESP.getFreeHeap());
}

static void printLive() {
    const DisplayUnits u = settingsUnits();
    for (int i = 0; i < CH_COUNT; ++i) {
        Channel ch = (Channel)i;
        ChannelValue v = gLive.get(ch);
        if (!v.valid()) continue;
        const char* unit; uint8_t dec;
        float d = toDisplay(ch, v.value, u, &unit, &dec);
        Serial.printf("  %-22s %8.*f %s  (age %ld ms)\n", kChannels[i].name, dec, d, unit,
                      (long)(int32_t)(millis() - v.stamp));
    }
}

static void printField(const Field& f) {
    Serial.printf("  %-13s = %-20s  %s\n", f.key, f.secret ? "********" : fieldGet(f).c_str(), f.label);
}

static void exec(String line) {
    line.trim();
    if (!line.length()) return;
    int sp = line.indexOf(' ');
    String cmd = sp < 0 ? line : line.substring(0, sp);
    String arg = sp < 0 ? String() : line.substring(sp + 1);
    arg.trim();
    cmd.toLowerCase();

    if (cmd == "help" || cmd == "?") printHelp();
    else if (cmd == "status") printStatus();
    else if (cmd == "live") printLive();
    else if (cmd == "get") {
        if (arg.length()) {
            const Field* f = fieldFind(arg.c_str());
            if (f) printField(*f); else Serial.println("unknown key");
        } else for (int i = 0; i < fieldCount(); ++i) printField(fieldAt(i));
    }
    else if (cmd == "set") {
        int s2 = arg.indexOf(' ');
        String key = s2 < 0 ? arg : arg.substring(0, s2);
        String val = s2 < 0 ? String() : arg.substring(s2 + 1);
        const Field* f = fieldFind(key.c_str());
        if (!f) { Serial.println("unknown key (try: get)"); return; }
        String before = fieldGet(*f);
        if (!fieldSet(*f, val)) { Serial.println("invalid value"); return; }
        settingsSave();
        if (fieldGet(*f) != before) settingsApplyEffect(f->effect);
        printField(*f);
        if (settingsRebootPending()) Serial.println("(reboot to apply)");
    }
    else if (cmd == "raw") { if (arg.length()) obdRaw(arg.c_str()); }
    else if (cmd == "dtc") { obdReadDtcs(); Serial.println("reading... (type 'codes' in a moment)"); }
    else if (cmd == "codes") {
        DtcReport r; obdDtcReport(r);
        Serial.printf("%s%s\n", r.busy ? "busy " : "", r.message);
        for (int i = 0; i < r.count; ++i) {
            const uint8_t k = r.codes[i].kind;
            Serial.printf("  %s (%s)\n", r.codes[i].code,
                k == 0x03 ? "stored" : k == 0x07 ? "pending" : k == DTC_SSM_CURRENT ? "current" :
                k == DTC_SSM_MEMORIZED ? "memorized" : "permanent");
        }
    }
    else if (cmd == "cleardtc") { obdClearDtcs(); Serial.println("clearing..."); }
    else if (cmd == "relink") obdRelink();
    else if (cmd == "gps") {
#if HAS_GPS
        GpsStatus g = gpsStatus();
        ChannelValue v = gLive.get(CH_GPS_SPEED);
        Serial.printf("data=%d fix=%d sats=%u hdop=%.1f rate=%.1f Hz checksums ok=%lu bad=%lu speed=%.1f km/h\n",
                      g.data, g.fix, g.sats, g.hdop, g.rateHz, (unsigned long)g.good, (unsigned long)g.bad,
                      v.valid() ? v.value : 0.0f);
#else
        Serial.println("no GPS on this board");
#endif
    }
    else if (cmd == "reboot") { settingsSave(); ESP.restart(); }
    else if (cmd == "factory") { settingsDefaults(gSettings); settingsSave(); ESP.restart(); }
    else Serial.println("unknown command, type help");
}

void consoleLoop() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\r' || c == '\n') {
            if (s_line.length()) { Serial.println(); exec(s_line); s_line = ""; }
        } else if (c == 0x08 || c == 0x7F) {      // Backspace / DEL from char-at-a-time terminals
            if (s_line.length()) { s_line.remove(s_line.length() - 1); Serial.print("\b \b"); }
        } else if ((uint8_t)c < 0x20) {
            // other control bytes: never let them into a setting
        } else if (s_line.length() < 220) {      // room for set ssm1_map ...
            s_line += c;
            Serial.print(c);                       // echo, so terminals without local echo aren't blind
        }
    }
}
