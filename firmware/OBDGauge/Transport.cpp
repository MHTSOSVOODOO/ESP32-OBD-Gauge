#include "Transport.h"
#include "Net.h"
#include "ElmSim.h"
#include <WiFi.h>

#if HAS_BT_CLASSIC
#include "BluetoothSerial.h"
#endif

// ── Wi-Fi ELM327 (TCP, usually 192.168.0.10:35000 on SSID "WiFi_OBDII") ───
class WifiLink : public Transport {
public:
    const char* name() const override { return "Wi-Fi"; }

    bool connect(uint32_t timeoutMs) override {
        // Copy the settings first: the web page / console may rewrite them
        // on the other core while we are connecting.
        char ssid[sizeof gSettings.wifiSsid], pass[sizeof gSettings.wifiPass], host[sizeof gSettings.host];
        strlcpy(ssid, gSettings.wifiSsid, sizeof ssid);
        strlcpy(pass, gSettings.wifiPass, sizeof pass);
        strlcpy(host, gSettings.host, sizeof host);
        uint16_t port = gSettings.port;
        if (!netJoin(ssid, pass, timeoutMs)) {
            setError("Wi-Fi: adapter network not found");
            return false;
        }
        _client.stop();
        if (!_client.connect(host, port, 4000)) {
            setError("TCP connect failed");
            return false;
        }
        _client.setNoDelay(true);
        setError("");
        return true;
    }
    void disconnect() override { _client.stop(); }
    bool connected() override { return _client.connected(); }
    int available() override { return _client.available(); }
    int read() override { return _client.read(); }
    size_t write(const uint8_t* d, size_t n) override { return _client.write(d, n); }
    String detail() override { return String(gSettings.host) + ":" + gSettings.port; }

private:
    WiFiClient _client;
};

// ── Bluetooth Classic ELM327 (ESP32 only) ────────────────────────────────
#if HAS_BT_CLASSIC
static BluetoothSerial SerialBT;
static bool s_btStarted = false;

static bool parseMac(const char* s, uint8_t mac[6]) {
    unsigned v[6];
    if (sscanf(s, "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6) return false;
    for (int i = 0; i < 6; ++i) mac[i] = (uint8_t)v[i];
    return true;
}

// Linking BluetoothSerial normally makes the core keep ~36 KB of Bluetooth
// controller memory reserved forever. Tell it at boot whether we really use
// Bluetooth this time (switching to/from Bluetooth needs a reboot).
extern "C" bool btClassicInUse(void) { return settingsPeekLink() == LINK_BT; }

class BtLink : public Transport {
public:
    const char* name() const override { return "Bluetooth"; }

    bool connect(uint32_t) override {
        if (!s_btStarted) {
            if (!SerialBT.begin(AP_SSID_PREFIX, true)) { setError("BT start failed"); return false; }
            s_btStarted = true;
        }
        char pin[sizeof gSettings.btPin], addr[sizeof gSettings.btAddr], name[sizeof gSettings.btName];
        strlcpy(pin, gSettings.btPin, sizeof pin);
        strlcpy(addr, gSettings.btAddr, sizeof addr);
        strlcpy(name, gSettings.btName, sizeof name);
        if (pin[0]) SerialBT.setPin(pin, strlen(pin));
        uint8_t mac[6];
        bool ok;
        if (parseMac(addr, mac)) ok = SerialBT.connect(mac);
        else                     ok = SerialBT.connect(String(name));
        if (!ok) { setError("BT: adapter not found / pairing failed"); return false; }
        setError("");
        return true;
    }
    void disconnect() override { if (s_btStarted) SerialBT.disconnect(); }
    bool connected() override { return s_btStarted && SerialBT.connected(); }
    int available() override { return SerialBT.available(); }
    int read() override { return SerialBT.read(); }
    size_t write(const uint8_t* d, size_t n) override { return SerialBT.write(d, n); }
    String detail() override { return gSettings.btAddr[0] ? String(gSettings.btAddr) : String(gSettings.btName); }
};
#endif

// ── Demo: a simulated ELM327 + car, same protocol path as the real thing ──
class DemoLink : public Transport {
public:
    const char* name() const override { return "Demo"; }
    bool connect(uint32_t) override { _up = true; _in = 0; _outLen = _outPos = 0; return true; }
    void disconnect() override { _up = false; }
    bool connected() override { return _up; }

    int available() override {
        if (_outPos >= _outLen || millis() < _readyAt) return 0;
        return (int)(_outLen - _outPos);
    }
    int read() override {
        if (available() <= 0) return -1;
        return (uint8_t)_out[_outPos++];
    }
    size_t write(const uint8_t* d, size_t n) override {
        for (size_t i = 0; i < n; ++i) {
            char c = (char)d[i];
            if (c == '\r') {
                _cmd[_in] = 0;
                _outLen = _sim.handle(_cmd, millis(), _out, sizeof _out);
                _outPos = 0;
                // Roughly what a good Wi-Fi adapter on CAN takes per request.
                _readyAt = millis() + (strncmp(_cmd, "AT", 2) == 0 ? 5 : 25);
                _in = 0;
            } else if (_in < sizeof(_cmd) - 1) {
                _cmd[_in++] = c;
            }
        }
        return n;
    }
    String detail() override { return "simulated car"; }

private:
    ElmSim   _sim;
    bool     _up = false;
    char     _cmd[64];
    size_t   _in = 0;
    char     _out[600];
    size_t   _outLen = 0, _outPos = 0;
    uint32_t _readyAt = 0;
};

Transport* transportCreate(uint8_t link) {
    switch (link) {
#if HAS_BT_CLASSIC
        case LINK_BT:   return new BtLink();
#endif
        case LINK_DEMO: return new DemoLink();
        default:        return new WifiLink();
    }
}
