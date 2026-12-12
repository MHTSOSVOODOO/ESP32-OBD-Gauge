#include "Net.h"
#include "Config.h"
#include "Settings.h"
#include <WiFi.h>
#include <Network.h>

static bool   s_ap = false;
static bool   s_bt = false;              // Bluetooth link this boot: keep Wi-Fi modem sleep on
static String s_apSsid;

// The station connect (OBD task, core 0) and the SSID scan (UI, core 1) must
// not use the radio at the same time: a scan fails while a connect runs and a
// connect cancels a running scan. A scan request makes netJoin() stand down.
static volatile bool s_joining = false;
static volatile bool s_scanWanted = false;
static volatile bool s_scanStarted = false;

// Our hotspot lives on its own subnet so it can't clash with adapters that
// use the ESP default 192.168.4.x themselves.
static const IPAddress AP_IP(192, 168, 71, 1);
static const IPAddress AP_MASK(255, 255, 255, 0);

void netBegin(bool needSta) {
    s_bt = gSettings.link == LINK_BT;
    WiFi.persistent(false);
    WiFi.setAutoReconnect(false);        // the OBD task retries explicitly
    // Wi-Fi power saving must stay on when Bluetooth runs; otherwise turn it
    // off for the lowest latency to the adapter. Applied whenever STA starts.
    WiFi.setSleep(s_bt);
    bool ap = gSettings.apEnabled;
    if (!ap && !needSta) {
        WiFi.mode(WIFI_OFF);
        Network.begin();                 // lwIP must still run for the web server
        return;
    }
    WiFi.mode(ap ? (needSta ? WIFI_AP_STA : WIFI_AP) : WIFI_STA);
    if (ap) {
        uint8_t mac[6];
        WiFi.macAddress(mac);
        char ssid[32];
        snprintf(ssid, sizeof ssid, "%s-%02X%02X", AP_SSID_PREFIX, mac[4], mac[5]);
        s_apSsid = ssid;
        s_ap = WiFi.softAP(ssid, gSettings.apPass);
        if (s_ap) WiFi.softAPConfig(AP_IP, AP_IP, AP_MASK);
    }
}

bool netJoin(const char* ssid, const char* pass, uint32_t timeoutMs) {
    s_joining = true;
    if (s_scanWanted) { s_joining = false; return false; }      // picker is scanning
    if (WiFi.status() == WL_CONNECTED && WiFi.SSID() == ssid) { s_joining = false; return true; }
    if (!ssid || !*ssid) { s_joining = false; return false; }
    wifi_mode_t m = WiFi.getMode();
    if (m == WIFI_OFF) WiFi.mode(WIFI_STA);
    else if (m == WIFI_AP) WiFi.mode(WIFI_AP_STA);
    WiFi.setSleep(s_bt);
    WiFi.disconnect(false, false);
    delay(50);
    WiFi.begin(ssid, (pass && *pass) ? pass : nullptr);
    uint32_t t0 = millis();
    bool ok = false;
    while (millis() - t0 < timeoutMs && !s_scanWanted) {
        wl_status_t st = WiFi.status();
        if (st == WL_CONNECTED) { ok = true; break; }
        if (st == WL_CONNECT_FAILED || st == WL_NO_SSID_AVAIL) {
            if (millis() - t0 > 4000) break;   // give a slow AP a moment, then give up
        }
        delay(100);
    }
    if (!ok) WiFi.disconnect(false, false);
    s_joining = false;
    return ok;
}

bool   netStaConnected() { return WiFi.status() == WL_CONNECTED; }
String netStaIp()        { return netStaConnected() ? WiFi.localIP().toString() : String(); }
String netApSsid()       { return s_apSsid; }
String netApIp()         { return s_ap ? WiFi.softAPIP().toString() : String(); }
bool   netApOn()         { return s_ap; }
int    netApClients()    { return s_ap ? WiFi.softAPgetStationNum() : 0; }

void netScanStart() {
    s_scanWanted = true;
    s_scanStarted = false;
    WiFi.scanDelete();
}

int netScanResult() {
    if (!s_scanWanted) return -2;
    if (!s_scanStarted) {
        if (s_joining) return -1;                    // wait for the OBD task to stand down
        if (WiFi.getMode() == WIFI_OFF) WiFi.mode(WIFI_STA);
        else if (WiFi.getMode() == WIFI_AP) WiFi.mode(WIFI_AP_STA);
        if (WiFi.scanNetworks(true, false) == WIFI_SCAN_FAILED) { s_scanWanted = false; return -2; }
        s_scanStarted = true;
        return -1;
    }
    int r = WiFi.scanComplete();
    if (r == WIFI_SCAN_RUNNING) return -1;
    s_scanWanted = false;                            // finished: let the OBD task join again
    if (r < 0) return -2;
    return r;
}

void netScanCancel() { s_scanWanted = false; }

String netScanSsid(int i) { return WiFi.SSID(i); }
int    netScanRssi(int i) { return WiFi.RSSI(i); }
bool   netScanOpen(int i) { return WiFi.encryptionType(i) == WIFI_AUTH_OPEN; }
