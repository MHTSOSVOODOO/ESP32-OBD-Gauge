#include "Net.h"
#include "Config.h"
#include "Settings.h"
#include <WiFi.h>

static bool   s_ap = false;
static String s_apSsid;

void netBegin(bool needSta) {
    WiFi.persistent(false);
    WiFi.setAutoReconnect(false);      // the OBD task retries explicitly
    bool ap = gSettings.apEnabled;
    if (!ap && !needSta) { WiFi.mode(WIFI_OFF); return; }
    WiFi.mode(ap ? (needSta ? WIFI_AP_STA : WIFI_AP) : WIFI_STA);
    WiFi.setSleep(false);              // lower latency to the adapter
    if (ap) {
        uint8_t mac[6];
        WiFi.macAddress(mac);
        char ssid[32];
        snprintf(ssid, sizeof ssid, "%s-%02X%02X", AP_SSID_PREFIX, mac[4], mac[5]);
        s_apSsid = ssid;
        s_ap = WiFi.softAP(ssid, gSettings.apPass);
    }
}

bool netJoin(const char* ssid, const char* pass, uint32_t timeoutMs) {
    if (WiFi.status() == WL_CONNECTED && WiFi.SSID() == ssid) return true;
    if (!ssid || !*ssid) return false;
    wifi_mode_t m = WiFi.getMode();
    if (m == WIFI_OFF) WiFi.mode(WIFI_STA);
    else if (m == WIFI_AP) WiFi.mode(WIFI_AP_STA);
    WiFi.disconnect(false, false);
    delay(50);
    WiFi.begin(ssid, (pass && *pass) ? pass : nullptr);
    uint32_t t0 = millis();
    while (millis() - t0 < timeoutMs) {
        wl_status_t st = WiFi.status();
        if (st == WL_CONNECTED) return true;
        if (st == WL_CONNECT_FAILED || st == WL_NO_SSID_AVAIL) {
            if (millis() - t0 > 4000) break;   // give a slow AP a moment, then give up
        }
        delay(100);
    }
    WiFi.disconnect(false, false);
    return false;
}

bool   netStaConnected() { return WiFi.status() == WL_CONNECTED; }
String netStaIp()        { return netStaConnected() ? WiFi.localIP().toString() : String(); }
String netApSsid()       { return s_apSsid; }
String netApIp()         { return s_ap ? WiFi.softAPIP().toString() : String(); }
bool   netApOn()         { return s_ap; }

void netScanStart() {
    if (WiFi.getMode() == WIFI_OFF) WiFi.mode(WIFI_STA);
    WiFi.scanDelete();
    WiFi.scanNetworks(true, false);
}

int netScanResult() {
    int r = WiFi.scanComplete();
    if (r == WIFI_SCAN_RUNNING) return -1;
    if (r < 0) return -2;
    return r;
}

String netScanSsid(int i) { return WiFi.SSID(i); }
int    netScanRssi(int i) { return WiFi.RSSI(i); }
bool   netScanOpen(int i) { return WiFi.encryptionType(i) == WIFI_AUTH_OPEN; }
