/*
 * Net.h — Wi-Fi housekeeping: station link to the adapter + setup hotspot
 * ---------------------------------------------------------------------------
 * The gauge joins the adapter's network as a station (Wi-Fi link). It can
 * also run its own hotspot "OBD-Gauge-XXXX" so a phone can open the settings
 * page at http://192.168.71.1 — handy on the bench or with a Bluetooth adapter.
 * ---------------------------------------------------------------------------
 */
#pragma once
#include <Arduino.h>

void   netBegin(bool needSta);                 // call once from setup()
bool   netJoin(const char* ssid, const char* pass, uint32_t timeoutMs);
bool   netStaConnected();
String netStaIp();
String netApSsid();
String netApIp();
bool   netApOn();
int    netApClients();               // phones on the setup hotspot

// Async scan for the SSID picker.
// The scan waits for any Wi-Fi join in progress, and pauses joining while it runs.
void   netScanStart();
int    netScanResult();                         // -1 running, -2 failed, else count
void   netScanCancel();
String netScanSsid(int i);
int    netScanRssi(int i);
bool   netScanOpen(int i);
