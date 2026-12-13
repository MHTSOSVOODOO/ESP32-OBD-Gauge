/*
 * OBD Gauge — ESP32 / ESP32-S3 / ESP32-C5 + 2.4"/2.8" SPI TFT car gauge for ELM327 adapters
 * ---------------------------------------------------------------------------
 *   Wi-Fi ELM327 (TCP) on all boards, Bluetooth Classic ELM327 on ESP32,
 *   GPS speed on the ESP32-C5 Wardriver build, plus a Demo car for bench testing.
 *
 *   Pages (swipe, tap the status bar, or press BOOT):
 *     Dash · Grid · Graph · Perf · Codes · Settings
 *
 *   Libraries: LovyanGFX (by lovyan03) 1.2+   Core: ESP32 Arduino 3.x
 *   Board: "ESP32 Dev Module", "ESP32S3 Dev Module" or "ESP32C5 Dev Module",
 *          Partition scheme "Huge APP (3MB No OTA/1MB SPIFFS)"
 *
 *   MIT License — see LICENSE.
 * ---------------------------------------------------------------------------
 */
#include "Config.h"
#include "Settings.h"
#include "LiveData.h"
#include "Net.h"
#include "Obd.h"
#include "Ui.h"
#include "WebUi.h"
#include "Console.h"
#include "Gps.h"

void setup() {
    Serial.begin(115200);
    delay(50);
    Serial.printf("\n%s v%s (%s)\n", FW_NAME, FW_VERSION, BOARD_NAME);

    settingsLoad();
    gLive.begin();
    uiBegin();                                   // display, frame buffers (DMA RAM first), splash
    netBegin(gSettings.link == LINK_WIFI);       // station for the adapter, optional setup hotspot
    if (netApOn()) Serial.printf("Hotspot %s  ->  http://%s\n", netApSsid().c_str(), netApIp().c_str());
    obdBegin();                                  // OBD task starts connecting right away
    gpsBegin();                                  // GPS speed (boards with a receiver)
    webBegin();
    uiStart();                                   // pages (+ touch calibration on first boot)
    Serial.println("Type 'help' for console commands.");
}

void loop() {
    uiLoop();
    webLoop();
    consoleLoop();
    settingsTick();
}
