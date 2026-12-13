#include "Gps.h"
#include "Config.h"

#if HAS_GPS
#include "Nmea.h"
#include "LiveData.h"
#include "Settings.h"

namespace {

HardwareSerial& gpsSerial = Serial1;
NmeaParser   s_nmea;
GpsClock     s_clock;
portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
GpsStatus    s_status;
uint32_t     s_lastByteMs = 0, s_lastRmcMs = 0;
uint32_t     s_rmcCount = 0, s_rateT0 = 0;

const int RING = 32;
GpsSample s_ring[RING];
volatile uint8_t s_head = 0, s_tail = 0;

void sendUbx(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len) {
    uint8_t hdr[6] = {0xB5, 0x62, cls, id, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8)};
    uint8_t a = 0, b = 0;
    for (int i = 2; i < 6; ++i) { a += hdr[i]; b += a; }
    for (uint16_t i = 0; i < len; ++i) { a += payload[i]; b += a; }
    gpsSerial.write(hdr, 6);
    if (len) gpsSerial.write(payload, len);
    uint8_t ck[2] = {a, b};
    gpsSerial.write(ck, 2);
    gpsSerial.flush();
    delay(20);
}

// RAM-only configuration (no CFG-CFG save).
void configureReceiver() {
    // Only RMC (speed/time) and GGA (fix/sats) on this port: keeps 5 Hz within 9600 baud.
    const uint8_t off[][2] = {{0xF0, 0x01}, {0xF0, 0x02}, {0xF0, 0x03}, {0xF0, 0x05}};   // GLL GSA GSV VTG
    for (auto& m : off) { uint8_t p[3] = {m[0], m[1], 0}; sendUbx(0x06, 0x01, p, 3); }
    const uint8_t on[][2] = {{0xF0, 0x00}, {0xF0, 0x04}};                                // GGA RMC
    for (auto& m : on) { uint8_t p[3] = {m[0], m[1], 1}; sendUbx(0x06, 0x01, p, 3); }
    // CFG-NAV5: dynamic model 4 = automotive (better speed filtering in a car)
    uint8_t nav5[36] = {0};
    nav5[0] = 0x01; nav5[1] = 0x00;      // mask: dyn model only
    nav5[2] = 4;
    sendUbx(0x06, 0x24, nav5, sizeof nav5);
    // CFG-RATE: 200 ms measurement period, 1 nav solution per measurement, UTC
    uint8_t rate[6] = {200, 0, 1, 0, 0, 0};
    sendUbx(0x06, 0x08, rate, sizeof rate);
}

void gpsTask(void*) {
    uint32_t configAt[2] = {millis() + 1500, millis() + 6000};   // module boot, then once more
    int configured = 0;
    for (;;) {
        uint32_t now = millis();
        if (gSettings.gpsFast && configured < 2 && (int32_t)(now - configAt[configured]) >= 0) {
            configureReceiver();
            ++configured;
        }
        while (gpsSerial.available() > 0) {
            int c = gpsSerial.read();
            if (c < 0) break;
            s_lastByteMs = millis();
            NmeaParser::Sentence s = s_nmea.feed((char)c);
            if (s == NmeaParser::RMC) {
                uint32_t m = millis();
                s_lastRmcMs = m;
                ++s_rmcCount;
                if (s_nmea.rmcValid) {
                    gLive.set(CH_GPS_SPEED, s_nmea.speedKmh, m);
                    if (s_nmea.timeValid) {
                        GpsSample smp{s_nmea.speedKmh, (uint32_t)s_clock.update(s_nmea.utcMs), m};
                        portENTER_CRITICAL(&s_mux);
                        uint8_t next = (uint8_t)((s_head + 1) % RING);
                        if (next == s_tail) s_tail = (uint8_t)((s_tail + 1) % RING);   // drop oldest
                        s_ring[s_head] = smp;
                        s_head = next;
                        portEXIT_CRITICAL(&s_mux);
                    }
                }
            } else if (s == NmeaParser::GGA) {
                gLive.set(CH_GPS_SATS, s_nmea.sats, millis());
            }
        }
        now = millis();
        if (now - s_rateT0 >= 2000) {
            float r = s_rmcCount * 1000.0f / (now - s_rateT0);
            s_rmcCount = 0;
            s_rateT0 = now;
            portENTER_CRITICAL(&s_mux);
            s_status.rateHz = r;
            portEXIT_CRITICAL(&s_mux);
        }
        portENTER_CRITICAL(&s_mux);
        s_status.data = s_lastByteMs && (int32_t)(now - s_lastByteMs) < 3000;
        s_status.fix = s_nmea.rmcValid && s_lastRmcMs && (int32_t)(now - s_lastRmcMs) < GPS_STALE_MS;
        s_status.sats = s_nmea.sats;
        s_status.hdop = s_nmea.hdop;
        s_status.good = s_nmea.goodSentences;
        s_status.bad = s_nmea.badChecksums;
        portEXIT_CRITICAL(&s_mux);
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

} // namespace

void gpsBegin() {
    gpsSerial.setRxBufferSize(1024);
    gpsSerial.begin(GPS_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
    s_rateT0 = millis();
    xTaskCreate(gpsTask, "gps", 4096, nullptr, 3, nullptr);
}

GpsStatus gpsStatus() {
    portENTER_CRITICAL(&s_mux);
    GpsStatus s = s_status;
    portEXIT_CRITICAL(&s_mux);
    return s;
}

bool gpsPopSample(GpsSample& out) {
    bool ok = false;
    portENTER_CRITICAL(&s_mux);
    if (s_tail != s_head) { out = s_ring[s_tail]; s_tail = (uint8_t)((s_tail + 1) % RING); ok = true; }
    portEXIT_CRITICAL(&s_mux);
    return ok;
}

void gpsClearSamples() {
    portENTER_CRITICAL(&s_mux);
    s_tail = s_head;
    portEXIT_CRITICAL(&s_mux);
}

#else   // no GPS on this board

void      gpsBegin() {}
GpsStatus gpsStatus() { return GpsStatus(); }
bool      gpsPopSample(GpsSample&) { return false; }
void      gpsClearSamples() {}

#endif
