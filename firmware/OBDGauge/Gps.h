/*
 * Gps.h — u-blox GPS on UART1 as a speed source (boards with HAS_GPS)
 * ---------------------------------------------------------------------------
 * A small task reads NMEA, publishes CH_GPS_SPEED / CH_GPS_SATS to LiveData
 * and queues every speed sample with its GPS time-of-fix, which the perf timer
 * uses as its clock (exact 200 ms steps at 5 Hz, no UI-loop jitter).
 *
 * With "GPS 5 Hz mode" on, the receiver is set (in its RAM only, nothing is
 * saved) to: 5 Hz, automotive dynamic model, only RMC + GGA sentences. A
 * power cycle restores whatever the module had saved, so the wardriving
 * firmware still finds it as it left it.
 * ---------------------------------------------------------------------------
 */
#pragma once
#include <Arduino.h>

struct GpsStatus {
    bool     data = false;        // NMEA arriving
    bool     fix = false;         // RMC status A
    uint8_t  sats = 0;
    float    hdop = 0;
    float    rateHz = 0;          // RMC sentences per second
    uint32_t good = 0, bad = 0;   // checksums
};

struct GpsSample {
    float    kmh;
    uint32_t t;                   // GPS time of fix, monotonic ms (low 32 bits)
    uint32_t m;                   // millis() when it was received
};

void      gpsBegin();
GpsStatus gpsStatus();
bool      gpsPopSample(GpsSample& out);   // oldest unread speed sample
void      gpsClearSamples();
