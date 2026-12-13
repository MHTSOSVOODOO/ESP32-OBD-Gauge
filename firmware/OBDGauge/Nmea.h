/*
 * Nmea.h — minimal NMEA 0183 parser for speed: RMC + GGA (any talker: GP/GN/GL)
 * ---------------------------------------------------------------------------
 * Pure C++ (no Arduino), unit-tested on a PC. Feed it bytes; it validates the
 * checksum of every sentence and updates the fields below.
 * ---------------------------------------------------------------------------
 */
#pragma once
#include <stdint.h>
#include <stddef.h>

class NmeaParser {
public:
    enum Sentence : uint8_t { NONE = 0, RMC = 1, GGA = 2 };

    // Feed one byte. Returns RMC/GGA when a valid sentence of that type has
    // just been completed (fields updated), NONE otherwise.
    Sentence feed(char c);

    // From RMC
    bool     rmcValid = false;     // status 'A'
    float    speedKmh = 0;         // ground speed
    float    courseDeg = 0;
    uint32_t utcMs = 0;            // time of the fix, ms since midnight UTC
    bool     timeValid = false;
    double   lat = 0, lon = 0;     // degrees, + = N/E
    // From GGA
    uint8_t  fixQuality = 0;       // 0 none, 1 GPS, 2 DGPS, ...
    uint8_t  sats = 0;
    float    hdop = 0;
    float    altM = 0;

    uint32_t goodSentences = 0;
    uint32_t badChecksums = 0;

private:
    char     _buf[96];
    uint8_t  _len = 0;
    bool     _in = false;

    Sentence parse();
};

// Monotonic ms built from NMEA time-of-day (handles midnight rollover).
class GpsClock {
public:
    uint64_t update(uint32_t utcMs);   // returns monotonic ms
    void reset() { _have = false; _acc = 0; }
private:
    bool     _have = false;
    uint32_t _last = 0;
    uint64_t _acc = 0;
};
