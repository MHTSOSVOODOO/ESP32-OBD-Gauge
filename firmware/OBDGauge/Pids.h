/*
 * Pids.h — the gauge "channels" and how they map onto SAE J1979 mode 01 PIDs
 * ---------------------------------------------------------------------------
 * Pure C++ (no Arduino dependencies) so it can be unit-tested on a PC.
 *
 * A channel is something the UI can show. Most map 1:1 onto a mode 01 PID;
 * a few are derived (boost = MAP - baro, fuel economy from MAF/fuel rate and
 * speed) or come from an ELM327 AT command (battery voltage via ATRV).
 * ---------------------------------------------------------------------------
 */
#pragma once
#include <stdint.h>
#include <stddef.h>

enum Channel : uint8_t {
    CH_RPM = 0,
    CH_SPEED,
    CH_COOLANT,
    CH_IAT,
    CH_MAP,
    CH_BOOST,       // derived: MAP - baro
    CH_THROTTLE,
    CH_LOAD,
    CH_STFT1,
    CH_LTFT1,
    CH_STFT2,
    CH_LTFT2,
    CH_TIMING,
    CH_MAF,
    CH_FUEL_LEVEL,
    CH_BARO,
    CH_ECU_VOLT,
    CH_BATTERY,     // ATRV (adapter's OBD pin 16)
    CH_OIL_TEMP,
    CH_AMBIENT,
    CH_FUEL_RATE,   // PID 5E, or derived from MAF
    CH_ECONOMY,     // derived: L/100km
    CH_PEDAL,
    CH_LAMBDA,      // PID 44 commanded equivalence ratio
    CH_RUNTIME,
    CH_GPS_SPEED,   // from the GPS receiver (ESP32-C5 build)
    CH_GPS_SATS,
    // Subaru SSM only (no mode 01 PID). Appended so saved tile slots keep their meaning.
    CH_KNOCK,       // knock correction
    CH_IPW,         // injector pulse width
    CH_LEARN_TIMING,// learned ignition timing
    CH_WGDC,        // primary wastegate duty
    CH_O2_FRONT,    // front O2 sensor voltage
    CH_O2_REAR,     // rear O2 sensor voltage
    CH_MAF_VOLT,    // air flow sensor voltage
    CH_TPS_VOLT,    // throttle sensor voltage
    CH_FUEL_TEMP,
    CH_ISC,         // idle speed control valve duty
    CH_COUNT
};

enum UnitKind : uint8_t {
    U_NONE, U_RPM, U_SPEED, U_TEMP, U_KPA, U_BOOST, U_PERCENT, U_VOLT,
    U_DEG, U_GPS, U_LPH, U_L100, U_SEC, U_LAMBDA, U_MS
};

enum PollClass : uint8_t { POLL_FAST, POLL_MED, POLL_SLOW };

struct ChannelDef {
    uint8_t     pid;        // mode 01 PID, or 0xFF if not a direct PID
    const char* name;       // long label (settings / graph)
    const char* label;      // short label for tiles (<= 7 chars)
    UnitKind    unit;
    float       min, max;   // nominal display range (metric units)
    uint8_t     decimals;   // metric decimals
    PollClass   poll;
};

extern const ChannelDef kChannels[CH_COUNT];

// Mode 01 helpers -------------------------------------------------------------
// Number of data bytes a mode 01 PID returns, or -1 if unknown to us.
int pidDataLen(uint8_t pid);
// Decode a mode 01 PID payload to a metric value. Returns false if unknown.
bool pidDecode(uint8_t pid, const uint8_t* d, float& out);
// Which channel a PID feeds (CH_COUNT if none).
Channel pidToChannel(uint8_t pid);

// Bitmask helpers for "which channels does the UI want right now".
typedef uint64_t ChannelMask;
static_assert(CH_COUNT <= 64, "ChannelMask is 64 bits");
inline ChannelMask chBit(Channel c) { return (ChannelMask)1 << c; }
inline int chCount(ChannelMask m) { return __builtin_popcountll(m); }

// Expand derived channels into the raw channels needed to compute them.
ChannelMask expandDependencies(ChannelMask wanted);

// Fuel maths (gasoline defaults).
float fuelRateFromMaf(float mafGs);                   // L/h
float economyL100(float fuelLph, float speedKmh);     // L/100km (NAN when stopped)

// ── Unit conversion for display ───────────────────────────────────────────
enum UnitSystem : uint8_t { UNITS_METRIC = 0, UNITS_IMPERIAL = 1 };
enum PressUnit  : uint8_t { PRESS_BAR = 0, PRESS_PSI = 1, PRESS_KPA = 2 };

struct DisplayUnits { UnitSystem sys; PressUnit press; };

// Convert a metric value to display units; returns the unit suffix and decimals.
float toDisplay(Channel ch, float metric, const DisplayUnits& u,
                const char** suffix, uint8_t* decimals);
// Same conversion without suffix/decimals (gauge ranges, thresholds).
float rangeToDisplay(Channel ch, float metric, const DisplayUnits& u);
