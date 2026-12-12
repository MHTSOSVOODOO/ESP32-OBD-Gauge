/*
 * ElmSim.h — a fake ELM327 + car, for the Demo link and for unit tests
 * ---------------------------------------------------------------------------
 * Answers AT commands and mode 01/03/04/07/0A requests the way a real ELM327
 * on a CAN (ISO 15765, 11 bit / 500k) car would, including multi-PID requests
 * and ISO-TP multi-frame formatting, so Demo mode exercises the exact same
 * parser and polling code as a real adapter. The "car" runs a 70 s loop:
 * idle, a launch through the gears, cruise, a second pull, then braking.
 * Pure C++ (no Arduino).
 * ---------------------------------------------------------------------------
 */
#pragma once
#include <stdint.h>
#include <stddef.h>

struct SimCar {
    float rpm, speed, throttle, map, coolant, iat, oil, maf, timing;
    float stft, ltft, volts, fuel, lambda;
    uint32_t runtime;
};

class ElmSim {
public:
    ElmSim();
    // Handle one command (no trailing CR). Writes the reply including the
    // final "\r\r>" prompt into out. Returns bytes written.
    size_t handle(const char* cmd, uint32_t nowMs, char* out, size_t cap);
    // Car state at a given time (exposed for tests).
    static SimCar carAt(uint32_t ms);
    void setDtcsCleared(bool c) { _cleared = c; }

private:
    bool _cleared = false;
    bool _echo = true;
    bool _spaces = true;
    bool _connected = false;
};
