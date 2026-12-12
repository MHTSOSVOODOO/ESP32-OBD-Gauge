/*
 * LiveData.h — latest value, min/max and 60 s history for every channel
 * ---------------------------------------------------------------------------
 * Written by the OBD task (core 0), read by the UI / web server (core 1).
 * Reads take a short spinlock so a value/min/max triple is always consistent.
 * ---------------------------------------------------------------------------
 */
#pragma once
#include <Arduino.h>
#include "Pids.h"
#include "Config.h"

struct ChannelValue {
    float    value = NAN;
    float    min = NAN, max = NAN;
    uint32_t stamp = 0;          // millis() of the last update (0 = never)
    bool     valid() const { return stamp != 0 && !isnan(value); }
};

class LiveData {
public:
    void  begin();
    void  set(Channel ch, float v, uint32_t now);
    ChannelValue get(Channel ch);
    bool  fresh(Channel ch, uint32_t maxAgeMs);
    void  resetMinMax();
    void  resetMinMax(Channel ch);
    void  clearAll();
    // Copy the history (oldest first) into out[HISTORY_LEN]; NAN = no sample.
    void  history(Channel ch, float* out);
    // Call regularly (UI loop): pushes one history sample per period.
    void  tickHistory(uint32_t now);
    uint32_t updateCounter() const { return _updates; }

private:
    ChannelValue _v[CH_COUNT];
    float*   _hist = nullptr;    // CH_COUNT * HISTORY_LEN
    uint16_t _head = 0;
    uint32_t _lastHist = 0;
    volatile uint32_t _updates = 0;
    portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;
};

extern LiveData gLive;
