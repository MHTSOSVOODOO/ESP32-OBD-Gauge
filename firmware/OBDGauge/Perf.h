/*
 * Perf.h — acceleration timer (0-100, 80-120, 0-400 m ...) from OBD speed
 * ---------------------------------------------------------------------------
 * Pure C++. Feed it every speed sample with its timestamp; threshold crossing
 * times are linearly interpolated between samples and distance is integrated
 * with the trapezoid rule, so results are better than the raw sample rate.
 * OBD speed is 1 km/h resolution and is usually what the dash shows, so treat
 * results as "good for comparing runs", not as a calibrated GPS timer.
 * ---------------------------------------------------------------------------
 */
#pragma once
#include <stdint.h>
#include <math.h>

class PerfTimer {
public:
    enum State : uint8_t { WAIT_STOP, READY, RUNNING, DONE };
    static const int N = 4;
    static const uint32_t MAX_GAP_MS = 1500;   // longer sample gaps invalidate a launch/run

    PerfTimer();
    void setTargets(bool imperial);
    void reset();                              // back to WAIT_STOP, results cleared
    void feed(float speedKmh, uint32_t ms);
    // Speed data stopped arriving: end a run without inventing results.
    void abort();

    State state() const { return _state; }
    float result(int i) const { return _res[i]; }           // seconds or NAN
    float best(int i) const   { return _best[i]; }
    void  setBest(int i, float v) { _best[i] = v; }
    bool  takeBestsChanged() { bool c = _bestChanged; _bestChanged = false; return c; }
    const char* name(int i) const { return _name[i]; }
    float elapsed(uint32_t now) const;                      // s since launch
    float distance() const { return _dist; }                // m
    float peak() const { return _peak; }                    // km/h
    float trapSpeed() const { return _trap; }               // km/h at distance target

private:
    struct Target { float from, to; float dist; };          // dist > 0 = distance target
    Target _t[N];
    const char* _name[N];
    float _res[N], _best[N];
    float _cross[N][2];                                     // crossing time of from/to (s)
    State _state = WAIT_STOP;
    uint32_t _stillSince = 0, _lastZeroMs = 0, _launchMs = 0, _prevMs = 0;
    float _prevV = 0, _dist = 0, _peak = 0, _trap = NAN;
    bool _still = false, _bestChanged = false;

    void startRun(float v, uint32_t ms);
    void step(float v, uint32_t ms);
    void record(int i, float secs);
};
