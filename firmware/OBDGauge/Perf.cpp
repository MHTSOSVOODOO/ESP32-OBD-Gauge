#include "Perf.h"

static const float MPH = 1.609344f;

PerfTimer::PerfTimer() {
    for (int i = 0; i < N; ++i) _best[i] = NAN;
    setTargets(false);
}

void PerfTimer::setTargets(bool imperial) {
    if (imperial) {
        _t[0] = {0, 30 * MPH, 0};   _name[0] = "0-30 mph";
        _t[1] = {0, 60 * MPH, 0};   _name[1] = "0-60 mph";
        _t[2] = {50 * MPH, 70 * MPH, 0}; _name[2] = "50-70 mph";
        _t[3] = {0, 0, 402.336f};   _name[3] = "1/4 mile";
    } else {
        _t[0] = {0, 50, 0};         _name[0] = "0-50";
        _t[1] = {0, 100, 0};        _name[1] = "0-100";
        _t[2] = {80, 120, 0};       _name[2] = "80-120";
        _t[3] = {0, 0, 400.0f};     _name[3] = "0-400 m";
    }
    reset();
}

void PerfTimer::reset() {
    _state = WAIT_STOP;
    _still = false;
    _dist = 0; _peak = 0; _trap = NAN;
    for (int i = 0; i < N; ++i) { _res[i] = NAN; _cross[i][0] = _cross[i][1] = NAN; }
}

void PerfTimer::abort() {
    if (_state == RUNNING) _state = DONE;
    else if (_state == READY) _state = WAIT_STOP;
}

float PerfTimer::elapsed(uint32_t now) const {
    if (_state == RUNNING) return (now - _launchMs) / 1000.0f;
    if (_state == DONE)    return (_prevMs - _launchMs) / 1000.0f;
    return 0;
}

void PerfTimer::record(int i, float secs) {
    _res[i] = secs;
    if (isnan(_best[i]) || secs < _best[i]) { _best[i] = secs; _bestChanged = true; }
}

void PerfTimer::startRun(float v, uint32_t ms) {
    _state = RUNNING;
    _launchMs = _lastZeroMs;            // linear interpolation back to the last 0 sample
    _prevMs = _lastZeroMs;
    _prevV = 0;
    _dist = 0; _peak = 0; _trap = NAN;
    for (int i = 0; i < N; ++i) {
        _res[i] = NAN;
        _cross[i][0] = (_t[i].from == 0) ? 0.0f : NAN;
        _cross[i][1] = NAN;
    }
    step(v, ms);
}

void PerfTimer::step(float v, uint32_t ms) {
    const float t0 = (_prevMs - _launchMs) / 1000.0f;
    const float t1 = (ms - _launchMs) / 1000.0f;
    const float dt = t1 - t0;
    if (dt <= 0) return;

    for (int i = 0; i < N; ++i) {
        if (_t[i].dist > 0) continue;
        for (int k = 0; k < 2; ++k) {
            float x = k ? _t[i].to : _t[i].from;
            if (!isnan(_cross[i][k]) || x <= 0) continue;
            if (_prevV < x && v >= x)
                _cross[i][k] = t0 + (x - _prevV) / (v - _prevV) * dt;
        }
        if (isnan(_res[i]) && !isnan(_cross[i][0]) && !isnan(_cross[i][1]))
            record(i, _cross[i][1] - _cross[i][0]);
    }

    float dPrev = _dist;
    _dist += (_prevV + v) * 0.5f / 3.6f * dt;
    for (int i = 0; i < N; ++i) {
        if (_t[i].dist <= 0 || !isnan(_res[i])) continue;
        if (dPrev < _t[i].dist && _dist >= _t[i].dist) {
            float f = (_t[i].dist - dPrev) / (_dist - dPrev);
            record(i, t0 + f * dt);
            _trap = _prevV + f * (v - _prevV);
        }
    }
    if (v > _peak) _peak = v;
    _prevV = v;
    _prevMs = ms;
}

void PerfTimer::feed(float v, uint32_t ms) {
    const bool stopped = v < 0.5f;
    if (stopped) {
        if (!_still) { _still = true; _stillSince = ms; }
        _lastZeroMs = ms;
    } else {
        _still = false;
    }

    switch (_state) {
        case WAIT_STOP:
            if (_still && ms - _stillSince >= 1000) _state = READY;
            break;
        case READY:
            if (!stopped) {
                // Only a launch seen with fresh samples counts; after a gap we
                // don't know when the car started moving.
                if (ms - _lastZeroMs <= MAX_GAP_MS) startRun(v, ms);
                else _state = WAIT_STOP;
            }
            break;
        case RUNNING:
            if (ms - _prevMs > MAX_GAP_MS) { _state = DONE; break; }   // data gap: stop, keep earlier results
            step(v, ms);
            if (stopped || v < _peak - 5.0f || (ms - _launchMs) > 60000) _state = DONE;
            break;
        case DONE:
            // results stay on screen; re-arm once the car has been stopped 2 s
            if (_still && ms - _stillSince >= 2000) _state = READY;
            break;
    }
}
