#include "LiveData.h"

LiveData gLive;

void LiveData::begin() {
    size_t bytes = sizeof(float) * CH_COUNT * HISTORY_LEN;
    _hist = (float*)malloc(bytes);
    if (_hist) for (size_t i = 0; i < (size_t)CH_COUNT * HISTORY_LEN; ++i) _hist[i] = NAN;
}

void LiveData::set(Channel ch, float v, uint32_t now) {
    if (ch >= CH_COUNT) return;
    if (now == 0) now = 1;
    portENTER_CRITICAL(&_mux);
    ChannelValue& c = _v[ch];
    c.value = v;
    c.stamp = now;
    if (!isnan(v)) {
        if (isnan(c.min) || v < c.min) c.min = v;
        if (isnan(c.max) || v > c.max) c.max = v;
    }
    portEXIT_CRITICAL(&_mux);
    _updates = _updates + 1;
}

ChannelValue LiveData::get(Channel ch) {
    ChannelValue c;
    if (ch >= CH_COUNT) return c;
    portENTER_CRITICAL(&_mux);
    c = _v[ch];
    portEXIT_CRITICAL(&_mux);
    return c;
}

bool LiveData::fresh(Channel ch, uint32_t maxAgeMs) {
    ChannelValue c = get(ch);
    return c.valid() && (millis() - c.stamp) <= maxAgeMs;
}

void LiveData::resetMinMax(Channel ch) {
    portENTER_CRITICAL(&_mux);
    _v[ch].min = _v[ch].max = _v[ch].value;
    portEXIT_CRITICAL(&_mux);
}

void LiveData::resetMinMax() {
    for (int i = 0; i < CH_COUNT; ++i) resetMinMax((Channel)i);
}

void LiveData::clearAll() {
    portENTER_CRITICAL(&_mux);
    for (auto& c : _v) c = ChannelValue();
    portEXIT_CRITICAL(&_mux);
}

void LiveData::tickHistory(uint32_t now) {
    if (!_hist || now - _lastHist < HISTORY_PERIOD_MS) return;
    _lastHist = now;
    for (int ch = 0; ch < CH_COUNT; ++ch) {
        ChannelValue c = get((Channel)ch);
        bool ok = c.valid() && (now - c.stamp) < 3000;
        _hist[ch * HISTORY_LEN + _head] = ok ? c.value : NAN;
    }
    _head = (_head + 1) % HISTORY_LEN;
}

void LiveData::history(Channel ch, float* out) {
    if (!_hist) { for (int i = 0; i < HISTORY_LEN; ++i) out[i] = NAN; return; }
    const float* h = _hist + ch * HISTORY_LEN;
    for (int i = 0; i < HISTORY_LEN; ++i) out[i] = h[(_head + i) % HISTORY_LEN];
}
