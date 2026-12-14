// Test-only stand-in for LiveData: records every value the SSM code writes.
#pragma once
#include <Arduino.h>
#include "Pids.h"
#include "Config.h"
struct SimLive { float v[CH_COUNT]; uint32_t t[CH_COUNT]; int n[CH_COUNT]; void set(Channel c, float x, uint32_t now) { v[c] = x; t[c] = now; n[c]++; } };
extern SimLive gLive;
