#pragma once
#include <Arduino.h>

void uiBegin();     // display init, splash, first-boot touch calibration
void uiLoop();      // input, page logic, frame rendering (call every loop)
void uiApplyDisplaySettings();
void uiUnitsChanged();
