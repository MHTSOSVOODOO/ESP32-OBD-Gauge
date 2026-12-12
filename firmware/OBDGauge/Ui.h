#pragma once
#include <Arduino.h>

void uiBegin();     // display init, frame buffers, splash (call first: needs DMA RAM)
void uiStart();     // pages, first-boot touch calibration (after obdBegin/webBegin)
void uiLoop();      // input, page logic, frame rendering (call every loop)
void uiApplyDisplaySettings();
void uiUnitsChanged();
