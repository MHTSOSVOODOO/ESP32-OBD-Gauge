/*
 * Input.h — rotary encoder + SELECT / BACK / ACTION buttons (HAS_ENCODER boards)
 * ---------------------------------------------------------------------------
 * Same full-step encoder state table as the ESP32-Wardriving project, but run
 * from pin-change interrupts so detents aren't lost while a frame is drawn.
 * Buttons are active-low with internal pull-ups; a press shorter than a frame
 * is still caught (edge latched in the interrupt).
 * ---------------------------------------------------------------------------
 */
#pragma once
#include <Arduino.h>

enum Key : uint8_t {
    KEY_NONE = 0,
    KEY_CW, KEY_CCW,
    KEY_SELECT, KEY_SELECT_LONG,
    KEY_BACK, KEY_BACK_LONG,
    KEY_ACTION, KEY_ACTION_LONG,
};

void inputBegin();
Key  inputPoll();     // next pending key event, or KEY_NONE
