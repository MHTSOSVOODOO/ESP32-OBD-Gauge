/*
 * Input.h — keys: rotary encoder + SELECT / BACK / ACTION buttons (HAS_ENCODER
 *           boards), or two buttons (HAS_BUTTONS2, T-Display)
 * ---------------------------------------------------------------------------
 * Two-button mapping (T-Display):
 *   NEXT short = CW (next item / page, +)   NEXT held = CCW, repeating (previous, -)
 *   SEL  short = SELECT                     SEL  held = BACK
 *   both together = ACTION (clear codes, reset min/max ...)
 * ---------------------------------------------------------------------------
 * Same full-step encoder state table as the ESP32-Wardriving project, but run
 * from pin-change interrupts so detents aren't lost while a frame is drawn.
 * Buttons are active-low with internal pull-ups; a press shorter than a frame
 * is still caught (edge latched in the interrupt).
 * ---------------------------------------------------------------------------
 */
#pragma once
#include <Arduino.h>
#include "Config.h"

// On-screen hints for key-driven boards
#if HAS_BUTTONS2
  #define HINT_EDIT    "NEXT = +, hold NEXT = -, SEL = done"
  #define HINT_PICK    "SEL picks, hold SEL cancels"
  #define HINT_ACTION  "BOTH"
#else
  #define HINT_EDIT    "turn to change, SELECT = done"
  #define HINT_PICK    "SELECT picks, BACK cancels"
  #define HINT_ACTION  "ACT"
#endif

enum Key : uint8_t {
    KEY_NONE = 0,
    KEY_CW, KEY_CCW,
    KEY_SELECT, KEY_SELECT_LONG,
    KEY_BACK, KEY_BACK_LONG,
    KEY_ACTION, KEY_ACTION_LONG,
    KEY_CCW_REPEAT,   // auto-repeat of a held NEXT (two buttons): pages see it as KEY_CCW,
                      // but it never changes page (holding to scroll up a list stops at the top)
};

void inputBegin();
Key  inputPoll();     // next pending key event, or KEY_NONE
