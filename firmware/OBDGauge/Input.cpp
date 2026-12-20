#include "Input.h"
#include "Config.h"

#if HAS_ENCODER

namespace {

// Ben Buxton's full-step table (as in ESP32-Wardriving/Input.cpp): only a
// complete detent emits a direction, so contact bounce never adds steps.
#define R_START     0x0
#define R_CW_FINAL  0x1
#define R_CW_BEGIN  0x2
#define R_CW_NEXT   0x3
#define R_CCW_BEGIN 0x4
#define R_CCW_FINAL 0x5
#define R_CCW_NEXT  0x6
#define DIR_CW      0x10
#define DIR_CCW     0x20

const uint8_t kTable[7][4] = {
    {R_START,    R_CW_BEGIN,  R_CCW_BEGIN, R_START},
    {R_CW_NEXT,  R_START,     R_CW_FINAL,  R_START | DIR_CW},
    {R_CW_NEXT,  R_CW_BEGIN,  R_START,     R_START},
    {R_CW_NEXT,  R_CW_BEGIN,  R_CW_FINAL,  R_START},
    {R_CCW_NEXT, R_START,     R_CCW_BEGIN, R_START},
    {R_CCW_NEXT, R_CCW_FINAL, R_START,     R_START | DIR_CCW},
    {R_CCW_NEXT, R_CCW_FINAL, R_CCW_BEGIN, R_START},
};

volatile uint8_t s_encState = R_START;
volatile int     s_delta = 0;
portMUX_TYPE     s_mux = portMUX_INITIALIZER_UNLOCKED;

void ARDUINO_ISR_ATTR encoderIsr() {
    uint8_t pins = (uint8_t)((digitalRead(PIN_ENC_B) << 1) | digitalRead(PIN_ENC_A));
    portENTER_CRITICAL_ISR(&s_mux);
    s_encState = kTable[s_encState & 0x0F][pins];
    uint8_t dir = s_encState & 0x30;
    if (dir == DIR_CW) s_delta = s_delta + 1;
    else if (dir == DIR_CCW) s_delta = s_delta - 1;
    portEXIT_CRITICAL_ISR(&s_mux);
}

struct Button {
    uint8_t  pin;
    Key      shortKey, longKey;
    bool     down;               // debounced state
    uint32_t since;              // when it went down
    bool     longSent;
    uint32_t upSince;            // when it last read released while down (0 = not)
    volatile bool fell;          // a press edge seen by the interrupt
    volatile uint32_t fellAt;
};

Button s_btn[3] = {
    {PIN_ENC_SW,   KEY_SELECT, KEY_SELECT_LONG, false, 0, false, 0, false, 0},
    {PIN_BTN_BACK, KEY_BACK,   KEY_BACK_LONG,   false, 0, false, false, 0},
    {PIN_BTN_ACT,  KEY_ACTION, KEY_ACTION_LONG, false, 0, false, 0, false, 0},
};

void ARDUINO_ISR_ATTR buttonIsr(void* arg) {
    Button* b = (Button*)arg;
    uint32_t now = millis();
    if (!b->fell && now - b->fellAt > 30) { b->fell = true; b->fellAt = now; }
}

const int QMAX = 8;
Key s_q[QMAX];
int s_qn = 0;
void push(Key k) { if (s_qn < QMAX) s_q[s_qn++] = k; }

const uint32_t DEBOUNCE_MS = 25;

} // namespace

void inputBegin() {
    pinMode(PIN_ENC_A, INPUT_PULLUP);
    pinMode(PIN_ENC_B, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encoderIsr, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encoderIsr, CHANGE);
    for (Button& b : s_btn) {
        pinMode(b.pin, INPUT_PULLUP);
        attachInterruptArg(digitalPinToInterrupt(b.pin), buttonIsr, &b, FALLING);
    }
}

Key inputPoll() {
    // encoder
    int d;
    portENTER_CRITICAL(&s_mux);
    d = s_delta;
    s_delta = 0;
    portEXIT_CRITICAL(&s_mux);
    for (; d > 0; --d) push(KEY_CW);
    for (; d < 0; ++d) push(KEY_CCW);

    // buttons
    uint32_t now = millis();
    for (Button& b : s_btn) {
        bool level = digitalRead(b.pin) == LOW;
        if (!b.down) {
            if (b.fell && now - b.fellAt >= DEBOUNCE_MS) {
                b.fell = false;
                if (level) { b.down = true; b.since = b.fellAt; b.longSent = false; }
                else push(b.shortKey);                    // pressed and released between polls
            }
        } else {
            if (level) {
                b.upSince = 0;
                if (!b.longSent && now - b.since >= BUTTON_LONG_MS) { b.longSent = true; push(b.longKey); }
            } else if (!b.upSince) {
                b.upSince = now ? now : 1;                // released: wait for it to stay released
            } else if (now - b.upSince >= DEBOUNCE_MS && now - b.since >= DEBOUNCE_MS) {
                b.down = false;
                b.upSince = 0;
                // Contact bounce on release must not count as a new press:
                // the interrupt ignores edges for 30 ms after fellAt.
                b.fellAt = now;
                b.fell = false;
                if (!b.longSent) push(b.shortKey);
            }
        }
    }

    if (s_qn == 0) return KEY_NONE;
    Key k = s_q[0];
    for (int i = 1; i < s_qn; ++i) s_q[i - 1] = s_q[i];
    --s_qn;
    return k;
}

#else

void inputBegin() {}
Key  inputPoll() { return KEY_NONE; }

#endif
