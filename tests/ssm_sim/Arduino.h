// Test-only stand-in for the Arduino core: virtual clock + a UART wired to a simulated ECU.
#pragma once
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>
#include <strings.h>
#include <string>
#include <vector>
#include <deque>
#include <functional>
#define INPUT 1
#define INPUT_PULLUP 2
#define SERIAL_8N1 1
#define SERIAL_8E1 2
extern uint64_t g_us;                       // virtual clock
inline uint32_t millis() { return (uint32_t)(g_us / 1000); }
void simAdvance(uint64_t us);
inline void delay(uint32_t ms) { simAdvance((uint64_t)ms * 1000); }
inline void vTaskDelay(uint32_t ticks) { simAdvance((uint64_t)ticks * 1000); }
#define pdMS_TO_TICKS(x) (x)
inline void pinMode(int, int) {}
struct String : std::string {
    String() {}
    String(const char* s) : std::string(s) {}
    String(const std::string& s) : std::string(s) {}
    String& operator+=(const char* s) { append(s); return *this; }
    const char* c_str() const { return std::string::c_str(); }
};
struct SimEcu {                              // implemented by the test
    virtual void onByte(uint8_t b) = 0;      // tester -> ECU
    virtual void tick() = 0;                 // produce bytes up to now
    virtual ~SimEcu() {}
};
class HardwareSerial {
public:
    std::deque<uint8_t> rx; SimEcu* ecu = nullptr; uint32_t baud = 0; int cfg = 0; int rxPin = -1, txPin = -1; bool echo = true;
    void setRxBufferSize(size_t) {}
    void begin(uint32_t b, int c, int r, int t) { baud = b; cfg = c; rxPin = r; txPin = t; rx.clear(); }
    void end() { baud = 0; rx.clear(); }
    int available() { if (ecu && baud) ecu->tick(); return (int)rx.size(); }
    int read() { if (rx.empty()) return -1; int b = rx.front(); rx.pop_front(); return b; }
    size_t write(const uint8_t* p, size_t n) {
        uint64_t perByte = (uint64_t)(cfg == SERIAL_8E1 ? 11 : 10) * 1000000 / (baud ? baud : 1);
        for (size_t i = 0; i < n; ++i) { simAdvance(perByte); if (echo && cfg == SERIAL_8N1) rx.push_back(p[i]); if (ecu && baud) ecu->onByte(p[i]); }
        return n;
    }
    void flush() {}
};
extern HardwareSerial Serial2;
