/*
 * Obd.h — the OBD task: link management, ELM327 init and PID polling
 * ---------------------------------------------------------------------------
 * Runs as its own FreeRTOS task (core 0 on dual-core chips) so slow adapter
 * replies never stall the display. The UI tells it which channels are on
 * screen (obdSetWanted) and it polls only those, fast ones every cycle.
 * On CAN cars it batches up to 6 PIDs per request and appends the ELM327
 * "expected responses" digit (lines of data, not ECUs), which is several times
 * faster than one PID per request; both fall back automatically if the adapter/ECU doesn't cope.
 * ---------------------------------------------------------------------------
 */
#pragma once
#include <Arduino.h>
#include "Pids.h"
#include "ElmParse.h"

enum ObdState : uint8_t {
    OBD_LINKING,      // joining Wi-Fi / pairing Bluetooth
    OBD_LINK_FAIL,    // link failed; retrying
    OBD_INIT,         // ATZ / ATE0 / ...
    OBD_SEARCHING,    // 0100, protocol search
    OBD_NO_ECU,       // adapter OK, car not answering (ignition off?)
    OBD_RUNNING,      // polling live data
};

struct ObdStatus {
    ObdState state = OBD_LINKING;
    char     link[12] = "";
    char     detail[40] = "";
    char     elm[24] = "";
    char     protocol[20] = "";
    int      protoNum = 0;
    bool     multiPid = false;
    float    rate = 0;            // PID values per second
    char     error[48] = "";
    bool     milKnown = false;
    bool     milOn = false;
    uint8_t  dtcCount = 0;
};

static const int MAX_DTCS = 24;

struct DtcReport {
    uint32_t seq = 0;            // increments when a read/clear finishes
    bool     busy = false;
    bool     ok = false;
    bool     milKnown = false, milOn = false;
    uint8_t  milCount = 0;
    int      count = 0;
    Dtc      codes[MAX_DTCS];
    char     message[48] = "";
};

void      obdBegin();
void      obdSetWanted(ChannelMask m, bool perfMode);
void      obdRelink();                    // settings changed: reconnect
ObdStatus obdStatus();
const char* obdStateName(ObdState s);
bool      obdChannelSupported(Channel ch); // false if the car said no (unknown -> true)

void      obdReadDtcs();
void      obdClearDtcs();
void      obdDtcReport(DtcReport& out);

// Send a raw command (console/web). The reply is printed to Serial and kept.
void      obdRaw(const char* cmd);
String    obdRawReply(uint32_t* seq = nullptr);
