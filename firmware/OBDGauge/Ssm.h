/*
 * Ssm.h — Subaru Select Monitor link (SSM1 + SSM2) on UART2
 * ---------------------------------------------------------------------------
 * For 1990s Subarus on their stock ECU, which may speak no OBD-II at all.
 * No ELM327 is involved: the gauge talks to the ECU itself through
 *   - SSM2: an L9637D K-line transceiver on OBD pin 7 (4800 8N1), or
 *   - SSM1: the 5 V TTL Select Monitor lines (1953 8E1).
 * Both front-ends share one UART; the pins of the one not in use are left as
 * inputs. Everything here runs inside the OBD task.
 * ---------------------------------------------------------------------------
 */
#pragma once
#include <Arduino.h>
#include "Config.h"
#include "Pids.h"
#include "ElmParse.h"   // Dtc

enum SsmSelect : uint8_t { SSMSEL_AUTO = 0, SSMSEL_2 = 1, SSMSEL_1 = 2 };

struct SsmInfo {
    bool        ssm2 = false;
    char        romId[24] = "";     // "ROM 1E10522106" / "ROM 722510"
    ChannelMask supported = 0;      // SSM2: ECU capability bits; SSM1: the address map
    char        mapName[24] = "";   // SSM1: which built-in map is in use ("" = user map / none)
};

#if HAS_SSM
// Find the ECU. `map` is the SSM1 address map (Settings "ssm1_map").
bool        ssmConnect(uint8_t select, const char* map, SsmInfo& info, char* err, size_t errLen);
// Read due channels: SSM2 reads them all in one request, SSM1 reads the next
// one (one address at a time is all SSM1 can do). *asked = what was requested;
// returns the channels that got a value (written to gLive).
ChannelMask ssmPoll(ChannelMask due, ChannelMask* asked);
// Console / web explorer: "1338 1336" or "read 0E,0F" -> "1338=44 1336=19"
String      ssmRawRead(const char* args);
// Read current + memorized trouble codes (SSM2, or SSM1 ECUs with a known
// code table). Returns count, -1 if the ECU didn't answer, -2 if this ECU's
// code bytes aren't known.
int         ssmReadDtcs(Dtc* out, int cap);
// SSM2 only: clear the ECU's memory (codes and learned values).
bool        ssmClearMemory();
// SSM2 only: "Idle switch ON, Neutral off, ..." for the switches the ECU has.
String      ssmSwitchText();
bool        ssmIsSsm2();
void        ssmClose();
#endif
