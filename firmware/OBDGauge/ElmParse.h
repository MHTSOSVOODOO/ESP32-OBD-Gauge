/*
 * ElmParse.h — turn raw ELM327 replies into bytes, values and DTCs
 * ---------------------------------------------------------------------------
 * Pure C++ (no Arduino), unit-tested on a PC (see tests/).
 *
 * Assumes the adapter is set up with ATE0 (no echo), ATS0 (no spaces allowed
 * but tolerated), ATH0 (no headers) and ATCAF1 (CAN auto-formatting, default).
 * Handles: SEARCHING..., BUS INIT: ...OK, NO DATA, STOPPED, CAN ERROR,
 * UNABLE TO CONNECT, '?', several ECUs answering (one line each) and ISO-TP
 * multi-frame replies ("014" length line followed by "0:" "1:" ... frames).
 * ---------------------------------------------------------------------------
 */
#pragma once
#include <stdint.h>
#include <stddef.h>

enum class ElmStatus : uint8_t {
    Ok,          // got data (msgs filled) or a plain "OK"
    NoData,      // "NO DATA"
    Unable,      // "UNABLE TO CONNECT" (ignition off / wrong protocol)
    BusError,    // "BUS ERROR", "CAN ERROR", "BUS BUSY", "FB ERROR", "DATA ERROR"
    Stopped,     // "STOPPED" (request interrupted)
    Unknown,     // "?" — adapter didn't understand the command
    Error,       // "ERROR" or anything unparseable
    Empty,       // nothing at all
};

static const int ELM_MAX_MSGS  = 6;
static const int ELM_MAX_BYTES = 72;

struct ElmMsg {
    uint8_t len = 0;
    uint8_t d[ELM_MAX_BYTES];
};

struct ElmReply {
    ElmStatus status = ElmStatus::Empty;
    int       count  = 0;              // number of messages
    ElmMsg    msg[ELM_MAX_MSGS];
};

// Parse a full reply (everything before the '>' prompt).
void elmParse(const char* text, ElmReply& out);

// Human readable status name.
const char* elmStatusName(ElmStatus s);

// ── Mode 01 ───────────────────────────────────────────────────────────────
// Walk all "41 <pid> <data...>" groups in the reply (handles multi-PID replies
// and several ECUs). Calls cb(pid, data, ctx) for each PID we know the length of.
typedef void (*PidCallback)(uint8_t pid, const uint8_t* data, void* ctx);
int  elmForEachPid(const ElmReply& r, PidCallback cb, void* ctx);

// Merge a "supported PIDs" reply (0100/0120/0140/0160) into a 256-bit map.
// Returns true if the reply contained the requested range.
// Lines of data the adapter will print for a service-01 request of these PIDs,
// for the ELM327's "expected responses" digit. The digit counts lines (CAN
// frames), not ECUs: too small a number cuts a multi-frame reply short. This
// is an upper bound (ecus answering, each with everything), which only costs
// the adapter's normal wait. 0 = doesn't fit one hex digit: leave it out.
int elmExpectedLines(const uint8_t* pids, int n, int ecus);
bool elmSupportedPids(const ElmReply& r, uint8_t base, uint8_t supported[32]);
inline bool pidSupported(const uint8_t supported[32], uint8_t pid) {
    return supported[pid >> 3] & (0x80 >> (pid & 7));
}

// ── Diagnostic trouble codes ─────────────────────────────────────────────
// kind: OBD mode 3 / 7 / 0x0A, or Subaru SSM DTC_SSM_CURRENT / DTC_SSM_MEMORIZED.
struct Dtc { char code[8]; uint8_t kind; };   // "P0301", or "SU24" (old Subaru 2-digit code)
static const uint8_t DTC_SSM_CURRENT = 0x10, DTC_SSM_MEMORIZED = 0x11;

// Format 2 raw bytes as "P0301".
void dtcFormat(uint8_t a, uint8_t b, char out[6]);

// Decode a mode 03 / 07 / 0A reply. isCan: the active protocol is CAN (6..9),
// where a count byte follows the service id. Returns number of codes written.
int elmParseDtcs(const ElmReply& r, uint8_t mode, bool isCan, Dtc* out, int cap);

// True if any message in the reply is for service id sid (e.g. 0x43, 0x44).
bool elmHasService(const ElmReply& r, uint8_t sid);

// Mode 01 PID 01: MIL lamp + stored DTC count.
bool elmParseMonitorStatus(const ElmReply& r, bool& milOn, uint8_t& dtcCount);

// ── Misc AT replies ───────────────────────────────────────────────────────
// "ATRV" -> "12.6V"
bool  elmParseVoltage(const char* text, float& volts);
// "ATDPN" -> "A6" / "6"  -> 6 ; returns 0 on failure
int   elmParseProtocolNumber(const char* text);
bool  elmProtocolIsCan(int proto);
const char* elmProtocolName(int proto);
// "ATZ"/"ATI" -> copies the "ELM327 v1.5" part into out.
bool  elmParseVersion(const char* text, char* out, size_t cap);
