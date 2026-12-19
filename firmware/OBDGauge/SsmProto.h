/*
 * SsmProto.h — Subaru Select Monitor protocols, pure C++ (unit-tested on a PC)
 * ---------------------------------------------------------------------------
 * SSM2 (1999+ K-line, 4800 8N1): packets 0x80 <dst> <src> <len> <data...> <sum>,
 *   ECU = 0x10, tester = 0xF0, sum = low byte of the sum of all bytes.
 *   BF -> FF + SYS ID(3) + ROM ID(5) + capability bytes (32/48/96);
 *   A8 00 <addr24>... -> E8 <byte per address>.
 *   The parameter list and capability bits below follow FreeSSM/RomRaider
 *   (first capability byte = byte 1, bit n = mask 1 << (n-1)).
 *
 * SSM1 (older ECUs, 1953 8E1, 5 V TTL RX/TX lines):
 *   78 <msb> <lsb> 00 = read address: the ECU then streams <msb> <lsb> <data>
 *   frames until 12 00 00 00 (stop). ROM ID: start any read, then send
 *   00 46 48 49; the ECU repeats its 3-byte ID (first byte 0x7_ for engines).
 *   Memory maps differ per ECU, so SSM1 values come from a user map string:
 *     "rpm:1338:25, speed:1336:2, coolant:1337:1:-50, batt:1335:0.08"
 *   = channel label : hex address : scale [: offset]  (value = raw*scale+offset)
 * ---------------------------------------------------------------------------
 */
#pragma once
#include <stdint.h>
#include <stddef.h>
#include "Pids.h"
#include "ElmParse.h"   // Dtc

namespace ssm2 {

static const uint8_t ECU = 0x10;
static const uint8_t TESTER = 0xF0;
static const int MAX_PACKET = 260;

// Build a request packet (tester -> dst). Returns its length.
size_t buildPacket(uint8_t dst, const uint8_t* data, size_t n, uint8_t* out);

// Find a complete, checksum-valid packet from `src` to the tester in buf
// (skipping our own echoed request and any noise). On success *data points at
// the payload (command byte first), *dataLen its length; returns bytes consumed
// up to the end of that packet. Returns 0 if none complete yet, -1 on a bad
// checksum (consumed = up to the bad packet).
int findResponse(const uint8_t* buf, size_t len, uint8_t src, const uint8_t** data, size_t* dataLen);

struct InitInfo {
    uint8_t sysId[3];
    uint8_t romId[5];
    const uint8_t* flags;   // points into the reply
    size_t  nflags;
};
// Parse the FF reply payload (after findResponse). False if malformed.
bool parseInit(const uint8_t* data, size_t n, InitInfo& out);

// Channels the ECU says it supports.
ChannelMask supported(const InitInfo& info);

// Build an "A8 00 addr..." read for the wanted+supported channels.
// Fills order[] with the channels in request order; returns payload length
// (0 if nothing to read). maxChannels caps the request size.
size_t buildRead(ChannelMask want, ChannelMask supported, uint8_t* payload, size_t cap,
                 Channel* order, int* nOrder, int maxChannels = 32);

// ── Trouble codes ──
// Addresses to read for the ECU's trouble codes, as (current, memorized)
// pairs: out[2k] = current byte, out[2k+1] = memorized byte. Which ranges
// exist and whether the ECU uses old Subaru 2-digit codes or P-codes both
// come from its capability bytes. Returns the number of addresses.
int dtcAddresses(const InitInfo& info, uint32_t* out, int cap);
// Turn the bytes read from those addresses into codes. Returns count.
int decodeDtcs(const InitInfo& info, const uint32_t* addrs, const uint8_t* vals, int n, Dtc* out, int cap);
// Clear memory: write 0x40 to 0x000060 (B8 single-byte write). Also resets
// the ECU's learned values (fuel trims, idle), like a battery disconnect.
size_t buildClearMemory(uint8_t* payload);

// ── Switches (on/off states) ──
struct SwitchDef { uint8_t flagByte, flagBit; uint16_t addr; const char* name; };
extern const SwitchDef kSwitches[];
extern const int kNSwitches;
bool switchSupported(const InitInfo& info, const SwitchDef& s);
inline bool switchOn(const SwitchDef& s, uint8_t v) { return v & (1u << (s.flagBit - 1)); }

// Decode an E8 reply for the request built above.
typedef void (*ValueCb)(Channel ch, float v, void* ctx);
int decodeRead(const uint8_t* data, size_t n, const Channel* order, int nOrder, ValueCb cb, void* ctx);

} // namespace ssm2

namespace ssm1 {

struct MapEntry { Channel ch; uint16_t addr; float scale; float offset; };

// Parse the user map string. Unknown labels / bad entries are skipped.
int parseMap(const char* s, MapEntry* out, int cap);

// Latest complete <msb lsb data> frame for addr in the buffer, confirmed by
// the frame before it (frames may be misaligned at the start). True if found.
bool findFrame(const uint8_t* buf, size_t n, uint16_t addr, uint8_t& data);

// Built-in address map for a known ROM ID (used when ssm1_map is empty).
// Returns the number of entries (0 = unknown ECU) and a short description.
int builtinMap(const uint8_t id[3], MapEntry* out, int cap, const char** name);

// Trouble codes, for ECUs whose code bytes are known: (current, memorized)
// address pairs like SSM2. Returns the number of addresses (0 = unknown).
int dtcAddresses(const uint8_t id[3], uint16_t* out, int cap);
int decodeDtcs(const uint8_t id[3], const uint16_t* addrs, const uint8_t* vals, int n, Dtc* out, int cap);

// 3-byte ROM ID repeated in the buffer (seen at least twice), newest first.
// probeAddr = the address the ECU was streaming before the ID request: its
// <data hi lo> frames repeat too and must not be taken for an ID.
bool findRomId(const uint8_t* buf, size_t n, uint8_t id[3], uint16_t probeAddr);

inline void readCmd(uint16_t addr, uint8_t out[4]) { out[0] = 0x78; out[1] = addr >> 8; out[2] = addr & 0xFF; out[3] = 0; }
static const uint8_t STOP[4]  = {0x12, 0x00, 0x00, 0x00};
static const uint8_t ROMID[4] = {0x00, 0x46, 0x48, 0x49};

} // namespace ssm1
