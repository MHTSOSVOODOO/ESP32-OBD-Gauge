/*
 * Shrink916.h — shrink an RGB565 strip to 9/16 size by area averaging
 * ---------------------------------------------------------------------------
 * Used by boards whose panel is smaller than the 320x240 UI (the 1.14"
 * T-Display, 240x135): every 16 source pixels become 9, on both axes, so
 * round gauges stay round. Each output pixel is the exact area-weighted
 * average of the source pixels it covers, which keeps thin lines and small
 * text readable instead of dropping pixels. Pure C++ (unit-tested on a PC).
 *
 * Pixels are RGB565 stored byte-swapped, as LovyanGFX sprites keep them and
 * pushImageDMA() sends them.
 * ---------------------------------------------------------------------------
 */
#pragma once
#include <stdint.h>

namespace shrink916 {

// Output size for a source size that is a multiple of 16.
inline int outSize(int n) { return n * 9 / 16; }

// src: srcW x srcRows pixels; out: outSize(srcW) x outSize(srcRows) pixels.
// srcW and srcRows must be multiples of 16.
void strip(const uint16_t* src, int srcW, int srcRows, uint16_t* out);

} // namespace shrink916
