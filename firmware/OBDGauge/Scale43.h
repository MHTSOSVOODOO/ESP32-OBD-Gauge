/*
 * Scale43.h — enlarge an RGB565 strip by 4/3 with bilinear smoothing
 * ---------------------------------------------------------------------------
 * Used by boards whose panel is bigger than the 320x240 UI (the 4.0" 480x320
 * board): every 3 source pixels become 4, on both axes, so round gauges stay
 * round. Pure C++ (unit-tested on a PC).
 *
 * Pixels are RGB565 stored byte-swapped, as LovyanGFX sprites keep them and
 * pushImageDMA() sends them.
 * ---------------------------------------------------------------------------
 */
#pragma once
#include <stdint.h>

namespace scale43 {

// Output size for a source size: ceil(n * 4 / 3).
inline int outSize(int n) { return (n * 4 + 2) / 3; }

// src:  srcW x (srcRows + 1) pixels. The extra last row is the first row of
//       the next strip (or a repeat of the last row), so strips join smoothly.
// out:  outSize(srcW) x (srcRows * 4 / 3) pixels. srcRows must be a multiple of 3.
// line: scratch, 2 * outSize(srcW) pixels.
void strip(const uint16_t* src, int srcW, int srcRows, uint16_t* out, uint16_t* line);

// Map a panel coordinate back to the UI (inverse of the scaling, with the
// output placed at offX). Result clamped to 0..uiSize-1.
inline int toUi(int panel, int offX, int uiSize) {
    int v = (panel - offX) * 3 / 4;
    return v < 0 ? 0 : v >= uiSize ? uiSize - 1 : v;
}

} // namespace scale43
