#include "Scale43.h"

namespace scale43 {
namespace {

inline uint16_t unswap(uint16_t v) { return (uint16_t)((v >> 8) | (v << 8)); }

// Blend two native RGB565 colours: (a * (4 - f) + b * f) / 4, f = 0..3.
inline uint16_t mix(uint16_t a, uint16_t b, unsigned f) {
    if (f == 0 || a == b) return a;
    const unsigned g = 4 - f;
    unsigned r  = (((a >> 11) & 31) * g + ((b >> 11) & 31) * f + 2) >> 2;
    unsigned gr = (((a >> 5) & 63) * g + ((b >> 5) & 63) * f + 2) >> 2;
    unsigned bl = ((a & 31) * g + (b & 31) * f + 2) >> 2;
    return (uint16_t)((r << 11) | (gr << 5) | bl);
}

// One source row (swapped) -> one widened row (native).
void widen(const uint16_t* row, int srcW, uint16_t* dst) {
    const int outW = outSize(srcW);
    for (int k = 0; k < outW; ++k) {
        int p = 3 * k, i = p >> 2;
        unsigned f = p & 3;
        int j = i + 1 < srcW ? i + 1 : i;
        dst[k] = mix(unswap(row[i]), unswap(row[j]), f);
    }
}

} // namespace

void strip(const uint16_t* src, int srcW, int srcRows, uint16_t* out, uint16_t* line) {
    const int outW = outSize(srcW);
    const int outRows = srcRows * 4 / 3;
    uint16_t* l0 = line;            // widened source row cached in l0 / l1
    uint16_t* l1 = line + outW;
    int c0 = -1, c1 = -1;
    for (int r = 0; r < outRows; ++r) {
        int p = 3 * r, i = p >> 2;
        unsigned f = p & 3;
        // keep rows i and i+1 widened (they only move forward)
        if (c0 != i) {
            if (c1 == i) { uint16_t* t = l0; l0 = l1; l1 = t; c0 = i; c1 = -1; }
            else { widen(src + i * srcW, srcW, l0); c0 = i; }
        }
        if (f && c1 != i + 1) { widen(src + (i + 1) * srcW, srcW, l1); c1 = i + 1; }
        uint16_t* o = out + r * outW;
        if (!f) for (int k = 0; k < outW; ++k) o[k] = unswap(l0[k]);
        else    for (int k = 0; k < outW; ++k) o[k] = unswap(mix(l0[k], l1[k], f));
    }
}

} // namespace scale43
