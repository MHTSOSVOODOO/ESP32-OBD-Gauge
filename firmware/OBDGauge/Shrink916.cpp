#include "Shrink916.h"

namespace shrink916 {
namespace {

// Output pixel j of each group of 9 covers source pixels [16j/9, 16(j+1)/9).
// first: first source pixel (within the group of 16); w: how much of each of
// the next three source pixels it covers, in ninths of a pixel (sum 16).
struct Tap { uint8_t first; uint8_t w[3]; };
const Tap kTaps[9] = {
    {0,  {9, 7, 0}}, {1,  {2, 9, 5}}, {3,  {4, 9, 3}},
    {5,  {6, 9, 1}}, {7,  {8, 8, 0}}, {8,  {1, 9, 6}},
    {10, {3, 9, 4}}, {12, {5, 9, 2}}, {14, {7, 9, 0}},
};

inline uint16_t unswap(uint16_t v) { return (uint16_t)((v >> 8) | (v << 8)); }

} // namespace

void strip(const uint16_t* src, int srcW, int srcRows, uint16_t* out) {
    const int outW = outSize(srcW), outRows = outSize(srcRows);
    for (int r = 0; r < outRows; ++r) {
        const Tap& ty = kTaps[r % 9];
        const int y0 = (r / 9) * 16 + ty.first;
        uint16_t* o = out + r * outW;
        for (int c = 0; c < outW; ++c) {
            const Tap& tx = kTaps[c % 9];
            const int x0 = (c / 9) * 16 + tx.first;
            unsigned sr = 0, sg = 0, sb = 0;
            for (int a = 0; a < 3; ++a) {
                const unsigned wy = ty.w[a];
                if (!wy) continue;                       // never reads past the strip
                const uint16_t* row = src + (y0 + a) * srcW + x0;
                for (int b = 0; b < 3; ++b) {
                    const unsigned w = wy * tx.w[b];
                    if (!w) continue;
                    const uint16_t p = unswap(row[b]);
                    sr += ((p >> 11) & 31) * w;
                    sg += ((p >> 5) & 63) * w;
                    sb += (p & 31) * w;
                }
            }
            // weights sum to 16 * 16 = 256: round and divide
            const unsigned rr = (sr + 128) >> 8, gg = (sg + 128) >> 8, bb = (sb + 128) >> 8;
            o[c] = unswap((uint16_t)((rr << 11) | (gg << 5) | bb));
        }
    }
}

} // namespace shrink916
