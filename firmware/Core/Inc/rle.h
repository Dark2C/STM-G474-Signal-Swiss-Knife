#ifndef G474_RLE_H
#define G474_RLE_H
#include <stdint.h>
#include <stddef.h>
/* Byte RLE: [count_lo, count_hi, value], count 1..65535.
 * Return 0 if the complete encoding will not fit in cap. The caller must
 * retain the original input on failure. src and dst must not overlap.
 * Skip equal aligned words cheaply for long runs (e.g. constant input).
 * memcpy avoids aliasing violations; no unaligned word loads are required. */
static inline size_t rle_encode(uint8_t *dst, size_t cap,
                                const uint8_t *src, size_t len)
{
    size_t i = 0, out = 0;
    if (len > UINT16_MAX) return 0;
    while (i < len) {
        if (cap - out < 3u) return 0;
        size_t start = i;
        uint8_t v = src[i++];
        uint32_t repeated = (uint32_t)v * 0x01010101u;
        while (i < len && (i & 3u) && src[i] == v) ++i;
        if (!(i & 3u)) {
            while (len - i >= 4u) {
                uint32_t word;
                __builtin_memcpy(&word, src+i, 4u);
                if (word != repeated) break;
                i += 4u;
            }
        }
        while (i < len && src[i] == v) ++i;
        size_t count = i - start;
        dst[out++] = (uint8_t)count;
        dst[out++] = (uint8_t)(count >> 8);
        dst[out++] = v;
    }
    return out;
}
#endif
