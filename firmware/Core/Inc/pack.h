#ifndef G474_PACK_H
#define G474_PACK_H
#include <stdint.h>
#include <stddef.h>
/* Little-endian Cortex-M4. One byte per DMA sample, PC0 in bit 0.
 * Multiplication gathers four low bits in chronological order. */
static inline uint32_t gather4(uint32_t x)
{
    return ((x & 0x01010101u) * 0x01020408u) >> 24;
}
static inline void pack_samples(uint8_t *dst, const volatile uint32_t *src, size_t bytes)
{
    for (size_t i = 0; i < bytes; ++i) {
        uint32_t a = src[2*i], b = src[2*i+1];
        dst[i] = (uint8_t)(gather4(a) | (gather4(b) << 4));
    }
}
#endif
