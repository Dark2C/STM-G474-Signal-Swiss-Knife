#ifndef G474_ADC_FOR_H
#define G474_ADC_FOR_H
#include <stdint.h>
#include <stddef.h>
/* ADC12: 1024 little-endian uint16 samples; 16 groups of 64.
 * FOR: min LE16, width u8 (0..12), 64 unsigned offsets LSB-first.
 * Delta: first sample LE16, (0x80 | width), 63 zigzag differences,
 * LSB-first, zero-padded to 8*width bytes. Select only if strictly smaller.
 * Both group types have the same maximum size and 3-byte header. */
#define FOR_GROUP 64u
#define FOR_SAMPLES 1024u
#define FOR_CAP ((FOR_SAMPLES/FOR_GROUP)*(3u+8u*12u))
#define FOR_DELTA_FLAG 0x80u
static inline uint32_t for_sample(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1]<<8);
}
static inline unsigned for_width(uint32_t v) {
    return v ? 32u-(unsigned)__builtin_clz(v) : 0u;
}
static inline uint32_t for_zigzag(uint32_t v, uint32_t prev) {
    int32_t d=(int32_t)v-(int32_t)prev;
    return d<0 ? (uint32_t)(-d)*2u-1u : (uint32_t)d*2u;
}
static inline size_t adc_for_encode(uint8_t *dst, size_t cap, const uint8_t *src) {
    size_t pos=0;
    for (size_t g=0; g<FOR_SAMPLES; g+=FOR_GROUP, src+=2u*FOR_GROUP) {
        uint32_t lo=4095, hi=0;
        for (size_t i=0;i<FOR_GROUP;++i) {
            uint32_t v=for_sample(src+2u*i);
            if (v<lo) lo=v;
            if (v>hi) hi=v;
        }
        if (hi>4095u) return 0;
        unsigned width=for_width(hi-lo);
        uint32_t base=lo;
        unsigned delta=0;
        /* Constant and one-bit FOR groups cannot be improved. Stop looking
         * as soon as any delta cannot fit in fewer bits than FOR. */
        if (width>=2u) {
            uint32_t first=for_sample(src), prev=first, largest=0;
            uint32_t limit=1u<<(width-1u);
            size_t i;
            for (i=1;i<FOR_GROUP;++i) {
                uint32_t v=for_sample(src+2u*i), z=for_zigzag(v,prev);
                if (z>=limit) break;
                largest |= z;
                prev=v;
            }
            if (i==FOR_GROUP) {
                unsigned dw=for_width(largest);
                if (dw && dw<width) { width=dw; base=first; delta=FOR_DELTA_FLAG; }
            }
        }
        if (pos+3u+8u*width>cap) return 0;
        dst[pos++]=(uint8_t)base; dst[pos++]=(uint8_t)(base>>8);
        dst[pos++]=(uint8_t)(width|delta);
        if (!width) continue;
        /* FOR offsets <=4 bits: eight samples fit in one 32-bit word.
         * Emit width bytes at a time; no per-sample byte-flush loop. */
        if (!delta && width<=4u) {
            for (size_t i=0;i<FOR_GROUP;i+=8u) {
                uint32_t acc=0;
                for (unsigned j=0;j<8u;++j)
                    acc |= (for_sample(src+2u*(i+j))-base)<<(j*width);
                for (unsigned j=0;j<width;++j) {
                    dst[pos++]=(uint8_t)acc; acc>>=8;
                }
            }
        } else if (!delta) {
            uint32_t acc=0; unsigned used=0;
            for (size_t i=0;i<FOR_GROUP;++i) {
                acc |= (for_sample(src+2u*i)-base)<<used;
                used += width;
                while (used>=8u) { dst[pos++]=(uint8_t)acc; acc>>=8; used-=8u; }
            }
        } else {
            size_t end=pos+8u*width;
            uint32_t acc=0, prev=base; unsigned used=0;
            for (size_t i=1;i<FOR_GROUP;++i) {
                uint32_t v=for_sample(src+2u*i);
                acc |= for_zigzag(v,prev)<<used;
                prev=v; used+=width;
                while (used>=8u) { dst[pos++]=(uint8_t)acc; acc>>=8; used-=8u; }
            }
            if (used) dst[pos++]=(uint8_t)acc;
            while (pos<end) dst[pos++]=0;
        }
    }
    return pos;
}
/* Strict canonical decoder, same group rules as host decode_for. */
static inline int adc_for_decode(uint16_t *dst, const uint8_t *src, size_t len) {
    size_t pos=0;
    if (len<48u || len>FOR_CAP || (len-48u)%8u) return 0;
    for (unsigned g=0;g<FOR_SAMPLES;g+=FOR_GROUP) {
        if (pos+3u>len) return 0;
        uint32_t base=for_sample(src+pos), tag=src[pos+2]; pos+=3;
        unsigned w=tag&127u, delta=tag&128u;
        if (base>4095u || w>12u || (delta && (!w || w==12u)) || pos+8u*w>len) return 0;
        uint32_t acc=0, used=0, largest=0, lo=4095, hi=0;
        size_t end=pos+8u*w;
        int32_t prev=(int32_t)base;
        for (unsigned i=0;i<64u;++i) {
            uint32_t z=0;
            if (!(delta && i==0)) {
                while (used<w) { acc|=(uint32_t)src[pos++]<<used; used+=8u; }
                z=acc&((1u<<w)-1u); acc>>=w; used-=w; largest|=z;
            }
            int32_t v=delta ? prev+((int32_t)(z>>1)^-(int32_t)(z&1u)) : (int32_t)(base+z);
            if (v<0 || v>4095) return 0;
            dst[g+i]=(uint16_t)v; prev=v;
            if ((uint32_t)v<lo) lo=(uint32_t)v;
            if ((uint32_t)v>hi) hi=(uint32_t)v;
        }
        if (acc) return 0;
        while(pos<end) if(src[pos++]) return 0;
        if (delta ? (for_width(largest)!=w || for_width(hi-lo)<=w) : (lo!=base || for_width(hi-lo)!=w)) return 0;
    }
    return pos==len;
}
#endif
