/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 LAP87 and contributors (https://github.com/LAP87/OpenDJI, sdr/)
 * Adapted here: fmt IQ88_22M — see tools/iqrec/ATTRIBUTION.md */
#ifndef FPVOS_IQ_PACK_H
#define FPVOS_IQ_PACK_H

#include <stdint.h>

#define IQP_MAGIC        0x31505149u
#define IQP_FMT_IQ88_27M 8u
#define IQP_FMT_IQ88_30M 12u
#define IQP_FMT_IQ88_22M 13u   /* 22.4 MS/s, 8+8-bit I/Q */
#define IQP_FMT_MASK     0x0fu
#define IQP_SHIFT_MAX_IQ88 8u
#define IQP_FRAME_MAX    65520u

#define IQP_IS_IQ88(f) \
    ((f) == IQP_FMT_IQ88_27M || (f) == IQP_FMT_IQ88_30M || (f) == IQP_FMT_IQ88_22M)

struct iqp_frame_hdr {
    uint32_t magic;
    uint16_t seq;
    uint8_t  fmt;
    uint8_t  shift;
    uint16_t n;
    uint16_t peak;
    uint32_t lost;
};

static inline uint32_t iqp_payload_bytes(uint32_t fmt, uint32_t n)
{
    const uint32_t f = fmt & IQP_FMT_MASK;
    if (IQP_IS_IQ88(f))
        return n * 2u;
    return n;
}

static inline uint32_t iqp_frame_bytes(uint32_t fmt, uint32_t n)
{
    return iqp_payload_bytes(fmt, n) + (uint32_t)sizeof(struct iqp_frame_hdr);
}

static inline __attribute__((always_inline)) uint32_t iqp_sat8(int32_t v)
{
#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
    int32_t r;
    __asm__("ssat %0, #8, %1" : "=r"(r) : "r"(v));
    return (uint32_t)r & 0xffu;
#else
    if (v < -128)
        v = -128;
    else if (v > 127)
        v = 127;
    return (uint32_t)v & 0xffu;
#endif
}

#define IQP_PEAK_UPDATE(pk, w)                                                                 \
    do {                                                                                       \
        int32_t i_ = (int16_t)((w) & 0xffffu), q_ = (int16_t)((w) >> 16);                      \
        if (i_ < 0)                                                                            \
            i_ = -i_;                                                                          \
        if (q_ < 0)                                                                            \
            q_ = -q_;                                                                          \
        if ((uint32_t)i_ > (pk))                                                               \
            (pk) = (uint32_t)i_;                                                               \
        if ((uint32_t)q_ > (pk))                                                               \
            (pk) = (uint32_t)q_;                                                               \
    } while (0)

static inline __attribute__((always_inline)) uint32_t iqp_b88_sat(uint32_t w, uint32_t sh)
{
    const int32_t iv = (int32_t)(int16_t)(w & 0xffffu) >> sh;
    const int32_t qv = (int32_t)w >> (16u + sh);
    return iqp_sat8(iv) | (iqp_sat8(qv) << 8);
}

static inline uint32_t iqp_pack_iq88(const uint32_t *src, uint32_t n, uint32_t shift, uint8_t *dst)
{
    if (shift > IQP_SHIFT_MAX_IQ88)
        shift = IQP_SHIFT_MAX_IQ88;
    uint32_t pk = 0u, k = 0u;
    if (n && ((uintptr_t)dst & 2u)) {
        IQP_PEAK_UPDATE(pk, src[0]);
        *(uint16_t *)(void *)dst = (uint16_t)iqp_b88_sat(src[0], shift);
        src += 2;
        dst += 2;
        n--;
    }
    uint32_t *d = (uint32_t *)(void *)dst;
    for (const uint32_t *const end = src + 2u * (n & ~15u); src != end;) {
        IQP_PEAK_UPDATE(pk, src[0]);
        for (const uint32_t *const e4 = src + 32u; src != e4;) {
            __builtin_prefetch((const uint8_t *)src + 256, 0, 0);
            d[0] = iqp_b88_sat(src[0], shift) | (iqp_b88_sat(src[2], shift) << 16);
            d[1] = iqp_b88_sat(src[4], shift) | (iqp_b88_sat(src[6], shift) << 16);
            src += 8;
            d += 2;
        }
    }
    k = n & ~15u;
    src -= 2u * k;
    uint16_t *const h = (uint16_t *)(void *)dst;
    for (; k < n; k++) {
        const uint32_t w = src[2u * k];
        if ((k & 15u) == 0u)
            IQP_PEAK_UPDATE(pk, w);
        h[k] = (uint16_t)iqp_b88_sat(w, shift);
    }
    return pk;
}

static inline uint32_t iqp_pick_shift(uint32_t fmt, uint32_t peak, uint32_t cur)
{
    (void)fmt;
    const uint32_t hi = 105u, lo = 42u, max = IQP_SHIFT_MAX_IQ88;
    const uint32_t hi_hyst = hi + hi / 6u;
    if (cur <= max) {
        const uint32_t v = peak >> cur;
        if (v <= hi_hyst && v >= lo)
            return cur;
    }
    uint32_t s = 0u;
    while ((peak >> s) > hi && s < max)
        s++;
    return s;
}

#endif /* FPVOS_IQ_PACK_H */