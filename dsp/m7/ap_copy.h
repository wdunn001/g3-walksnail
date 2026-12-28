/*
 * ap_copy.h — one antenna, or two, out of the sample ring: 8 bytes a sample there. Lengths are whole multiples of 16 samples.
 * SHARERAM is not cached: what counts is that eight words are fetched at once.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef AP_COPY_H
#define AP_COPY_H

#include <stdint.h>

#if defined(__arm__)

/* Every other word, from `src` on (upstream's ring_copy) */
__attribute__((noinline))
static void copy_words(uint32_t dst, uint32_t src, uint32_t samples) {
    const uint32_t end = dst + 4u * samples;
    __asm__ volatile(
        "1:\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r4, r6, r9}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r4, r6, r9}\n\t"
        "cmp   %1, %2\n\t"
        "blo   1b\n\t"
        : "+r"(src), "+r"(dst) : "r"(end)
        : "r2", "r3", "r4", "r5", "r6", "r8", "r9", "r12", "cc", "memory");
}

/* The low or the high half of every other word, from `src` on */
__attribute__((noinline))
static void copy_halves(uint32_t dst, uint32_t src, uint32_t samples, uint32_t high) {
    const uint32_t end = dst + 2u * samples;
    if (high) {
        __asm__ volatile(
            "1:\n\t"
            "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
            "pkhtb r2, r4, r2, asr #16\n\t"
            "pkhtb r3, r9, r6, asr #16\n\t"
            "stmia %1!, {r2, r3}\n\t"
            "cmp   %1, %2\n\t"
            "blo   1b\n\t"
            : "+r"(src), "+r"(dst) : "r"(end)
            : "r2", "r3", "r4", "r5", "r6", "r8", "r9", "r12", "cc", "memory");
    } else {
        __asm__ volatile(
            "1:\n\t"
            "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
            "pkhbt r2, r2, r4, lsl #16\n\t"
            "pkhbt r3, r6, r9, lsl #16\n\t"
            "stmia %1!, {r2, r3}\n\t"
            "cmp   %1, %2\n\t"
            "blo   1b\n\t"
            : "+r"(src), "+r"(dst) : "r"(end)
            : "r2", "r3", "r4", "r5", "r6", "r8", "r9", "r12", "cc", "memory");
    }
}

#else /* the same for the host's tests */

static void copy_words(uint32_t dst, uint32_t src, uint32_t samples) {
    for (uint32_t i = 0u; i < samples; i++)
        *(volatile uint32_t *)(uintptr_t)(dst + 4u * i) = *(const volatile uint32_t *)(uintptr_t)(src + 8u * i);
}

static void copy_halves(uint32_t dst, uint32_t src, uint32_t samples, uint32_t high) {
    for (uint32_t i = 0u; i < samples; i++)
        *(volatile uint16_t *)(uintptr_t)(dst + 2u * i) = *(const volatile uint16_t *)(uintptr_t)(src + 8u * i + (high ? 2u : 0u));
}

#endif
#endif /* AP_COPY_H */
