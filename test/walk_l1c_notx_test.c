/*
 * walk_l1c_notx_test.c — the L1C firmware, run on the host with plain memory where its registers are: every command
 * number with many arguments, then its records say what it did to the radio. No RF chain's transmit enable is ever
 * set, the transmit DAC's and the TXDFE's registers are never touched, the front end's GPIOs carry receive values only.
 *
 * Plain memory does not behave like the chip. This shows what the program writes, not what the silicon does.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _GNU_SOURCE
#undef NDEBUG
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>

/* stand-ins for s2_cm7.h and s2_crt0.h, which are ARM */
#define FPVOS_S2_CM7_H
#define S2_CM7_H
#define FPVOS_S2_CRT0_H
#define S2_CRT0_H
#define S2_REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
#define S2_REG16(addr) (*(volatile uint16_t *)(uintptr_t)(addr))
#define S2_REG8(addr)  (*(volatile uint8_t  *)(uintptr_t)(addr))
#define CM7_SCB_CFSR   0xe000ed28u
#define CM7_SCB_HFSR   0xe000ed2cu
static inline void cm7_dsb(void) {}
static inline void cm7_isb(void) {}
static inline void cm7_dmb(void) {}
/* delays call it: the AFE PLL locks once it has been switched on, so that the whole cold start runs */
static inline void cm7_nop(void) {
    if (S2_REG32(0x48058100u) == 1u) S2_REG32(0x48058180u) = 1u;
}
static inline void cm7_wfi(void) {}

/* every RFIC register write goes through here */
static unsigned g_spi_writes, g_spi_bad, g_bank[2];
static void walk_spi_trace(uint32_t port, uint8_t reg, uint8_t value) {
    g_spi_writes++;
    if (reg == 0x7cu) g_bank[port] = value;
    /* bank 0: 0x08 and 0x10 are chain 0's transmit enables, 0x38 and 0x40 chain 1's */
    if (g_bank[port] == 0u && (reg == 0x08u || reg == 0x10u || reg == 0x38u || reg == 0x40u) && value) g_spi_bad++;
}
#define WALK_SPI_TRACE walk_spi_trace

#define main l1c_main
#include "../dsp/m7/l1c_walksnail.c"
#undef main

static void map(uint32_t at, size_t len) {
    void *p = mmap((void *)(uintptr_t)at, len, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    assert(p == (void *)(uintptr_t)at);
}

static int untouched(uint32_t from, uint32_t to) {
    for (uint32_t a = from; a < to; a += 4u)
        if (S2_REG32(a)) return 0;
    return 1;
}

static void check(void) {
    assert(!g_spi_bad);
    assert(untouched(0x48059600u, 0x48059700u));  /* AFE_TX2, the transmit DAC */
    assert(untouched(0x480580a0u, 0x480580b0u));  /* its channel clock gates */
    assert(untouched(0x52087000u, 0x52087400u));  /* TXDFE2 */
    assert(untouched(0x52089f00u, 0x5208a000u));  /* and its ramp */
    const uint32_t b1 = S2_REG32(0x5200c814u);
    int rx = b1 == 0u;
    for (uint32_t lna = 0; lna < 16u; lna++) rx |= b1 == fpvos_l1c_fem_b1_rx(0x0fu, lna);
    assert(rx);
}

int main(void) {
    map(0x40000000u, 0x100000u);  /* clocks, pads */
    map(0x48050000u, 0x20000u);   /* AFE */
    map(0x50000000u, 0x100000u);  /* resets, dump DMA */
    map(0x52000000u, 0x200000u);  /* modem, RXDFE, TXDFE, RFIC SPI, GPIO */
    map(0x73000000u, 0x400000u);  /* SHARERAM */
    map(0xe000e000u, 0x1000u);
    for (uint32_t port = 0; port < 2u; port++) S2_REG32(0x52008800u + port * 0x800u + 0x44u) = 6u; /* SPI transfers end */

    rfic_hw_power_reset();
    rfic_init_fem_defaults();
    assert(rfic_init_afe_clocks() == 1);
    assert(S2_REG32(0x48058080u) == 1u && S2_REG32(0x48058200u) == 1u); /* it got past the lock */
    g_mbox.afe_locked = 1u;
    check();

    static const uint32_t arg[] = { 0u, 1u, 2u, 3u, 0x0fu, 0x0a5du, 0x30fu, 0x20fu, 0x1030fu, 45u, 5839000u, 0x14000u, 0x7fffffffu, 0xffffffffu };
    const unsigned n = sizeof arg / sizeof arg[0];
    unsigned ok = 0;
    for (uint32_t op = 0; op < 64u; op++) {
        for (unsigned i = 0; i < n; i++)
            for (unsigned j = 0; j < n; j++)
                for (unsigned k = 0; k < n; k++) {
                    const uint32_t st = dispatch_cmd(op, arg[i], arg[j], arg[k]);
                    ok += st == FPVOS_L1C_OK;
                    if (op > FPVOS_L1C_CMD_SET_LPF) assert(st == FPVOS_L1C_BAD_CMD);
                }
        check();
    }
    /* tuned and receiving, on every channel width */
    for (uint32_t rate = 0; rate <= 5u; rate++)
        assert(dispatch_cmd(FPVOS_L1C_CMD_TUNE, 5839000u, 0x0fu | rate << 8, 45u) == FPVOS_L1C_OK);
    check();
    assert(ok && g_spi_writes > 1000u);
    printf("walk_l1c_notx_test: OK (%u RFIC writes, %u commands taken)\n", g_spi_writes, ok);
    return 0;
}
