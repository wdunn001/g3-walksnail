/*
 * sitl_l1c.c: the radio's L1C program (dsp/m7/l1c_walksnail.c) as it is, on plain memory, beside the AP's (../walk_radio_sim.h). Its main loop runs on a stack of
 * its own and gives way each time it reads the modem timer. The page with its mailbox is also mapped where the AP looks for it.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _GNU_SOURCE
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <ucontext.h>
#include <unistd.h>

#include "sitl.h"

#include "../../include/fpvos_l1c_lite.h"

static ucontext_t g_here, g_there;
static int g_begun, g_idle;
static volatile struct fpvos_l1c_mbox g_mbox __attribute__((aligned(4096))); /* the program's own, only that it begins a page */

static inline uintptr_t sitl_reg(uint32_t addr) {
    if (addr == 0x52000028u && g_begun == 2) swapcontext(&g_there, &g_here);
    return addr;
}

#define FPVOS_S2_CM7_H
#define S2_CM7_H
#define FPVOS_S2_CRT0_H
#define S2_CRT0_H
#define S2_REG32(addr) (*(volatile uint32_t *)sitl_reg((uint32_t)(addr)))
#define S2_REG16(addr) (*(volatile uint16_t *)(uintptr_t)(addr))
#define S2_REG8(addr)  (*(volatile uint8_t  *)(uintptr_t)(addr))
#define CM7_SCB_CFSR   0xe000ed28u
#define CM7_SCB_HFSR   0xe000ed2cu
static inline void cm7_dsb(void) {
    /* Booted. Until its first command the loop does not look at the timer, and would never come back */
    if (g_begun == 1 && g_mbox.magic == FPVOS_L1C_MAGIC) {
        g_begun = 2, g_idle = 1;
        swapcontext(&g_there, &g_here);
    }
}
static inline void cm7_isb(void) {}
static inline void cm7_dmb(void) {}
static inline void cm7_nop(void) { if (S2_REG32(0x48058100u) == 1u) S2_REG32(0x48058180u) = 1u; } /* the RC measurement is done */
static inline void cm7_wfi(void) { swapcontext(&g_there, &g_here); }

#define main l1c_main
#include "../../dsp/m7/l1c_walksnail.c"
#undef main

static void loop(void) { (void)l1c_main(); }

void sitl_l1c_boot(void) {
    const void *volatile page = (const void *)(uintptr_t)&g_mbox; /* all of it: other things lie behind the mailbox */
    const int fd = memfd_create("mailbox", 0);
    if (fd < 0 || ftruncate(fd, 4096) != 0 || (uintptr_t)&g_mbox % 4096u != 0 || write(fd, page, 4096) != 4096) abort();
    if (mmap((void *)(uintptr_t)&g_mbox, 4096, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_FIXED, fd, 0) == MAP_FAILED) abort();
    void *there = (void *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    if (mmap(there, 4096, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_FIXED_NOREPLACE, fd, 0) != there) abort();
    close(fd);
    for (uint32_t port = 0; port < 2u; port++) S2_REG32(0x52008800u + port * 0x800u + 0x44u) = 6u;
    getcontext(&g_there);
    g_there.uc_stack.ss_size = 256 * 1024;
    g_there.uc_stack.ss_sp = malloc(g_there.uc_stack.ss_size);
    g_there.uc_link = &g_here;
    makecontext(&g_there, loop, 0);
    g_begun = 1;
    swapcontext(&g_here, &g_there);
}

void sitl_l1c_run(void) {
    if (g_idle && !g_mbox.req_seq) return;
    g_idle = 0;
    swapcontext(&g_here, &g_there);
}
