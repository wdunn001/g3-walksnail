/*
 * avatar_dsp_model.h: for tests of the AP firmware (walk_radio_sim.h): the DSP with its image, as it looks from outside: it starts when it is told to in the right order,
 * takes a job from its mailbox, fetches samples from the ring where the job says, and has results a while later. The sums are the reference receiver's.
 *
 * That the real program does the same with the same words is shown by dsp/ceva/build_avatar_dsp.py, not here. The model does not look at which rows a channel is made
 * of; how long a job takes is by docs/avatar/DSP.md.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef AVATAR_DSP_MODEL_H
#define AVATAR_DSP_MODEL_H

#include "avatar_code.h"
#include "avatar_dsp.h"
#include "avatar_dsp_stage.h"
#include "avatar_lead.h"
#include "avatar_rx.h"

static struct {
    int      runs, never_boots;
    uint32_t boots;
    uint64_t done;             /* the time when the job is over; 0: none */
    uint32_t op, jobs[16];
    uint64_t die_at;           /* from then on no job ends */
    double   slow;             /* times slower */
    double (*job)(uint32_t);   /* does a job in place of model_job(), with its results in `out` and what follows: the real program (sitl/sitl_dsp.py) */
    avatar_burst b;
    avatar_ci16 sum[1024];
    int      rows, next;       /* the row and the channel that come next */
    uint32_t out[8], fails, tries, result[96];
    avatar_ci16 cir[3][1024];
} g_dsp;

static uint32_t dm(uint32_t at) { return S2_REG32((uint32_t)TG_S2DSP_DSP_DMEM_AXI + at); }
static void dm_set(uint32_t at, uint32_t v) { S2_REG32((uint32_t)TG_S2DSP_DSP_DMEM_AXI + at) = v; }

/* The samples that a row's or the start signal's job fetches, scaled, without DC and turned */
static void model_fetch(avatar_ci16 v[2048]) {
    static uint8_t window[AD_FETCH_BYTES];
    const uint32_t n0 = dm(AD_FETCH + 4u), n1 = dm(AD_FETCH + 12u), kind = dm(AD_FETCH + 20u), dc = dm(AD_JOB_SIZE + 16u);
    assert(n0 + n1 == AD_FETCH_BYTES && n0 % 16u == 0u && dm(AD_FETCH) % 16u == 0u && dm(AD_FETCH) >= SIM_RING && dm(AD_FETCH) + n0 <= SIM_RING + 716800u);
    memcpy(window, (const void *)(uintptr_t)dm(AD_FETCH), n0);
    if (n1) memcpy(window + n0, (const void *)(uintptr_t)dm(AD_FETCH + 8u), n1);
    avatar_turns t;
    memcpy(&t, (const void *)(uintptr_t)(TG_S2DSP_DSP_DMEM_AXI + AD_CARRIER), 384);
    const uint8_t *p = window + (dm(AD_FETCH + 16u) - AD_WINDOW);
    const int up = (int)dm(AD_JOB_SHIFT);
    for (int k = 0; k < 2048; k++, p += 8) {
        avatar_ci16 s;
        if (!kind) memcpy(&s, p, 4);
        else s = (avatar_ci16){ (int16_t)((int8_t)p[kind == 2u ? 2 : 0] * 16), (int16_t)((int8_t)p[kind == 2u ? 3 : 1] * 16) };
        s = (avatar_ci16){ avatar_clip(lead_scaled(s.i, up) - (int16_t)dc, 16383), avatar_clip(lead_scaled(s.q, up) - (int16_t)(dc >> 16), 16383) };
        v[k] = avatar_mulc(s, avatar_turns_at(&t, k));
    }
}

static double model_job(uint32_t op) {
    static avatar_ci16 v[2048], bins[2048];
    avatar_burst *b = &g_dsp.b;
    const int per = op == AD_OP_CHANNEL2 || op == AD_OP_SOFT2 ? 2 : 1;
    switch (op) {
    case AD_OP_KINDS: return 140;
    case AD_OP_START: case AD_OP_RESPOND:
        model_fetch(v);
        if (op == AD_OP_START) memset(g_dsp.sum, 0, sizeof g_dsp.sum);
        for (int k = 0; k < (op == AD_OP_START ? 2048 : 1024); k++) {
            avatar_ci16 *s = &g_dsp.sum[k % 1024];
            *s = (avatar_ci16){ (int16_t)(s->i + (v[k].i >> 2)), (int16_t)(s->q + (v[k].q >> 2)) };
        }
        if (op == AD_OP_START) return 400;
        avatar_fft(g_dsp.sum, bins, 1024);
        for (int w = -1; w <= 1; w++) {
            memset(v, 0, sizeof v);
            for (int c = 0; c < AVATAR_START_TONES; c++) {
                const int k = c < 432 ? c - 432 : c - 431, s = avatar_phy_get()->start[c];
                const avatar_ci16 x = bins[(k + 1 + w) & 1023];
                v[k & 1023] = (avatar_ci16){ avatar_wrap(s * x.q), avatar_wrap(s * x.i) };
            }
            avatar_fft(v, g_dsp.cir[w + 1], 1024);
        }
        memset(b, 0, sizeof *b);
        b->cfg = avatar_config_usual(1);
        b->cfg.limit = 127;
        b->weight[0] = 32768;
        g_dsp.rows = 0, g_dsp.next = AVATAR_HEAD;
        return 700;
    case AD_OP_ROW: case AD_OP_FOLLOW: {
        int r = (int)(dm(AD_JOB_FOLLOW) - AD_ROWS) / AD_ROW_BYTES;
        if (op == AD_OP_ROW) {
            avatar_turns delay;
            r = g_dsp.rows++;
            assert(r < AVATAR_SYMBOLS && dm(AD_JOB_ROW) == AD_ROWS + (uint32_t)(r % AD_ROWS_KEPT) * AD_ROW_BYTES);
            memcpy(&delay, (const void *)(uintptr_t)(TG_S2DSP_DSP_DMEM_AXI + AD_DELAY), 384);
            model_fetch(v);
            avatar_fft(v, bins, 2048);
            for (int i = 0; i < AVATAR_TONES; i++) b->row[0][r][i] = avatar_mulc(bins[avatar_carrier(i) & 2047], avatar_turns_at(&delay, avatar_carrier(i) + 864));
        }
        const uint32_t with = dm(AD_JOB_FOLLOW), before = dm(AD_JOB_FOLLOW + 4u);
        if (!with) return 590;
        b->ports = (int)(((with - before) / AD_ROW_BYTES + AD_ROWS_KEPT) % AD_ROWS_KEPT) / 3;
        for (int k = 0; k <= r; k++) avatar_pilots(b, k);
        avatar_follow_sums(b, r, (avatar_ci32 *)g_dsp.out);
        return op == AD_OP_ROW ? 660 : 75;
    }
    case AD_OP_CHANNEL1: case AD_OP_CHANNEL2:
        b->ports = per;
        b->off = per == 1 ? 2 : !dm(AD_JOB_H) ? 1 : !dm(AD_JOB_H + 4u) ? 2 : 0;
        assert(g_dsp.rows >= (g_dsp.next / per + 5 > 50 / per ? 50 : per * (g_dsp.next / per + 5)));
        for (int k = 0; k < g_dsp.rows; k++) avatar_pilots(b, k);
        avatar_channel(b, g_dsp.next);
        for (int s = 0; s < per; s++) {
            const avatar_ci32 sum = avatar_phase_sum(b, g_dsp.next + s);
            memcpy(g_dsp.out + 4 + 2 * s, &sum, 8);
        }
        return per == 2 ? 700 : 310;
    case AD_OP_SOFT1: case AD_OP_SOFT2:
        avatar_equalise(b, g_dsp.next);
        g_dsp.next += per;
        return per == 2 ? 300 : 150;
    case AD_OP_PAIR: {
        const uint32_t from = dm(AD_MB_EXT) - (uint32_t)TG_S2DSP_DSP_TABLES_BASE - (b->ports == 2 ? AD_CELLS_2 : AD_CELLS_1), n = from / AD_TABLE_BYTES;
        const avatar_mod m = n < 8u ? AVATAR_QPSK : n < 24u ? AVATAR_QAM16 : AVATAR_QAM64;
        const int pairs = 4 * avatar_mod_bits(m), p = (int)n - (n < 8u ? 0 : n < 24u ? 8 : 24), most = (int)dm(AD_MOST);
        assert(from % AD_TABLE_BYTES == 0u && dm(AD_JOB_MOD) == (uint32_t)(m - AVATAR_QPSK + 1) && most > 0 && most <= 12);
        memset(g_dsp.result, 0, sizeof g_dsp.result);
        g_dsp.fails = 0, g_dsp.tries = 0;
        for (int half = 0; half < 2; half++) {
            int16_t soft[AVATAR_CODE_N];
            uint8_t bits[AVATAR_CODE_N];
            avatar_word_soft(b, m, p + half * pairs, soft);
            for (int i = 0; i < AVATAR_CODE_N; i++) bits[i] = soft[i] < 0;
            const int wrong = avatar_code_failing(bits);
            const uint32_t left = (uint32_t)avatar_code_decode(soft, most, bits, NULL);
            g_dsp.fails |= left << (16 * half);
            if (wrong) g_dsp.tries = left ? (uint32_t)most : g_dsp.tries ? g_dsp.tries : 1u;
            for (int q = 0; q < 72; q++) for (int lane = 0; lane < 16; lane++)
                g_dsp.result[16 + 16 * (q % 5) + lane] |= (uint32_t)bits[16 * q + lane] << (16 * half + 16 - (72 - q % 5 + 4) / 5 + q / 5);
        }
        g_dsp.result[0] = g_dsp.fails, g_dsp.result[1] = g_dsp.tries;
        return 400 + 243.0 * g_dsp.tries;
    }
    default: assert(!"no such job");
    }
    return 0;
}

static void model_look(void) {
    const uint32_t ctl = (uint32_t)TG_S2DSP_DSP_CTL_BASE, crg = (uint32_t)TG_S2DSP_DSP_CRG_BASE, pmu = (uint32_t)TG_S2DSP_DSP_PMU_BASE;
    if (S2_REG32(pmu + 0x20u) & 1u << 24) S2_REG32(pmu + 0x20u) |= 0x80000000u; /* the clock is steady */
    if (S2_REG32(ctl + 0xcu) == 0x20u) { /* off it goes */
        S2_REG32(ctl + 0xcu) = 0u;
        assert(S2_REG32(ctl + 8u) == 0u && S2_REG32(ctl + 4u) == (uint32_t)TG_S2DSP_DSP_IMAGE_BOOT_BASE && S2_REG32(crg + 0x90u) == 3u && S2_REG32(crg + 0x94u) == 3u && !g_dsp.done);
        assert(dm(AD_MB_MAGIC) == 0u && (S2_REG32(pmu + 0x20u) & 0xfffu) >= 63u && !S2_REG32(pmu + 8u));
        g_dsp.boots++;
        g_dsp.runs = !g_dsp.never_boots;
        if (g_dsp.runs) dm_set(AD_MB_OP, 0u), dm_set(AD_MB_MAGIC, (uint32_t)TG_S2DSP_DSP_MAGIC);
    }
    if (!g_dsp.runs) return;
    if (g_dsp.done && g_sim.now >= g_dsp.done && !(g_dsp.die_at && g_sim.now >= g_dsp.die_at)) {
        if (g_dsp.op == AD_OP_ROW || g_dsp.op == AD_OP_FOLLOW) for (uint32_t i = 0; i < 4u; i++) dm_set(AD_OUT_FOLLOW + 4u * i, g_dsp.out[i]);
        if (g_dsp.op == AD_OP_CHANNEL1 || g_dsp.op == AD_OP_CHANNEL2) for (uint32_t i = 4u; i < 8u; i++) dm_set(AD_OUT_FOLLOW + 4u * i, g_dsp.out[i]);
        if (g_dsp.op == AD_OP_RESPOND) memcpy((void *)(uintptr_t)(TG_S2DSP_DSP_DMEM_AXI + AD_RESPONSES), g_dsp.cir, sizeof g_dsp.cir);
        if (g_dsp.op == AD_OP_PAIR) {
            const uint32_t to = dm(AD_MB_TO);
            assert(to >= (uint32_t)TG_S2DSP_STREAM_BOUNCE_BASE + 0x4000u && to + 384u <= (uint32_t)TG_S2DSP_IQ_RING_BASE && to % 16u == 0u);
            memcpy((void *)(uintptr_t)to, g_dsp.result, 384);
            dm_set(AD_FAILS, g_dsp.fails), dm_set(AD_TRIES, g_dsp.tries);
        }
        g_dsp.done = 0;
        dm_set(AD_MB_OP, 0u);
    }
    if (!g_dsp.done && dm(AD_MB_OP)) {
        g_dsp.op = dm(AD_MB_OP);
        g_dsp.jobs[g_dsp.op & 15u]++;
        g_dsp.done = g_sim.now + 1u + (uint64_t)((g_dsp.job ? g_dsp.job(g_dsp.op) : model_job(g_dsp.op)) * g_dsp.slow);
    }
}

/* As the loader leaves shared memory (service/s2_loader.c). `wrong`: a bit of the image is not what it was */
static void model_stage(int wrong) {
    static uint32_t part[AD_TABLES_BYTES / 4u];
    avatar_dsp_stage s = { .magic = AVATAR_STAGE_MAGIC };
    for (int k = 0; k < AVATAR_STAGE_PARTS; k++) {
        const uint32_t n = avatar_stage_bytes(k);
        if (k == AVATAR_STAGE_TABLES) assert(avatar_dsp_tables(part) == 0);
        else {
            FILE *f = fopen(k == AVATAR_STAGE_BOOT ? "assets/avatar_dsp_boot.bin" : "assets/avatar_dsp.bin", "rb");
            assert(f && fread(part, 1, sizeof part, f) == n);
            fclose(f);
        }
        s.bytes[k] = n;
        s.sum[k] = avatar_stage_sum(0u, part, n / 4u);
        if (wrong && k == AVATAR_STAGE_IMAGE) part[100] ^= 1u;
        memcpy((void *)(uintptr_t)avatar_stage_at(k), part, n);
    }
    s.check = avatar_stage_sum(0u, (const uint32_t *)&s, 15u);
    memcpy((void *)(uintptr_t)AVATAR_STAGE_AT, &s, sizeof s);
}

static void model_init(void) {
    memset(&g_dsp, 0, sizeof g_dsp);
    memset((void *)(uintptr_t)TG_S2DSP_DSP_DMEM_AXI, 0xa5, 0x7e000);
    memset((void *)(uintptr_t)TG_S2DSP_DSP_PMU_BASE, 0, 0x1000);
    memset((void *)(uintptr_t)TG_S2DSP_DSP_CTL_BASE, 0, 0x100);
    memset((void *)(uintptr_t)TG_S2DSP_DSP_CRG_BASE, 0, 0x100);
    g_dsp.slow = 1;
    g_dsp_is = WALK_DSP_IS_UNUSED;
    g_sim.dsp = model_look;
}

#endif /* AVATAR_DSP_MODEL_H */
