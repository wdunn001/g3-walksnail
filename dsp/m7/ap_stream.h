/*
 * ap_stream.h — part of ap_walksnail.c: windows of the sample ring to the host (walk_stream.h).
 *
 * The ring holds 4 ms and a burst lasts 5.3, so a chunk goes out as soon as it is complete, while the ring runs on. Whether the ring
 * came round to it meanwhile is looked at after it was read, by the DMA's own write position. The host tells where windows lie;
 * nothing here looks for bursts.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef AP_STREAM_H
#define AP_STREAM_H

#include "ap_copy.h"
#include "ap_dsp.h"
#include "../../include/walk_stream.h"

#define IQ_RING             ((uint32_t)TG_S2DSP_IQ_RING_BASE)
#define IQ_WRITE_AT         0x5002005cu                             /* the ring DMA's write address */
#define STREAM_BOUNCE       ((uint32_t)TG_S2DSP_STREAM_BOUNCE_BASE) /* two chunks of 4 bytes a sample, by turns */
#define STREAM_BOUNCE_SLOT  0x10000u
#define STREAM_FILL_BB      (8u * BB_SUBFRAME)  /* twice round before the ring is looked at, */
#define STREAM_LOOK_BB      (8u * BB_SUBFRAME)  /* and so long then */
#define STREAM_READY        128u                /* samples behind the write address that are surely in memory */
#define STREAM_OVER         2048u               /* and before it that may already be gone */
#define STREAM_LAG_MAX      4096u
#define STREAM_USB_MS       200u                /* the host has stopped reading */
_Static_assert(WALK_CHUNK * 4u <= STREAM_BOUNCE_SLOT, "a chunk that is copied");

static struct {
    uint32_t place;          /* the ring's index of sample 0 */
    uint32_t lag;
    walk_plan plan;
    uint32_t have_plan, stop;
    uint32_t setups;         /* USB control requests when it began: one more, and the host has let go */
    uint32_t rec;            /* the record buffer that is next */
    uint32_t wait_usb, wait_air;
} g_st;

static uint32_t ring_at(void) { return (REG32(IQ_WRITE_AT) - IQ_RING) / 8u; }

/* Which sample is where. The DMA writes in pieces and the timer is read later than the ring: the look that is least behind counts. */
static int stream_place(void) {
    uint32_t first = 0u;
    int32_t least = 0, most = 0;
    for (const uint32_t t0 = bb_now(); bb_since(t0) < STREAM_FILL_BB;) (void)s2_dwc3_poll(&g_usb);
    const uint32_t t0 = bb_now();
    for (uint32_t n = 0u; n < 64u || bb_since(t0) < STREAM_LOOK_BB; n++) {
        const uint32_t at = ring_at(), now = walk_timer_sample(REG32(BB_TIMER_0));
        if (at > WALK_RING_SAMPLES) return -1;
        const uint32_t p = (at + WALK_RING_SAMPLES - now % WALK_RING_SAMPLES) % WALK_RING_SAMPLES;
        if (n == 0u) first = p;
        int32_t d = (int32_t)((p + WALK_RING_SAMPLES - first) % WALK_RING_SAMPLES);
        if (d >= (int32_t)(WALK_RING_SAMPLES / 2u)) d -= (int32_t)WALK_RING_SAMPLES;
        if (d > most) most = d;
        if (d < least) least = d;
        if (n % 32u == 31u) (void)s2_dwc3_poll(&g_usb);
    }
    g_st.place = (first + WALK_RING_SAMPLES + (uint32_t)(most + (int32_t)WALK_RING_SAMPLES)) % WALK_RING_SAMPLES;
    g_st.lag = (uint32_t)(most - least);
    return g_st.lag < STREAM_LAG_MAX ? 0 : -1;
}

/* The number of the sample that is written next. The timer tells the round of the ring, the DMA the place in it. */
static uint32_t stream_written(void) {
    const uint32_t at = ring_at() % WALK_RING_SAMPLES, now = walk_timer_sample(REG32(BB_TIMER_0));
    int32_t d = (int32_t)((at + 2u * WALK_RING_SAMPLES - (now + g_st.place) % WALK_RING_SAMPLES) % WALK_RING_SAMPLES);
    if (d >= (int32_t)(WALK_RING_SAMPLES / 2u)) d -= (int32_t)WALK_RING_SAMPLES;
    return walk_add(now, (uint32_t)((int32_t)WALK_STREAM_WRAP + d));
}

/* What the host says meanwhile. Nonzero: this stream is over */
static uint32_t stream_heed(void) {
    dsp_step();
    (void)s2_dwc3_poll(&g_usb);
    if (!g_usb.configured || g_usb.n_setups != g_st.setups) g_st.stop = 1u;
    if (g_usb.ep1_out_done) {
        g_usb.ep1_out_done = 0u;
        const volatile uint32_t *rw = (const volatile uint32_t *)(uintptr_t)g_usb.dma->bulk_rx_buf;
        if (g_usb.ep1_out_len >= sizeof(struct fpvs_req) && rw[0] == FPVS_MAGIC && rw[1] == FPVS_CMD_STREAM) {
            if (rw[2] == WALK_OP_STOP) g_st.stop = 1u;
            if (rw[2] == WALK_OP_PLAN && g_usb.ep1_out_len >= sizeof(struct fpvs_req) + sizeof(walk_plan)) {
                walk_plan p;
                for (uint32_t i = 0u; i < sizeof p / 4u; i++) ((uint32_t *)&p)[i] = rw[4u + i];
                /* the ring stays as it is */
                if (walk_plan_ok(&p) && (p.format == WALK_F_ONE16) == (g_st.plan.format == WALK_F_ONE16)) {
                    g_st.plan = p;
                    g_st.have_plan = 1u;
                }
            }
        }
    }
    if (!g_st.stop && !g_usb.ep1_out_busy) (void)s2_dwc3_bulk_rx_arm(&g_usb, RX_ARM);
    return g_st.stop;
}

static int stream_usb_idle(void) {
    const uint32_t c0 = cm7_cycles(), t0 = ap_now_ms();
    while (g_usb.ep1_in_busy && g_usb.configured) {
        (void)s2_dwc3_poll(&g_usb);
        dsp_step();
        if ((uint32_t)(ap_now_ms() - t0) >= STREAM_USB_MS) {
            s2_dwc3_bulk_tx_abort(&g_usb);
            return -1;
        }
    }
    g_st.wait_usb += cm7_cycles() - c0;
    return g_usb.configured ? 0 : -1;
}

static int stream_rec(walk_rec *r) {
    walk_rec_seal(r);
    if (stream_usb_idle() != 0) return -1;
    volatile uint32_t *to = (volatile uint32_t *)(uintptr_t)(g_usb.dma->bulk_tx_buf + WALK_REC_BYTES * (g_st.rec++ % 8u));
    for (uint32_t i = 0u; i < 16u; i++) to[i] = r->w[i];
    cm7_dsb();
    return s2_dwc3_bulk_tx_start(&g_usb, (uint32_t)(uintptr_t)to, WALK_REC_BYTES);
}

/* Until sample `at` is written. Nonzero: no more need to wait */
static uint32_t stream_until(uint32_t at, uint32_t heed_plan) {
    const uint32_t c0 = cm7_cycles();
    while (walk_diff(stream_written(), at) < 0) {
        if (stream_heed() || (heed_plan && g_st.have_plan)) return 1u;
    }
    g_st.wait_air += cm7_cycles() - c0;
    return 0u;
}

/* A chunk may be read after this only if the ring has not come round to it */
static uint32_t stream_whole(uint32_t from) {
    return walk_diff(stream_written(), from) + (int32_t)STREAM_OVER <= (int32_t)WALK_RING_SAMPLES;
}

static void stream_pick(uint32_t dst, uint32_t index, uint32_t samples, const walk_plan *p) {
    const uint32_t src = IQ_RING + 8u * index;
    const uint32_t pick = walk_plan_pick(p->pick);
    if (p->format == WALK_F_ONE8) copy_halves(dst, src + (pick >> 1) * 4u, samples, pick & 1u);
    else copy_words(dst, src + pick * 4u, samples);
}

/* The DSP's blocks as they are done, until it has done or given up the burst. Nonzero: the host does not read any more */
static int stream_blocks(uint32_t *bytes) {
    const uint32_t each = walk_dsp_bytes(g_eng.b.dsp) + WALK_REC_BYTES;
    for (;;) {
        const uint32_t stop = stream_heed(), over = g_eng.state == ENG_OVER;
        while (g_eng.outs) {
            if (stream_usb_idle() != 0 || s2_dwc3_bulk_tx_start(&g_usb, engine_slot_at(g_eng.out[g_eng.outs_first]), each) != 0) return -1;
            g_eng.outs_first = (g_eng.outs_first + 1u) % AD_SLOTS;
            g_eng.outs--;
            *bytes += each;
        }
        if (stop || over || g_dsp_is != WALK_DSP_IS_ON) return 0;
    }
}

/* One window. Nonzero: the host does not read any more */
static int stream_window(const walk_plan *p, uint32_t at, uint32_t seq, uint32_t skipped) {
    volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    walk_rec h, t;
    uint32_t copy = 0u, behind = 0u, sent = 0u, good = 0u, whole = 1u, blocks = 0u;
    const uint32_t dsp = walk_plan_dsp(p->pick), works = dsp && g_dsp_is == WALK_DSP_IS_ON;
    const uint32_t chunks = dsp & WALK_DSP_ONLY ? 0u : p->chunks;
    if (works) dsp_window(dsp, at, p->period, seq, p->format == WALK_F_ONE16, g_st.place);
    g_st.wait_usb = g_st.wait_air = 0u;
    h.w[WALK_H_MAGIC]   = WALK_HEAD_MAGIC;
    h.w[WALK_H_SEQ]     = seq;
    h.w[WALK_H_AT]      = at;
    h.w[WALK_H_CHUNKS]  = p->chunks;
    h.w[WALK_H_FORMAT]  = p->format | p->pick << 8;
    h.w[WALK_H_PLAN]    = p->id;
    h.w[WALK_H_KHZ]     = mb->center_khz;
    h.w[WALK_H_GAIN]    = *(const volatile uint32_t *)(uintptr_t)mb->gain_idx;
    for (uint32_t a = 0u; a < 4u; a++) h.w[WALK_H_POWER + a] = mb->rx_power[a];
    h.w[WALK_H_SKIPPED] = skipped;
    h.w[WALK_H_LNA]     = mb->fem_lna_mask & 0x0fu;
    h.w[WALK_H_TURNS]   = 0u;
    if (stream_rec(&h) != 0) return -1;

    for (uint32_t k = 0u; k < chunks && whole; k++) {
        const uint32_t from = walk_add(at, k * WALK_CHUNK), end = walk_add(from, WALK_CHUNK);
        if (stream_until(walk_add(end, STREAM_READY), 0u)) break;
        const uint32_t late = (uint32_t)walk_diff(stream_written(), end);
        if (late > behind) behind = late;
        const uint32_t i0 = (from + g_st.place) % WALK_RING_SAMPLES;
        const uint32_t n0 = WALK_RING_SAMPLES - i0 < WALK_CHUNK ? WALK_RING_SAMPLES - i0 : WALK_CHUNK;
        if (p->format == WALK_F_QUAD8) {
            if (stream_usb_idle() != 0 || s2_dwc3_bulk_tx_start(&g_usb, IQ_RING + 8u * i0, 8u * n0) != 0) return -1;
            if (n0 < WALK_CHUNK && (stream_usb_idle() != 0 || s2_dwc3_bulk_tx_start(&g_usb, IQ_RING, 8u * (WALK_CHUNK - n0)) != 0)) return -1;
            if (stream_usb_idle() != 0) return -1;
            whole = stream_whole(from);
        } else {
            const uint32_t to = STREAM_BOUNCE + (k & 1u) * STREAM_BOUNCE_SLOT, bytes = walk_sample_bytes(p->format);
            const uint32_t c0 = cm7_cycles();
            stream_pick(to, i0, n0, p);
            if (n0 < WALK_CHUNK) stream_pick(to + bytes * n0, 0u, WALK_CHUNK - n0, p);
            cm7_dsb();
            copy += cm7_cycles() - c0;
            whole = stream_whole(from);
            if (stream_usb_idle() != 0 || s2_dwc3_bulk_tx_start(&g_usb, to, bytes * WALK_CHUNK) != 0) return -1;
        }
        sent++;
        good += whole;
    }

    if (works && stream_blocks(&blocks) != 0) return -1;
    if (dsp && !works && !chunks && stream_until(walk_add(at, p->chunks * WALK_CHUNK), 0u)) { /* no blocks and no samples: only to say so, at its time */ }

    t.w[WALK_T_MAGIC]    = WALK_TAIL_MAGIC;
    t.w[WALK_T_SEQ]      = seq;
    t.w[WALK_T_SENT]     = sent;
    t.w[WALK_T_GOOD]     = good;
    t.w[WALK_T_BEHIND]   = behind;
    t.w[WALK_T_COPY]     = copy;
    t.w[WALK_T_WAIT_USB] = g_st.wait_usb;
    t.w[WALK_T_WAIT_AIR] = g_st.wait_air;
    t.w[WALK_T_LAG]      = g_st.lag;
    for (uint32_t a = 0u; a < 4u; a++) t.w[WALK_T_CLIP + a] = mb->hw_clip[a];
    t.w[WALK_T_BEAT]     = mb->heartbeat;
    t.w[WALK_T_DSP]      = blocks | g_dsp_is << 16;
    return stream_rec(&t);
}

/* Does the radio fill the ring in the way this format takes it from? */
static int stream_ring_fits(uint32_t format) {
    const volatile struct fpvos_l1c_mbox *mb = (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    return mb->state == FPVOS_L1C_STATE_RUNNING && mb->rate_mode == FPVOS_L1C_RATE_22M4 && !mb->door2_en &&
           mb->ring_base == IQ_RING && mb->ring_len == 8u * WALK_RING_SAMPLES &&
           mb->ant_mask == (format == WALK_F_ONE16 ? 0x03u : 0x0fu);
}

static void stream_command(const struct fpvs_req *req, uint32_t len) {
    volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    const volatile uint32_t *rw = (const volatile uint32_t *)(uintptr_t)g_usb.dma->bulk_rx_buf;
    if (req->a0 == WALK_OP_STOP) { /* nothing runs: the answer is the same */
        send_rsp(req->cmd, 0u, NULL, 0u);
        return;
    }
    if (req->a0 != WALK_OP_START || req->a1 != sizeof(walk_plan) || len < sizeof *req + sizeof(walk_plan)) {
        send_rsp(req->cmd, 0xe0000005u, NULL, 0u);
        return;
    }
    walk_plan p;
    for (uint32_t i = 0u; i < sizeof p / 4u; i++) ((uint32_t *)&p)[i] = rw[4u + i];
    if (!walk_plan_ok(&p)) {
        send_rsp(req->cmd, 0xe0000006u, NULL, 0u);
        return;
    }
    if (!stream_ring_fits(p.format)) {
        send_rsp(req->cmd, 0xe0000007u, NULL, 0u);
        return;
    }
    if (stream_place() != 0) {
        send_rsp(req->cmd, 0xe0000008u, NULL, 0u);
        return;
    }
    send_rsp(req->cmd, 0u, NULL, 0u);

    g_st.plan = p;
    g_st.have_plan = 1u;
    g_st.stop = 0u;
    g_st.setups = g_usb.n_setups;
    uint32_t seq = 0u, skipped = 0u, at = 0u, frac = 0u, last_end = 0u, left = 0u;
    int gone = 0;
    while (!gone && !stream_heed()) {
        if (g_st.have_plan) {
            g_st.have_plan = 0u;
            p = g_st.plan;
            if (walk_plan_dsp(p.pick)) (void)dsp_ready(); /* the first time it takes a while, and windows are left out */
            at = p.at == WALK_AT_NOW ? walk_add(stream_written(), WALK_CHUNK) : p.at;
            frac = 0u;
            left = p.count;
            /* not what is over, and nothing twice */
            for (uint32_t n = 0u; n < WALK_STREAM_WRAP / WALK_CHUNK; n++) {
                if (walk_diff(at, stream_written()) >= 0 && (seq == 0u || walk_diff(at, last_end) > -(int32_t)WALK_ALIGN)) break;
                frac += p.period_256;
                at = walk_add(at, p.period + frac / 256u);
                frac %= 256u;
            }
        }
        const uint32_t from = walk_add(at, WALK_STREAM_WRAP - (at + g_st.place) % WALK_ALIGN);
        if (walk_diff(stream_written(), from) > (int32_t)(WALK_RING_SAMPLES / 2u)) {
            skipped++;
        } else {
            mb->win_at  = from;
            mb->win_len = p.chunks * WALK_CHUNK;
            cm7_dmb();
            mb->win_seq = mb->win_seq + 1u ? mb->win_seq + 1u : 1u;
            if (stream_until(from, 1u)) continue; /* another plan, or the end */
            gone = stream_window(&p, from, seq, skipped);
            last_end = walk_add(from, p.chunks * WALK_CHUNK);
            seq++;
            if (left && --left == 0u) break;
        }
        frac += p.period_256;
        at = walk_add(at, p.period + frac / 256u);
        frac %= 256u;
    }
    if (gone || g_usb.n_setups != g_st.setups) return; /* nobody there to answer to */
    if (stream_usb_idle() == 0) send_rsp(req->cmd, 0u, NULL, 0u);
}

#endif /* AP_STREAM_H */
