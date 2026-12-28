/*
 * ap_walksnail.c — Standalone bare-metal Sparrow2 AP firmware of the Walksnail mod (DJI Goggles 3 zv902, fw 01.00.1600).
 *
 * Runs in place of the stock ap.img, next to our own L1C firmware (l1c_walksnail.c); no cp.img. It brings up the DWC3 USB
 * (1209:5332, EP1 OUT 0x01 / EP1 IN 0x81) and does the three commands of include/walk_bridge.h: read memory, tune the
 * receiver, stream windows of the sample ring (ap_stream.h), and what the DSP made of them (ap_dsp.h). It writes no register for the host and has nothing to send on
 * the air. Taken from upstream's ap_fpvos.c.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stddef.h>
#include <stdint.h>

#include "../../gen/tg_walksnail_contract.h"
#include "s2/s2_crt0.h"
#include "s2/s2_cm7.h"
#include "s2/s2_dwc3.h"

#include "../../include/fpvos_l1c_lite.h"
#include "../../include/walk_bridge.h"

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

#define AP_CYC_PER_MS       416000u /* Standalone Sparrow2 AP Cortex-M7 clock (~416 MHz) */
#define BB_TIMER_0          0x52000028u /* Live 122.88 MHz [31:20]=sf(0..1023), [19:0]=tick(0..122879) */
#define BB_SUBFRAME         122880u
#define BB_WRAP             (1024u * BB_SUBFRAME)
#define L1C_CTRL_BASE       ((uint32_t)TG_S2DSP_L1C_CTRL_BASE)
#define RXDFE_TICKS(i)      (0x520410b8u + 0x1000u * (i))
#define RX_ARM              1024u

struct __attribute__((packed)) fpvs_req { uint32_t magic, cmd, a0, a1; };
struct __attribute__((packed)) fpvs_rsp { uint32_t magic, cmd, status, len; };

static struct s2_dwc3_dev g_usb;
static uint32_t g_cyc_per_ms;
static uint32_t g_ms_last_cyc, g_ms_rem_cyc, g_ms_now;
static uint32_t g_scratch[WALK_READ_MAX / 4u];

static uint32_t ap_now_ms(void);

/* It takes a command when no reply of ours is on its way, so up to 2.6 ms later: who cannot wait looks for rsp_seq afterwards */
static uint32_t l1c_lite_post(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2) {
    volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    uint32_t seq = mb->req_seq + 1u;
    if (seq == 0u) seq = 1u;
    mb->req_op      = op;
    mb->req_args[0] = a0;
    mb->req_args[1] = a1;
    mb->req_args[2] = a2;
    cm7_dsb();
    mb->req_seq = seq;
    cm7_dsb();
    return seq;
}
static uint32_t l1c_lite_wait(uint32_t seq) {
    volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    const uint32_t t0 = ap_now_ms();
    while (mb->rsp_seq != seq) {
        (void)s2_dwc3_poll(&g_usb);
        if ((uint32_t)(ap_now_ms() - t0) >= 500u) return 0xe00000feu;
    }
    cm7_dmb();
    return mb->rsp_status;
}
static uint32_t l1c_lite_rpc(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2) { return l1c_lite_wait(l1c_lite_post(op, a0, a1, a2)); }

/* The timer as one count of ticks */
static uint32_t bb_now(void) {
    const uint32_t bb28 = REG32(BB_TIMER_0);
    return ((bb28 >> 20) & 0x3ffu) * BB_SUBFRAME + (bb28 & 0xfffffu);
}

static uint32_t bb_since(uint32_t t0) {
    const uint32_t now = bb_now();
    return now >= t0 ? now - t0 : now + BB_WRAP - t0;
}

static void ap_calibrate_clock(void) {
    g_cyc_per_ms = AP_CYC_PER_MS;
    uint32_t bb0 = bb_now();
    uint32_t c0  = cm7_cycles();
    while (bb_since(bb0) < 122880u && (uint32_t)(cm7_cycles() - c0) < 1000000u) {
        cm7_nop();
    }
    uint32_t dc = (uint32_t)(cm7_cycles() - c0);
    if (bb_since(bb0) >= 122880u && dc >= 100000u && dc <= 1000000u) {
        g_cyc_per_ms = dc;
    }
}

static uint32_t ap_now_ms(void) {
    uint32_t cur = cm7_cycles();
    uint32_t dc = cur - g_ms_last_cyc;
    uint32_t cpm = g_cyc_per_ms;
    g_ms_last_cyc = cur;
    if (dc >= cpm) {
        uint32_t ms = dc / cpm;
        g_ms_now += ms;
        dc -= ms * cpm;
    }
    g_ms_rem_cyc += dc;
    if (g_ms_rem_cyc >= cpm) {
        g_ms_rem_cyc -= cpm;
        g_ms_now++;
    }
    return g_ms_now;
}

static int usb_tx_wait(uint32_t timeout_ms) {
    uint32_t t0 = ap_now_ms();
    while (g_usb.ep1_in_busy && g_usb.configured) {
        (void)s2_dwc3_poll(&g_usb);
        if ((uint32_t)(ap_now_ms() - t0) >= timeout_ms) {
            s2_dwc3_bulk_tx_abort(&g_usb);
            return -1;
        }
    }
    return g_usb.configured ? 0 : -1;
}

static int usb_send_buf(const void *src, uint32_t len) {
    const uint8_t *p = (const uint8_t *)src;
    uint32_t sent = 0u;
    while (sent < len) {
        uint32_t chunk = len - sent;
        if (chunk > S2_DWC3_BULK_TX_CAP) chunk = S2_DWC3_BULK_TX_CAP;
        if (usb_tx_wait(3000u) != 0) return -1;
        volatile uint8_t *dst = g_usb.dma->bulk_tx_buf;
        for (uint32_t i = 0u; i < chunk; i++) dst[i] = p[sent + i];
        cm7_dsb();
        if (s2_dwc3_bulk_tx_start(&g_usb, (uint32_t)(uintptr_t)dst, chunk) != 0) return -1;
        if (usb_tx_wait(3000u) != 0) return -1;
        sent += chunk;
    }
    return 0;
}

static void send_rsp(uint32_t cmd, uint32_t status, const void *payload, uint32_t len) {
    struct fpvs_rsp hdr = { FPVS_MAGIC, cmd, status, len };
    if (usb_send_buf(&hdr, (uint32_t)sizeof(hdr)) != 0) return;
    if (len > 0u && payload) (void)usb_send_buf(payload, len);
}

static int is_valid_nf(uint32_t nf) {
    return nf >= 0x08ecu && nf <= 0x0adfu; /* 5470.5..5969.5 MHz */
}

/* Bandwidth code 5: 22.4 MS/s, else 15.36. All four antennas with bit 12. Bits 16 to 23: a fixed gain (walk_bridge.h).
 * `freq`: nf, which gives the radio's own grid of whole MHz + 500 kHz, or kHz as they are. */
static uint32_t tune_5g(uint32_t freq, uint32_t bw_arg, uint32_t *out_ms) {
    uint32_t bw = bw_arg & 0xffu;
    REG32(L1C_CTRL_BASE + 0x90u) = 0u;
    uint32_t t0 = ap_now_ms();
    uint32_t rate = (bw == 5u) ? FPVOS_L1C_RATE_22M4 : FPVOS_L1C_RATE_15M36;
    uint32_t mask = (bw_arg & 0x1000u) ? 0x0fu : 0x03u;
    uint32_t st = l1c_lite_rpc(FPVOS_L1C_CMD_TUNE, freq, mask | (rate << 8), (uint32_t)walk_tune_gain(bw_arg, FPVOS_L1C_GAIN_DB_MAX));
    if (st == FPVOS_L1C_OK) {
        ap_calibrate_clock();
        (void)ap_now_ms();
    }
    if (out_ms) *out_ms = (uint32_t)(ap_now_ms() - t0);
    volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    if (st != FPVOS_L1C_OK) return 0u;
    return freq < 0x10000u ? (mb->cur_nf & 0xffffu) : mb->center_khz;
}

static void fill_rx_stats(uint32_t out[11], uint32_t second_word) {
    const volatile struct fpvos_l1c_mbox *mb =
        (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    out[0]  = mb->cur_nf;
    out[1]  = second_word;
    for (uint32_t i = 0u; i < 4u; i++) {
        out[2u + i] = mb->rx_power[i];
    }
    out[6]  = REG32(RXDFE_TICKS(0u));
    out[7]  = REG32(RXDFE_TICKS(1u));
    out[8]  = REG32(RXDFE_TICKS(2u));
    out[9]  = REG32(RXDFE_TICKS(3u));
    out[10] = 0u; /* upstream: whether its search paused the receiver */
}

#include "ap_stream.h"

static void handle_fpvs_cmd(const struct fpvs_req *req, uint32_t len) {
    if (!walk_cmd_allowed(req->cmd)) {
        send_rsp(req->cmd, 0xdead0001u, NULL, 0u);
        return;
    }
    if (req->cmd == FPVS_CMD_RDSHM) {
        if (!walk_read_allowed(req->a0, req->a1)) {
            send_rsp(req->cmd, 0xe0000001u, NULL, 0u);
            return;
        }
        const volatile uint32_t *src = (const volatile uint32_t *)(uintptr_t)req->a0;
        for (uint32_t i = 0u; i < req->a1 / 4u; i++) g_scratch[i] = src[i];
        send_rsp(req->cmd, 0u, g_scratch, req->a1);
        return;
    }
    if (req->cmd == FPVS_CMD_STREAM) {
        stream_command(req, len);
        return;
    }
    const uint32_t nf = req->a0;
    if (!is_valid_nf(nf) && (nf < FPVOS_L1C_BAND4_LO_MIN_KHZ || nf > FPVOS_L1C_BAND4_LO_MAX_KHZ)) {
        send_rsp(req->cmd, 0xe0000003u, NULL, 0u);
        return;
    }
    uint32_t settle_ms = 0u;
    const uint32_t cur = tune_5g(nf, req->a1, &settle_ms);
    uint32_t stats[11];
    fill_rx_stats(stats, settle_ms);
    send_rsp(req->cmd, (cur == nf) ? 0u : 0xe0000004u, stats, (uint32_t)sizeof(stats));
}

int main(void) {
    s2_ap_mpu_init_fpvos();
    cm7_dwt_init();
    ap_calibrate_clock();
    g_ms_last_cyc = cm7_cycles();

    (void)s2_dwc3_init(&g_usb, S2_DWC3_DMA_POOL_BASE);

    for (;;) {
        (void)s2_dwc3_poll(&g_usb);
        (void)ap_now_ms();
        if (!g_usb.configured) continue;
        if (g_usb.ep1_out_done) {
            g_usb.ep1_out_done = 0u;
            if (g_usb.ep1_out_len >= sizeof(struct fpvs_req)) {
                const volatile uint32_t *rw = (const volatile uint32_t *)(uintptr_t)g_usb.dma->bulk_rx_buf;
                const struct fpvs_req req = { rw[0], rw[1], rw[2], rw[3] };
                if (req.magic == FPVS_MAGIC) handle_fpvs_cmd(&req, g_usb.ep1_out_len);
            }
        }
        if (!g_usb.ep1_out_busy && !g_usb.ep1_out_done) (void)s2_dwc3_bulk_rx_arm(&g_usb, RX_ARM);
    }
}
