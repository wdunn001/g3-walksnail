/* SPDX-License-Identifier: MIT */
/*
 * l1c_walksnail.c — Standalone Sparrow2 L1C firmware, Band 4 (5.8 GHz) receive only. From upstream's l1c_fpvos.c with the
 * transmit path taken out: no TXDFE driver, no scheduler, no power table, no calibration, no transmit DAC.
 *
 * Boots from cold reset with zero stock l1c.img (only bootarea.img + scp.img), publishes
 * struct fpvos_l1c_mbox at L1C DTCM 0x20000000 (AP global 0x71200000), and runs:
 *   - 247 MHz AFE PLL + 4x RX ADC + 780 MHz DSP PLL
 *   - Per-port live MEASURE_RC (RFIC0 + RFIC1) + factory amt.bin Band 4 trims (0x73005000)
 *   - Fast <15 ms Band 4 retune (5470..5970 MHz)
 *   - Configurable RXDFE rate (15.36 / 11.2 / 22.4 / 44.8 / 27.0 / 17.0 MS/s) & 2-ant/4-ant mask
 *   - Independent 4-antenna RFIC RX gain control (zero stock L1C overwrite)
 */
#define S2_CUSTOM_HARDFAULT 1
#include "l1c/s2_crt0.h"
#include "l1c/s2_cm7.h"
#include "../../gen/tg_walksnail_contract.h"
#include "../../include/fpvos_l1c_lite.h"
#include "../../include/fpvos_rx_gain.h"
#include "../../include/walk_gain.h"
#include "../../include/walk_stream.h"

#include "l1c/rfic.c"
#include "l1c/rxdfe.c"

#define AMT_SHM_BASE 0x73005000u
#define L1C_CTRL_SHM_ADDR 0x733f8100u /* shared words for diagnostics */
#define L1C_STAT_MAGIC_W  0x43314c46u /* 'FL1C' */

__attribute__((section(".mailbox")))
static volatile struct fpvos_l1c_mbox g_mbox;

static uint32_t g_prev_sf;
static uint32_t g_cur_lpf_mult;
static int      g_has_tuned;
static uint8_t  g_agc_auto;
static uint8_t  g_agc_hold_ticks;
static uint8_t  g_agc_quiet[4];

#define FPVOS_L1C_AGC_MAX_STEP 40u /* -35 dB floor for pre-lock AGC (genuine IQ_RING power) */

/* The gain control goes by the AP's windows while it has any, and by itself every 8 ms otherwise */
#define GATE_HOLD   16u     /* 8 ms ticks without a window until then */
#define GATE_MS     22400u  /* samples of 1 ms */
#define GATE_AFTER  512u    /* the ring is some samples behind the timer */
static struct {
    uint32_t seq, at, len, n, open, hold;
    uint32_t power[4][WALK_GAIN_LOOKS];
    uint8_t  quiet[4];
} g_gate;

static void clear_mbox(void)
{
    volatile uint8_t *p = (volatile uint8_t *)&g_mbox;
    for (size_t i = 0u; i < sizeof(g_mbox); i++) p[i] = 0u;
}

static void sync_gain_mbox(void)
{
    for (unsigned a = 0u; a < 4u; a++) {
        g_mbox.gain_idx[a]  = g_gain_idx[a];
        g_mbox.gain_byte[a] = g_gain_byte[a];
    }
    g_mbox.fem_lna_mask = rfic_fem_lna_mask() | ((g_fem_rx_b1 & 0xffu) << 8);
}

static void agc_reset(int enable)
{
    g_agc_auto       = enable ? 1u : 0u;
    g_agc_hold_ticks = enable ? 2u : 0u; /* skip 2 x 8 ms = 16 ms lane-reset transients */
    for (unsigned a = 0u; a < 4u; a++) g_agc_quiet[a] = 0u;
}

/* Pre-lock AGC runs at 125 Hz (every 8 ms) ONLY while g_agc_auto != 0 (before AP takes
 * gain ownership via CMD_SET_GAIN_STEPS), eliminating L1C SHARERAM contention during RX. */
static void agc_on_8ms_tick(void)
{
    uint32_t mask = g_mbox.ant_mask & 0x0fu;
    if (!g_agc_auto || mask == 0u) return;
    if (g_agc_hold_ticks > 0u) { g_agc_hold_ticks--; return; }
    if (g_gate.hold > 0u) { g_gate.hold--; return; }
    uint8_t steps[4];
    uint32_t changed = 0u;
    for (unsigned a = 0u; a < 4u; a++) {
        steps[a] = g_gain_idx[a];
        if (!(mask & (1u << a))) continue;
        uint32_t pwr = g_mbox.rx_power[a];
        if (pwr > FPVOS_GAIN_CLIP) {
            uint32_t nxt = (uint32_t)steps[a] + 4u; /* fast -8 dB clip recovery */
            if (nxt > FPVOS_L1C_AGC_MAX_STEP) nxt = FPVOS_L1C_AGC_MAX_STEP;
            if (nxt != steps[a]) { steps[a] = (uint8_t)nxt; changed |= (1u << a); }
            g_agc_quiet[a] = 0u;
        } else if (pwr > FPVOS_GAIN_HIGH) {
            g_agc_quiet[a] = 0u;
            uint32_t nxt = steps[a];
            for (uint32_t p = pwr; p > FPVOS_GAIN_TARGET && nxt < FPVOS_L1C_AGC_MAX_STEP; p = (p / 8u) * 5u) {
                nxt++;
            }
            if (nxt != steps[a]) { steps[a] = (uint8_t)nxt; changed |= (1u << a); }
        } else if (pwr < FPVOS_GAIN_LOW) {
            if (++g_agc_quiet[a] >= 4u) {
                g_agc_quiet[a] = 0u;
                if (steps[a] > 0u) { steps[a]--; changed |= (1u << a); }
            }
        } else {
            g_agc_quiet[a] = 0u;
        }
    }
    if (changed) {
        (void)rfic_set_gain_steps(changed, steps);
        sync_gain_mbox();
    }
}

/* Behind a window: the gain for the next one */
static void gate_close(void)
{
    g_gate.open = 0u;
    if (g_gate.n == 0u) return;
    uint8_t steps[4];
    uint32_t changed = 0u;
    for (unsigned a = 0u; a < 4u; a++) {
        steps[a] = g_gain_idx[a];
        if (!(g_mbox.ant_mask >> a & 1u)) continue;
        const uint32_t p = walk_gain_middle(g_gate.power[a], g_gate.n);
        g_mbox.rx_power[a] = p;
        steps[a] = (uint8_t)walk_gain_next(&g_gate.quiet[a], g_gain_idx[a], p, FPVOS_L1C_AGC_MAX_STEP);
        if (steps[a] != g_gain_idx[a]) changed |= 1u << a;
    }
    if (changed) {
        (void)rfic_set_gain_steps(changed, steps);
        sync_gain_mbox();
    }
}

/* Each pass of the main loop, `now` by the timer: the power in the window, ms by ms */
static void gate_step(uint32_t now)
{
    if (!g_agc_auto || g_mbox.rate_mode != FPVOS_L1C_RATE_22M4) return;
    if (g_gate.open) {
        const int32_t in = walk_diff(now, g_gate.at), len = (int32_t)g_gate.len;
        if (in > 2 * len) g_gate.open = 0u; /* it was over when it came */
        else {
            if (g_gate.n < WALK_GAIN_LOOKS && in >= (int32_t)(GATE_MS * (g_gate.n + 1u) + GATE_AFTER) && in <= len + (int32_t)GATE_AFTER) {
                uint32_t p[4];
                rxdfe_measure_power(p);
                for (unsigned a = 0u; a < 4u; a++) g_gate.power[a][g_gate.n] = p[a];
                g_gate.n++;
            }
            if (in >= len) gate_close();
        }
    }
    const uint32_t seq = g_mbox.win_seq;
    if (seq == 0u || seq == g_gate.seq) return;
    cm7_dmb();
    const uint32_t at = g_mbox.win_at, len = g_mbox.win_len;
    cm7_dmb();
    if (g_mbox.win_seq != seq) return; /* the next one is just being written */
    if (g_gate.open) gate_close();
    g_gate.seq  = seq;
    g_gate.at   = at;
    g_gate.len  = len;
    g_gate.n    = 0u;
    g_gate.open = at < WALK_STREAM_WRAP && len >= GATE_MS && len <= WALK_CHUNKS_MAX * WALK_CHUNK;
    if (g_gate.open) g_gate.hold = GATE_HOLD;
}

static enum fpvos_l1c_status handle_tune(uint32_t freq_arg, uint32_t mode_arg, int32_t gain_arg)
{
    /* Accept either Band-4 nf (< 0x10000, e.g. 0x0a5d = 5839 MHz) or center frequency in kHz. */
    uint32_t lo_khz, nf, freq_mhz;
    if (freq_arg < 0x10000u) {
        nf = freq_arg;
        if (nf < FPVOS_L1C_BAND4_NF_MIN || nf > FPVOS_L1C_BAND4_NF_MAX) return FPVOS_L1C_BAD_ARG;
        freq_mhz = nf + 3186u;
        lo_khz   = freq_mhz * 1000u + 500u; /* matches stock Band-4 +500 kHz LO grid */
    } else {
        lo_khz = freq_arg;
        if (lo_khz < FPVOS_L1C_BAND4_LO_MIN_KHZ || lo_khz > FPVOS_L1C_BAND4_LO_MAX_KHZ) {
            return FPVOS_L1C_BAD_ARG;
        }
        freq_mhz = lo_khz / 1000u;
        nf = (freq_mhz >= 3186u) ? (freq_mhz - 3186u) : FPVOS_L1C_BAND4_NF_MIN;
    }

    uint32_t ant_mask  = mode_arg & 0x0fu;
    if (ant_mask == 0u) ant_mask = 0x03u; /* default ANT0+ANT1 16-bit */
    uint32_t rate_mode  = (mode_arg >> 8) & 0x0fu;
    uint32_t want_door2 = (mode_arg & FPVOS_L1C_FLAG_DOOR2) ? 1u : 0u;
    struct fpvos_l1c_rxdfe_cfg rcfg;
    if (fpvos_l1c_rate_params(rate_mode, &rcfg) != 0) return FPVOS_L1C_BAD_ARG;

    uint32_t pll_words[4];
    if (fpvos_l1c_band4_pll(lo_khz, g_mbox.ref_trim, (uint32_t *)0, (uint32_t *)0, pll_words) != 0) {
        return FPVOS_L1C_BAD_ARG;
    }

    /* Load factory amt.bin Band 4 trims from SHARERAM 0x73005000 if available. */
    int8_t trims[4];
    if (fpvos_l1c_parse_amt_trims((const volatile uint8_t *)(uintptr_t)AMT_SHM_BASE, freq_mhz, trims)) {
        rfic_set_rx_trim(trims);
        for (unsigned a = 0u; a < 4u; a++) g_mbox.rx_trim[a] = trims[a];
    }

    int auto_gain = (gain_arg == FPVOS_L1C_GAIN_KEEP || gain_arg == FPVOS_L1C_GAIN_DB_MAX);
    uint8_t steps[4];
    /* An antenna that was off has no step of its own: it takes the least gain of those that were on, not the most there is */
    uint8_t was_on = 0u;
    for (unsigned a = 0u; a < 4u; a++) if ((g_mbox.ant_mask >> a & 1u) && g_gain_idx[a] > was_on) was_on = g_gain_idx[a];
    for (unsigned a = 0u; a < 4u; a++) {
        if (gain_arg == FPVOS_L1C_GAIN_KEEP && g_has_tuned) {
            steps[a] = (g_mbox.ant_mask >> a & 1u) ? g_gain_idx[a] : was_on;
        } else {
            /* Start mid-range (+25 dB) under pre-lock AGC so near-field never clips on ms 0.
             * Trim and FEM LNA bypass compensation are applied inside rfic_tune_port(). */
            int32_t db = auto_gain ? 25 : gain_arg;
            steps[a] = fpvos_l1c_gain_db_to_step(db, 0);
        }
    }

    uint32_t expect_d2 = (want_door2 && ant_mask == 0x0fu && fpvos_l1c_door2_rate(rate_mode)) ? 1u : 0u;
    int fast_retune = (g_mbox.state == FPVOS_L1C_STATE_RUNNING &&
                       ant_mask == g_mbox.ant_mask &&
                       rate_mode == g_mbox.rate_mode &&
                       expect_d2 == g_mbox.door2_en &&
                       rcfg.lpf_mult == g_cur_lpf_mult);

    /* Run live per-port MEASURE_RC once on first tune (after AP has booted, keeping cold boot <30 ms). */
    if (!g_port_rc_valid && g_mbox.afe_locked) {
        uint32_t rc0 = 16u, rc1 = 16u;
        if (rfic_measure_rc_port(0u, &rc0) == FPVOS_L1C_OK) g_mbox.rc_port[0] = rc0;
        if (rfic_measure_rc_port(1u, &rc1) == FPVOS_L1C_OK) g_mbox.rc_port[1] = rc1;
        g_mbox.rc_valid_mask = g_port_rc_valid;
    }

    uint32_t rf_chk[2] = { 0u, 0u };
    if (!fast_retune && g_mbox.state == FPVOS_L1C_STATE_RUNNING) {
        rxdfe_stop();
    }

    enum fpvos_l1c_status st = rfic_start_band4(ant_mask, nf, pll_words, rcfg.lpf_mult, steps, rf_chk);
    g_mbox.rf_reg_check[0] = rf_chk[0];
    g_mbox.rf_reg_check[1] = rf_chk[1];
    if (st != FPVOS_L1C_OK) return st;

    if (!fast_retune) {
        rxdfe_start_modem_timer();
        st = rxdfe_start(ant_mask, rate_mode, g_mbox.nco_step, 0u, want_door2);
        if (st != FPVOS_L1C_OK) {
            rfic_stop_all(ant_mask);
            return st;
        }
        g_prev_sf = (bb_timer_read() >> 20) & 0x3ffu;
    }

    uint32_t bw_hi = (rate_mode >= FPVOS_L1C_RATE_22M4) ? (5u << 16) : (4u << 16);
    g_cur_lpf_mult        = rcfg.lpf_mult;
    g_has_tuned           = 1;
    g_mbox.cur_nf         = bw_hi | nf;
    g_mbox.center_khz     = lo_khz;
    g_mbox.ant_mask       = ant_mask;
    g_mbox.rate_mode      = rate_mode;
    g_mbox.resampler_step    = g_rx_resamp_step;
    g_mbox.ring_base         = g_rx_ring_base;
    g_mbox.ring_len          = g_rx_ring_len;
    g_mbox.door2_en          = g_rx_door2_en;
    g_mbox.door2_lane_stride = g_rx_door2_en ? DOOR2_LANE_STRIDE : 0u;
    g_mbox.door2_ring_words  = g_rx_door2_en ? DOOR2_RING_WORDS : 0u;
    g_mbox.door2_wr0         = g_rx_door2_en ? g_rx_door2_wr0 : 0u;
    g_mbox.state             = FPVOS_L1C_STATE_RUNNING;
    agc_reset(auto_gain);
    sync_gain_mbox();
    /* Mirror into SHARERAM L1C_SHM telemetry so existing diagnostics work identically. */
    volatile uint32_t *shm = (volatile uint32_t *)(uintptr_t)L1C_CTRL_SHM_ADDR;
    shm[4]  = L1C_STAT_MAGIC_W;
    shm[30]++; /* rxdfe_calls */
    shm[31] = (rate_mode >= FPVOS_L1C_RATE_22M4) ? 0x0504u : 0x0404u;
    shm[32] = rcfg.d7;
    shm[33]++; /* rxdfe_forced */
    cm7_dsb();
    return FPVOS_L1C_OK;
}

static uint32_t dispatch_cmd(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2)
{
    switch (op) {
    case FPVOS_L1C_CMD_QUERY:
        return FPVOS_L1C_OK;

    case FPVOS_L1C_CMD_MEASURE_RC: {
        if (a0 > 2u || (int32_t)a1 < -10000000 || (int32_t)a1 > 10000000) return FPVOS_L1C_BAD_ARG;
        g_mbox.ref_trim = (int32_t)a1;
        if (a0 == 2u) {
            uint32_t rc0 = 16u, rc1 = 16u;
            enum fpvos_l1c_status s0 = rfic_measure_rc_port(0u, &rc0);
            enum fpvos_l1c_status s1 = rfic_measure_rc_port(1u, &rc1);
            if (s0 == FPVOS_L1C_OK) g_mbox.rc_port[0] = rc0;
            if (s1 == FPVOS_L1C_OK) g_mbox.rc_port[1] = rc1;
            g_mbox.rc_valid_mask = g_port_rc_valid;
            return (s0 != FPVOS_L1C_OK) ? s0 : s1;
        }
        uint32_t rc = 16u;
        enum fpvos_l1c_status st = rfic_measure_rc_port(a0, &rc);
        if (st == FPVOS_L1C_OK) {
            g_mbox.rc_port[a0]   = rc;
            g_mbox.rc_valid_mask = g_port_rc_valid;
        }
        return st;
    }

    case FPVOS_L1C_CMD_SET_TRIM: {
        int8_t tr[4];
        for (unsigned a = 0u; a < 4u; a++) {
            tr[a] = (int8_t)((a0 >> (a << 3)) & 0xffu);
            g_mbox.rx_trim[a] = tr[a];
        }
        rfic_set_rx_trim(tr);
        if ((int32_t)a1 >= -10000000 && (int32_t)a1 <= 10000000) g_mbox.ref_trim = (int32_t)a1;
        return FPVOS_L1C_OK;
    }

    case FPVOS_L1C_CMD_TUNE:
        return handle_tune(a0, a1, (int32_t)a2);

    case FPVOS_L1C_CMD_SET_RATE: {
        if (g_mbox.state != FPVOS_L1C_STATE_RUNNING) return FPVOS_L1C_NOT_RUNNING;
        struct fpvos_l1c_rxdfe_cfg rcfg;
        if (fpvos_l1c_rate_params(a0, &rcfg) != 0) return FPVOS_L1C_BAD_ARG;
        uint32_t new_mask   = (a1 & 0x0fu) ? (a1 & 0x0fu) : g_mbox.ant_mask;
        uint32_t want_door2 = (a1 & FPVOS_L1C_FLAG_DOOR2) ? 1u : 0u;
        if (new_mask != g_mbox.ant_mask) {
            return handle_tune(g_mbox.center_khz,
                               new_mask | (a0 << 8) | (want_door2 ? FPVOS_L1C_FLAG_DOOR2 : 0u),
                               FPVOS_L1C_GAIN_KEEP);
        }
        if (rcfg.lpf_mult != g_cur_lpf_mult) {
            enum fpvos_l1c_status st = rfic_set_lpf(rcfg.lpf_mult, g_mbox.lpf_check);
            if (st != FPVOS_L1C_OK) return st;
            g_cur_lpf_mult = rcfg.lpf_mult;
        }
        rxdfe_switch_rate_live(a0, a2, want_door2);
        if (g_agc_auto) agc_reset(1);
        g_mbox.rate_mode         = a0;
        g_mbox.resampler_step    = g_rx_resamp_step;
        g_mbox.ring_len          = g_rx_ring_len;
        g_mbox.door2_en          = g_rx_door2_en;
        g_mbox.door2_lane_stride = g_rx_door2_en ? DOOR2_LANE_STRIDE : 0u;
        g_mbox.door2_ring_words  = g_rx_door2_en ? DOOR2_RING_WORDS : 0u;
        g_mbox.door2_wr0         = g_rx_door2_en ? g_rx_door2_wr0 : 0u;
        volatile uint32_t *shm = (volatile uint32_t *)(uintptr_t)L1C_CTRL_SHM_ADDR;
        shm[30]++;
        shm[32] = rcfg.d7;
        return FPVOS_L1C_OK;
    }

    case FPVOS_L1C_CMD_SET_LPF: {
        if (g_mbox.state != FPVOS_L1C_STATE_RUNNING) return FPVOS_L1C_NOT_RUNNING;
        if ((a0 & ~FPVOS_L1C_LPF_ADC_OPEN) < 0x4000u || (a0 & ~FPVOS_L1C_LPF_ADC_OPEN) > 0x40000u) return FPVOS_L1C_BAD_ARG;
        enum fpvos_l1c_status st = rfic_set_lpf(a0, g_mbox.lpf_check);
        if (st == FPVOS_L1C_OK) g_cur_lpf_mult = a0;
        return st;
    }

    case FPVOS_L1C_CMD_SET_GAIN_DB: {
        if (g_mbox.state != FPVOS_L1C_STATE_RUNNING) return FPVOS_L1C_NOT_RUNNING;
        agc_reset(0);
        uint32_t mask = a0 ? (a0 & 0x0fu) : g_mbox.ant_mask;
        int32_t db[4] = {
            (int16_t)(a1 & 0xffffu), (int16_t)((a1 >> 16) & 0xffffu),
            (int16_t)(a2 & 0xffffu), (int16_t)((a2 >> 16) & 0xffffu),
        };
        uint8_t steps[4];
        for (unsigned a = 0u; a < 4u; a++) {
            steps[a] = fpvos_l1c_gain_db_to_step(db[a], 0);
        }
        enum fpvos_l1c_status st = rfic_set_gain_steps(mask, steps);
        sync_gain_mbox();
        return st;
    }

    case FPVOS_L1C_CMD_SET_GAIN_STEPS: {
        if (g_mbox.state != FPVOS_L1C_STATE_RUNNING) return FPVOS_L1C_NOT_RUNNING;
        agc_reset(0);
        uint32_t mask = a0 ? (a0 & 0x0fu) : g_mbox.ant_mask;
        uint8_t steps[4];
        for (unsigned a = 0u; a < 4u; a++) steps[a] = (uint8_t)((a1 >> (a << 3)) & 0xffu);
        enum fpvos_l1c_status st = rfic_set_gain_steps(mask, steps);
        sync_gain_mbox();
        return st;
    }

    case FPVOS_L1C_CMD_SET_NCO:
        if (g_mbox.state != FPVOS_L1C_STATE_RUNNING) return FPVOS_L1C_NOT_RUNNING;
        g_mbox.nco_step = a0;
        rxdfe_set_nco(a0);
        return FPVOS_L1C_OK;

    case FPVOS_L1C_CMD_CAL_DCOC: {
        if (g_mbox.state != FPVOS_L1C_STATE_RUNNING) return FPVOS_L1C_NOT_RUNNING;
        uint32_t mask = a0 ? (a0 & 0x0fu) : g_mbox.ant_mask;
        uint32_t vm = 0u, br = 0u, ar = 0u;
        enum fpvos_l1c_status st = rfic_cal_dcoc(mask, a1, &vm, &br, &ar);
        if (st == FPVOS_L1C_OK) {
            g_mbox.dcoc_valid_mask = vm;
            g_mbox.dcoc_before_rms = br;
            g_mbox.dcoc_after_rms  = ar;
        }
        return st;
    }

    case FPVOS_L1C_CMD_STOP: {
        if (g_mbox.state == FPVOS_L1C_STATE_RUNNING) {
            rxdfe_stop();
            rfic_stop_all(g_mbox.ant_mask);
        }
        g_mbox.state = FPVOS_L1C_STATE_IDLE;
        return FPVOS_L1C_OK;
    }

    default:
        return FPVOS_L1C_BAD_CMD;
    }
}

void HardFault_Handler(void)
{
    /* The front end off on any fault. */
    S2_REG32(RF_GPIO_BANK1) = 0u;
    g_mbox.fault_cfsr = S2_REG32(CM7_SCB_CFSR);
    g_mbox.fault_hfsr = S2_REG32(CM7_SCB_HFSR);
    g_mbox.state      = FPVOS_L1C_STATE_FAULT;
    cm7_dsb();
    for (;;) cm7_wfi();
}

int main(void)
{
    clear_mbox();
    rfic_init_fem_defaults();
    g_mbox.version    = FPVOS_L1C_VERSION;
    g_mbox.rc_port[0] = 16u;
    g_mbox.rc_port[1] = 16u;

    /* Cold-boot AFE 247 MHz PLL + 4x RX ADC + 780 MHz DSP PLL + RF GPIO reset
     * (matches silicon-verified l1c_ofdm.c cold boot; MEASURE_RC/BB_TIMER_0 run on first TUNE). */
    g_mbox.afe_locked = (uint32_t)rfic_init_afe_clocks();

    cm7_dmb();
    g_mbox.magic = FPVOS_L1C_MAGIC;
    cm7_dsb();

    for (;;) {
        g_mbox.heartbeat++;

        /* 1. Exact 1 kHz BB_TIMER_0 subframe tick once the modem timer is active. Calling bb_timer_read() every loop
         * iteration also keeps 0x52000028/2c continuously refreshed for the AP. */
        if (g_rx_timer_started) {
            const uint32_t bb = bb_timer_read(), cur_sf = (bb >> 20) & 0x3ffu;
            if (g_mbox.state == FPVOS_L1C_STATE_RUNNING) gate_step(walk_timer_sample(bb));
            if (cur_sf != g_prev_sf) {
                g_prev_sf = cur_sf;
                if (g_mbox.state == FPVOS_L1C_STATE_RUNNING) {
                    rxdfe_read_hw_telemetry(g_mbox.hw_power, g_mbox.hw_clip);
                }
                /* IQ_RING is read on L1C only every 8 ms during initial pre-lock AGC, so DUMP_DMA has no
                 * SHARERAM arbiter contention once a receiver has taken the gain. */
                if (g_agc_auto && g_mbox.state == FPVOS_L1C_STATE_RUNNING && (cur_sf & 7u) == 0u) {
                    if (g_gate.hold == 0u) rxdfe_measure_power(g_mbox.rx_power);
                    agc_on_8ms_tick();
                }
            }
        }

        /* 3. Keep the RXDFE descriptor ring fed. */
        if (g_mbox.state == FPVOS_L1C_STATE_RUNNING) {
            uint32_t done[4], cur = 0u;
            rxdfe_poll(done, &cur);
            for (unsigned a = 0u; a < 4u; a++) g_mbox.rxdfe_done[a] = done[a];
            g_mbox.dma_cursor = cur;
        }

        /* 5. Poll AP -> L1C control mailbox */
        uint32_t seq = g_mbox.req_seq;
        if (seq == 0u || seq == g_mbox.rsp_seq) continue;

        cm7_dmb();
        uint32_t op = g_mbox.req_op;
        uint32_t a0 = g_mbox.req_args[0];
        uint32_t a1 = g_mbox.req_args[1];
        uint32_t a2 = g_mbox.req_args[2];
        cm7_dmb();
        if (g_mbox.req_seq != seq) continue;

        g_mbox.rsp_status = dispatch_cmd(op, a0, a1, a2);
        cm7_dmb();
        g_mbox.rsp_seq = seq;
        cm7_dsb();
    }
}
