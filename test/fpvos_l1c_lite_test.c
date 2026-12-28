/*
 * fpvos_l1c_lite_test.c — Host unit tests for standalone L1C Band 4 PLL/RF/LPF,
 * RXDFE rate & dump-tag configuration, amt.bin trim decoding, RX power helpers and FEM bypass (include/fpvos_l1c_lite.h).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "fpvos_channels.h"
#include "fpvos_l1c_lite.h"
#include "tg_walksnail_contract.h"

_Static_assert((uint32_t)TG_S2DSP_L1C_ITCM_GLOBAL == 0x71000000u, "l1c_itcm_global");
_Static_assert((uint32_t)TG_S2DSP_L1C_DTCM_GLOBAL == FPVOS_L1C_MBOX_GLOBAL, "l1c_dtcm_global");
_Static_assert((uint32_t)TG_S2DSP_L1C_LITE_MAGIC == FPVOS_L1C_MAGIC, "l1c_lite_magic");
_Static_assert((uint32_t)TG_S2DSP_IQ_RING_BASE == 0x732f0000u, "iq_ring_base");
_Static_assert((uint32_t)TG_S2DSP_AMT_SHM_BASE == 0x73005000u, "amt_shm_base");
_Static_assert((uint32_t)TG_S2DSP_MDM_SEQ0_CTRL == 0x52000800u, "mdm_seq0_ctrl");
_Static_assert((uint32_t)TG_S2DSP_MDM_SEQ0_RAM == 0x5200d000u, "mdm_seq0_ram");
_Static_assert((uint32_t)TG_S2DSP_MDM_SEQ0_SPI == 0x5200d800u, "mdm_seq0_spi");
_Static_assert((uint32_t)TG_S2DSP_L1C_SYS_GATE0 == 0x4000107cu, "l1c_sys_gate0");
_Static_assert((uint32_t)TG_S2DSP_L1C_SYS_GATE1 == 0x40001080u, "l1c_sys_gate1");
_Static_assert((uint32_t)TG_S2DSP_L1C_RST_CLR == 0x50013138u, "l1c_rst_clr");
_Static_assert((uint32_t)TG_S2DSP_L1C_RST_SET == 0x5001313cu, "l1c_rst_set");
_Static_assert((uint32_t)TG_S2DSP_L1C_RST_STAT == 0x50013140u, "l1c_rst_stat");

static int g_fail;
#define CHECK(c)                                                                  \
    do {                                                                          \
        if (!(c)) {                                                               \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c); \
            g_fail++;                                                             \
        }                                                                         \
    } while (0)

static void test_band4_pll_all_channels(void) {
    /* Reference fixture from stock L1C disassembly: R8 = 5917.5 MHz, ref_trim = 0 -> div=49, frac=0x1989cb. */
    uint32_t div = 0u, frac = 0u, w[4] = { 0 };
    CHECK(fpvos_l1c_band4_pll(5917500u, 0, &div, &frac, w) == 0);
    CHECK(div == 49u && frac == 0x1989cbu);
    CHECK(w[0] == 0x0731u && w[1] == 0x0664u && w[2] == 0x0589u && w[3] == 0x04cbu);

    /* Every channel of the list must lock with valid Band 4 PLL + RF cal tables. */
    for (int ch = 0; ch < FPVOS_NCH; ch++) {
        uint32_t lo_khz = (uint32_t)FPVOS_CH[ch].mhz * 1000u + 500u;
        uint32_t nf = (uint32_t)FPVOS_CH[ch].mhz - 3186u;
        CHECK(nf >= FPVOS_L1C_BAND4_NF_MIN && nf <= FPVOS_L1C_BAND4_NF_MAX);
        CHECK(fpvos_l1c_band4_pll(lo_khz, 0, &div, &frac, w) == 0);
        CHECK(div >= 40u && div <= 60u && (frac & 1u) == 1u && frac < FPVOS_L1C_PLL_FRAC_ONE);
        CHECK((w[0] >> 8) == 0x07u && (w[1] >> 8) == 0x06u &&
              (w[2] >> 8) == 0x05u && (w[3] >> 8) == 0x04u);
        struct fpvos_band4_rf_cal rf = fpvos_l1c_band4_rf_lookup(nf);
        CHECK(rf.b1_40 >= 0x04u && rf.b1_40 <= 0x0eu);
        CHECK(rf.lna_5g >= 0x03u && rf.lna_5g <= 0x10u);
        CHECK((fpvos_l1c_band4_b1_46(nf) & 0x80u) == 0x80u);
    }

    /* Dense sweep across the entire 5470..5969 MHz Band 4 span (every 10 MHz) */
    for (uint32_t mhz = 5470u; mhz <= 5960u; mhz += 10u) {
        uint32_t lo_khz = mhz * 1000u + 500u;
        uint32_t nf = mhz - 3186u;
        CHECK(fpvos_l1c_band4_pll(lo_khz, 0, &div, &frac, w) == 0);
        CHECK(div >= 40u && div <= 60u && (frac & 1u) == 1u);
        struct fpvos_band4_rf_cal rf = fpvos_l1c_band4_rf_lookup(nf);
        CHECK(rf.b1_40 >= 0x04u && rf.b1_40 <= 0x0eu);
    }

    /* Out-of-band frequencies must be rejected. */
    CHECK(fpvos_l1c_band4_pll(5400000u, 0, &div, &frac, w) != 0);
    CHECK(fpvos_l1c_band4_pll(6000000u, 0, &div, &frac, w) != 0);
}

static void test_gain_and_amt_trims(void) {
    CHECK(fpvos_l1c_gain_lut_byte(0u) == 0x16u);
    CHECK(fpvos_l1c_gain_lut_byte(16u) == 0x06u);
    CHECK(fpvos_l1c_gain_lut_byte(17u) == 0x28u);
    CHECK(fpvos_l1c_gain_lut_byte(43u) == 0x80u);
    CHECK(fpvos_l1c_gain_lut_byte(99u) == 0x80u);

    CHECK(fpvos_l1c_gain_db_to_step(45, 0) == 0u);
    CHECK(fpvos_l1c_gain_db_to_step(-41, 0) == 43u);
    CHECK(fpvos_l1c_gain_db_to_step(45, -5) == 0u);
    CHECK(fpvos_l1c_gain_db_to_step(45, 3) == 3u);

    /* RC-calibrated analog LPF cap matches live-verified 33 MHz wideband (rc=16 -> ~0x74? Check range). */
    for (uint32_t rc = 0u; rc <= 31u; rc++) {
        uint32_t c20 = fpvos_l1c_lpf_cap(rc, FPVOS_L1C_LPF_MULT_20M);
        uint32_t c33 = fpvos_l1c_lpf_cap(rc, FPVOS_L1C_LPF_MULT_33M);
        CHECK(c20 >= 48u && c20 <= 255u);
        CHECK(c33 >= 48u && c33 <= 255u);
        CHECK(c33 <= c20); /* wider bandwidth -> smaller cap code */
        uint32_t c40 = fpvos_l1c_lpf_cap(rc, FPVOS_L1C_LPF_MULT_40M);
        CHECK(c40 > 48u && c40 < c33); /* and not at the end of its range */
    }

    /* amt.bin payload parsing (blank -> 0; populated -> clamped [-12..+12]). */
    uint8_t amt[0x700];
    int8_t tr[4];
    memset(amt, 0, sizeof amt);
    CHECK(fpvos_l1c_parse_amt_trims(amt, 5839u, tr) == 0);
    CHECK(tr[0] == 0 && tr[1] == 0 && tr[2] == 0 && tr[3] == 0);

    amt[0x7cu] = 20u; amt[0x7du] = 20u; amt[0x7eu] = 10u; amt[0x7fu] = 20u;
    /* 5839 MHz -> df = 114: step 20 -> idx = (114/20)*2 + 1 = 11; step 10 -> idx = 11 */
    amt[0x608u + 0u * 30u + 11u * 2u] = (uint8_t)(int8_t)(-3);
    amt[0x608u + 1u * 30u + 11u * 2u] = (uint8_t)(int8_t)(4);
    amt[0x608u + 2u * 30u + 11u * 2u] = (uint8_t)(int8_t)(25);  /* clamp -> +12 */
    amt[0x608u + 3u * 30u + 11u * 2u] = (uint8_t)(int8_t)(-30); /* clamp -> -12 */
    CHECK(fpvos_l1c_parse_amt_trims(amt, 5839u, tr) == 1);
    CHECK(tr[0] == -3 && tr[1] == 4 && tr[2] == 12 && tr[3] == -12);
}

static void test_rxdfe_rates_and_tags(void) {
    struct fpvos_l1c_rxdfe_cfg rc;
    /* 15.36 MS/s (/16 HBF = 0x1f00, ChFIR bypassed, HW DCOC ON) */
    CHECK(fpvos_l1c_rate_params(FPVOS_L1C_RATE_15M36, &rc) == 0);
    CHECK(rc.d6 == 0x2ab79f09u && (rc.d6 & 0x1fc0u) == 0x1f00u);
    CHECK((rc.d6 & 0x00400000u) == 0u && (rc.d6 & 8u) != 0u);
    CHECK((rc.d7 >> 29) == 6u && rc.d32 == 0x20295555u && rc.d35 == 0x07u);
    CHECK(rc.block_bytes == 122880u && rc.ring_blocks == 6u);
    CHECK(rc.block_bytes * rc.ring_blocks <= 737280u);

    /* 11.2 MS/s (5 MHz fpvOS, /16 HBF = 0x1f00) */
    CHECK(fpvos_l1c_rate_params(FPVOS_L1C_RATE_11M2, &rc) == 0);
    CHECK(rc.d6 == 0x2ab79f09u && (rc.d6 & 0x1fc0u) == 0x1f00u);
    CHECK((rc.d6 & 0x00400000u) == 0u && (rc.d6 & 8u) != 0u);
    CHECK(rc.d0 == ((96u << 17) | (6u << 13) | 96u) && rc.d1 == 0x100a0000u);
    CHECK(rc.d32 == 0x2c1b6db6u && rc.d35 == 0x07u && rc.block_bytes == 89600u && rc.ring_blocks == 8u);

    /* 22.4 MS/s (10 MHz fpvOS wideband, /8 HBF = 0x1f80) */
    CHECK(fpvos_l1c_rate_params(FPVOS_L1C_RATE_22M4, &rc) == 0);
    CHECK(rc.d6 == 0x2ab79f89u && (rc.d6 & 0x1fc0u) == 0x1f80u);
    CHECK((rc.d6 & 0x00400000u) == 0u && (rc.d6 & 8u) != 0u);
    CHECK((rc.d7 >> 29) == 7u && rc.d32 == 0x2c1b6db6u && rc.d35 == 0x0fu);
    CHECK(rc.block_bytes == 179200u && rc.ring_blocks == 4u);
    CHECK(rc.block_bytes * rc.ring_blocks <= 737280u);

    /* 44.8 MS/s (40 MHz fpvOS wideband, /4 HBF = 0x1fc0): twice 22.4's symbols, stride and bytes */
    CHECK(fpvos_l1c_rate_params(FPVOS_L1C_RATE_44M8, &rc) == 0);
    CHECK(rc.d6 == 0x2ab79fc9u && (rc.d6 & 0x1fc0u) == 0x1fc0u);
    CHECK((rc.d6 & 0x00400000u) == 0u && (rc.d6 & 8u) != 0u);
    CHECK(rc.d0 == 0x0180e0c0u && rc.d1 == 0x10140000u && rc.d32 == 0x2c1b6db6u && rc.d35 == 0x1fu);
    CHECK(rc.block_bytes == 358400u && rc.ring_blocks == 2u);
    CHECK(rc.block_bytes * rc.ring_blocks <= 737280u);
    CHECK(rc.lpf_mult == (FPVOS_L1C_LPF_MULT_40M | FPVOS_L1C_LPF_ADC_OPEN));
    CHECK(fpvos_l1c_lpf_cap(13, rc.lpf_mult) == fpvos_l1c_lpf_cap(13, FPVOS_L1C_LPF_MULT_40M));

    /* 27.0 MS/s wideband */
    CHECK(fpvos_l1c_rate_params(FPVOS_L1C_RATE_27M0, &rc) == 0);
    CHECK(rc.d32 == 0x2497b425u && rc.d35 == 0x0fu);

    /* Invalid rate rejected */
    CHECK(fpvos_l1c_rate_params(99u, &rc) != 0);

    /* 2-ant 16-bit vs 4-ant 8-bit dump tags */
    CHECK(fpvos_l1c_lane_dump_tag(0u, 0x03u) == 0x78000031u);
    CHECK(fpvos_l1c_lane_dump_tag(1u, 0x03u) == 0x78000039u);
    CHECK(fpvos_l1c_lane_dump_tag(2u, 0x0cu) == 0x78000031u);
    CHECK(fpvos_l1c_lane_dump_tag(3u, 0x0cu) == 0x78000039u);
    CHECK(fpvos_l1c_lane_dump_tag(0u, 0x0fu) == 0x78000030u);
    CHECK(fpvos_l1c_lane_dump_tag(1u, 0x0fu) == 0x78000034u);
    CHECK(fpvos_l1c_lane_dump_tag(2u, 0x0fu) == 0x78000038u);
    CHECK(fpvos_l1c_lane_dump_tag(3u, 0x0fu) == 0x7800003cu);
}

static void test_mbox_power_and_fem(void) {
    /* Standalone IQ_RING 12-bit mean I^2+Q^2 power helpers (16-bit & 8-bit modes + saturation) */
    CHECK(offsetof(struct fpvos_l1c_mbox, rx_power) == 0xb0u);
    CHECK(offsetof(struct fpvos_l1c_mbox, door2_en) == 0xc0u);
    CHECK(sizeof(struct fpvos_l1c_mbox) <= 0x100u);
    /* RXDFE d[34] +6 dB/step saturating shifter, Door 2 planar 16-bit helpers, & HW power mask */
    CHECK(fpvos_l1c_rxdfe_d34(0u) == 0x80000400u);
    CHECK(fpvos_l1c_rxdfe_d34(FPVOS_L1C_RXDFE_D34_SHIFT_4ANT) == 0x80020400u);
    CHECK(fpvos_l1c_rxdfe_d34(5u) == 0x80050400u);
    CHECK(fpvos_l1c_rxdfe_d34(0x12u) == 0x80020400u); /* 4-bit shift field mask */
    CHECK(fpvos_l1c_door2_ctl(0x0fu, FPVOS_L1C_DOOR2_BURST_20M) == 0x040000f0u);
    CHECK(fpvos_l1c_door2_ctl(0x0fu, FPVOS_L1C_DOOR2_BURST_5M) == 0x010000f0u);
    CHECK(fpvos_l1c_door2_lane_addr_word(0x732f0000u, 0u, FPVOS_L1C_DOOR2_LANE_STRIDE) == (0x732f0000u >> 2));
    CHECK(fpvos_l1c_door2_lane_addr_word(0x732f0000u, 3u, FPVOS_L1C_DOOR2_LANE_STRIDE) == ((0x732f0000u + 3u * 179200u) >> 2));
    CHECK(FPVOS_L1C_DOOR2_LANE_STRIDE * 4u == 716800u); /* exact IQ_RING_BASE footprint */
    CHECK(FPVOS_L1C_DOOR2_RING_WORDS * 4u == FPVOS_L1C_DOOR2_LANE_STRIDE);
    CHECK(fpvos_l1c_rxdfe_hw_power(0xdeadbeefu) == 0x00adbeefu);
    CHECK(fpvos_l1c_rxdfe_hw_power(0x00000000u) == 0u);
    CHECK(FPVOS_L1C_FLAG_DOOR2 == (1u << 16));
    CHECK(fpvos_l1c_iq16_pwr_sample(0, 0) == 0u);
    CHECK(fpvos_l1c_iq16_pwr_sample(2047, 2047) == 8380418u);
    CHECK(fpvos_l1c_iq16_pwr_sample(-2047, 2047) == 8380418u);
    CHECK(fpvos_l1c_iq16_pwr_sample(38, 0) == 1444u);
    CHECK(fpvos_l1c_mean_power_iq16(0u) == 0u);
    CHECK(fpvos_l1c_mean_power_iq16(128ull * fpvos_l1c_iq16_pwr_sample(2047, 2047)) == 8380418u);
    CHECK(fpvos_l1c_mean_power_iq16(128ull * fpvos_l1c_iq16_pwr_sample(38, 0)) == 1444u);
    CHECK(fpvos_l1c_mean_power_iq16(128ull * fpvos_l1c_iq16_pwr_sample(4000, 4000)) == FPVOS_L1C_RX_POWER_MAX);
    CHECK(fpvos_l1c_mean_power_iq8(0u) == 0u);
    CHECK(fpvos_l1c_mean_power_iq8(128ull * fpvos_l1c_iq8_pwr_sample(127, 127)) == 8258048u);
    CHECK(fpvos_l1c_mean_power_iq8(128ull * fpvos_l1c_iq8_pwr_sample(-128, -128)) == FPVOS_L1C_RX_POWER_MAX);
    CHECK(fpvos_l1c_comb_cov_power(-100) == 0u);
    CHECK(fpvos_l1c_comb_cov_power(0) == 0u);
    CHECK(fpvos_l1c_comb_cov_power(88 * 158000) == 158000u);
    CHECK(fpvos_l1c_comb_cov_power(88 * 8380418) == FPVOS_L1C_RX_POWER_MAX);
    CHECK(fpvos_l1c_comb_cov_power(0x7fffffff) == FPVOS_L1C_RX_POWER_MAX);

    /* External FEM LNA bypass hysteresis, Bank 1 RX GPIO map, and amt.bin trim compensation */
    CHECK(fpvos_l1c_fem_lna_step(1u, 22u) == 1u);
    CHECK(fpvos_l1c_fem_lna_step(1u, 23u) == 0u); /* <= -1 dB -> bypass ON */
    CHECK(fpvos_l1c_fem_lna_step(0u, 20u) == 0u); /* hysteresis holds bypass */
    CHECK(fpvos_l1c_fem_lna_step(0u, 19u) == 0u);
    CHECK(fpvos_l1c_fem_lna_step(0u, 18u) == 1u); /* >= +9 dB -> LNA back ON */
    CHECK(fpvos_l1c_fem_b1_rx(0x0fu, 0x0fu) == 0x4bu); /* all 4 LNAs ON */
    CHECK(fpvos_l1c_fem_b1_rx(0x0fu, 0x00u) == 0xd8u); /* all 4 LNAs bypassed */
    CHECK(fpvos_l1c_fem_b1_rx(0x0fu, 0x0bu) == 0x5bu); /* ANT2 bypassed only */
    CHECK(fpvos_l1c_fem_b1_rx(0x0fu, 0x07u) == 0xcbu); /* ANT3 bypassed only */
    CHECK(fpvos_l1c_vstep_to_lut(23u, 0, 1u) == 23u);
    CHECK(fpvos_l1c_vstep_to_lut(23u, 0, 0u) == 14u); /* +18 dB (-9 step) comp */
    CHECK(fpvos_l1c_vstep_to_lut(23u, -2, 0u) == 12u); /* amt.bin trim + bypass comp */
    CHECK(fpvos_l1c_vstep_to_lut(43u, 0, 0u) == 34u);
    CHECK(fpvos_l1c_vstep_to_lut(0u, -5, 1u) == 0u);
}

int main(void) {
    test_band4_pll_all_channels();
    test_gain_and_amt_trims();
    test_rxdfe_rates_and_tags();
    test_mbox_power_and_fem();
    if (g_fail) {
        fprintf(stderr, "fpvos_l1c_lite_test: %d failure(s)\n", g_fail);
        return 1;
    }
    printf("fpvos_l1c_lite_test: OK\n");
    return 0;
}
