/*
 * sitl_cfg.c: the options of a run (sitl.h).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "sitl.h"

#include <stdlib.h>
#include <string.h>

#include "walk_stream.h"

static const struct { const char *name; size_t at; double usual; } k_opt[] = {
#define O(n, v) { #n, offsetof(sitl_cfg, n), v }
    O(mod, AVATAR_QPSK), O(ports, 1), O(both, 0), O(fps, 60), O(answers, 60), O(empty14, 1), O(copy3, 0), O(calls, 1), O(deaf, 0), O(lose, 0), O(jitter_us, 0.3),
    O(vtx_khz, 5805000), O(osd, 10),
    O(snr, 25), O(floor, 30), O(cfo, 1500), O(ppm, 3), O(pace, 5), O(echo, 0), O(echo_at, 40), O(fade_hz, 0), O(rice, -100), O(doppler, 0), O(dc, 0), O(phase_noise, 0),
    O(ant0, 0), O(ant1, 0), O(ant2, 0), O(ant3, 0), O(clip, 127), O(beacon, -200), O(cw, -200), O(cw_khz, 3000), O(wifi, -200), O(wifi_duty, 0.1), O(other, -200), O(other_ppm, 40),
    O(rx_khz, 5805000), O(gain, 1000), O(format, WALK_F_PAIR8), O(pick, 0), O(usb, 350), O(host_ms, 0), O(keep, 3), O(dsp, 0), O(dsp_slow, 1), O(usb_lose, 0),
    O(bursts, 420), O(seed, 1),
#undef O
};
enum { OPTS = sizeof k_opt / sizeof k_opt[0] };

void sitl_cfg_usual(sitl_cfg *c) {
    for (int i = 0; i < OPTS; i++) *(double *)((char *)c + k_opt[i].at) = k_opt[i].usual;
}

int sitl_cfg_set(sitl_cfg *c, const char *text, double *at) {
    static const struct { const char *name; double v; } words[] = {
        { "bpsk2", AVATAR_BPSK2 }, { "bpsk", AVATAR_BPSK }, { "qpsk", AVATAR_QPSK }, { "16qam", AVATAR_QAM16 }, { "64qam", AVATAR_QAM64 },
        { "quad8", WALK_F_QUAD8 }, { "one16", WALK_F_ONE16 }, { "pair8", WALK_F_PAIR8 }, { "one8", WALK_F_ONE8 }, { "auto", 1000 }, { "none", -200 },
    };
    const char *colon = strchr(text, ':'), *eq = strchr(text, '=');
    char *end;
    if (!eq) return -1;
    *at = -1;
    if (colon && colon < eq) {
        *at = strtod(text, &end);
        if (end != colon || *at < 0) return -1;
        text = colon + 1;
    }
    double v = strtod(eq + 1, &end);
    if (end == eq + 1 || *end) {
        size_t w = 0;
        while (w < sizeof words / sizeof words[0] && strcmp(eq + 1, words[w].name)) w++;
        if (w == sizeof words / sizeof words[0]) return -1;
        v = words[w].v;
    }
    for (int i = 0; i < OPTS; i++) {
        if (strlen(k_opt[i].name) != (size_t)(eq - text) || strncmp(k_opt[i].name, text, (size_t)(eq - text))) continue;
        if (c) *(double *)((char *)c + k_opt[i].at) = v;
        return 0;
    }
    return -1;
}
