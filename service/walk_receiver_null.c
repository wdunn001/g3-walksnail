/*
 * walk_receiver_null.c — a receiver that takes nothing and says nothing, for tests. mod.json has service/avatar_receiver.c in its place.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "walk_receiver.h"

static void *null_open(const walk_sink *sink) {
    static walk_sink s;
    s = *sink;
    return &s;
}
static int null_iq(void *rx, const walk_iq *iq) { (void)rx; (void)iq; return -1; }
static int null_dsp(void *rx, const walk_dsp_result *r) { (void)rx; (void)r; return -1; }
static void null_done(void *rx) { (void)rx; }

const walk_receiver_ops *walk_receiver_radio(void) {
    static const walk_receiver_ops k = {
        .name = "none", .want = { .rate_hz = 22400000u, .antennas = 0x0fu },
        .open = null_open, .push_iq = null_iq, .push_dsp = null_dsp, .flush = null_done, .close = null_done,
    };
    return &k;
}
