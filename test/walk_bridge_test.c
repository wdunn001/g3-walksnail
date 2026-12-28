/*
 * walk_bridge_test.c — the commands there are between host and AP (include/walk_bridge.h).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>

#include "walk_bridge.h"

int main(void) {
    int n = 0;
    for (uint32_t c = 0; c < 0x10000u; c++) {
        if (!walk_cmd_allowed(c)) continue;
        assert(c == FPVS_CMD_RDSHM || c == FPVS_CMD_TUNE_5G || c == FPVS_CMD_STREAM);
        n++;
    }
    assert(n == 3);
    /* the numbers upstream's transmit commands had */
    static const uint32_t gone[] = { 8, 11, 12, 15, 16, 17, 18, 19, 20, 21, 22 };
    for (unsigned i = 0; i < sizeof gone / sizeof gone[0]; i++) assert(!walk_cmd_allowed(gone[i]));
    assert(walk_read_allowed(0x73000000u, 4096u) && walk_read_allowed(0x71200000u, 256u));
    assert(!walk_read_allowed(0x52000000u, 4u) && !walk_read_allowed(0x48059600u, 4u));
    assert(!walk_read_allowed(0x733ffffcu, 8u) && !walk_read_allowed(0x73000000u, 0u));
    assert(!walk_read_allowed(0x73000001u, 4u) && !walk_read_allowed(0xfffffffcu, 8u));
    /* gain control, or a gain that stays */
    assert(walk_tune_gain(5u | WALK_TUNE_QUAD, 45) == 45);
    for (int db = -41; db <= 45; db++) assert(walk_tune_gain(5u | WALK_TUNE_QUAD | WALK_TUNE_GAIN(db), 1000) == db);
    printf("walk_bridge_test: OK\n");
    return 0;
}
