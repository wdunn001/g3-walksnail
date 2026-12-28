#!/bin/sh
# Host tests. Run from the mod directory, with a tinkerglass checkout (or a link to one) at ./tinkerglass.
cd "$(dirname "$0")/.."
set -e
CC="cc -std=c11 -Wall -Wextra -Werror -Iinclude -Igen -Ipreload -Itinkerglass/device/sdk"
python3 test/walk_notx_test.py
run() { n=$1; shift; $CC "$@" test/$n.c -o /tmp/$n -lm -lpthread -ldl; timeout 120 /tmp/$n; }
run walk_bridge_test
$CC -O1 -no-pie test/walk_l1c_notx_test.c -o /tmp/walk_l1c_notx_test
timeout 600 /tmp/walk_l1c_notx_test
$CC service/walk_pipeline.c service/walk_receiver_file.c service/walk_receiver_null.c test/walk_pipeline_test.c -o /tmp/walk_pipeline_test
timeout 60 /tmp/walk_pipeline_test test/data/testsrc-720p.h265 1280 720 10 test/data/testsrc-1080p.h265 1920 1080 10
run fpvos_osd_test service/fpvos_osd_link.c
run fpvos_latency_test
run fpvos_enlarge_test -O2 -rdynamic service/fpvos_enlarge.c
run fpvos_panel_test -O2
run fpvos_lead_test -O2
run fpvos_strips_gate_test
run fpvos_sps_test
run fpvos_rx_gain_test
run fpvos_l1c_lite_test
run fpvos_session_test service/fpvos_session.c service/s2_loader.c
run fpvos_supervisor_test service/fpvos_session.c
run fpvos_aircraft_test
run fpvos_rec_test
run ar8030_ldpc_test service/ar8030_ldpc.c
run avatar_ldpc_test -O2 service/ar8030_ldpc.c
AVATAR="service/avatar_rx.c service/avatar_phy.c service/avatar_fft.c service/ar8030_ldpc.c"
python3 dsp/ceva/avatar_tables.py --check
python3 test/avatar_fft_dsp.py
run avatar_rx_test -O2 $AVATAR test/avatar_sim.c
echo ALL HOST TESTS OK
