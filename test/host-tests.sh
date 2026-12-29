#!/bin/sh
# Host tests. Run from the mod directory, with a tinkerglass checkout (or a link to one) at ./tinkerglass.
cd "$(dirname "$0")/.."
set -e
CC="cc -std=c11 -Wall -Wextra -Werror -Iinclude -Igen -Ipreload -Itinkerglass/device/sdk"
python3 test/walk_notx_test.py
run() { n=$1; shift; $CC "$@" test/$n.c -o /tmp/$n -lm -lpthread -ldl; timeout 120 /tmp/$n; }
run walk_bridge_test
run walk_track_test -O2 service/walk_track.c
run walk_gate_test -no-pie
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
run avatar_code_test -O2 service/avatar_code.c service/ar8030_ldpc.c
AVATAR="service/avatar_rx.c service/avatar_phy.c service/avatar_fft.c service/avatar_code.c"
SIM="test/avatar_sim.c service/ar8030_ldpc.c" # its encoder
python3 dsp/ceva/avatar_tables.py --check
python3 test/avatar_fft_dsp.py
run avatar_rx_test -O2 $AVATAR $SIM
run avatar_lead_test -O2 $AVATAR $SIM
run avatar_front_test -O2 service/avatar_front.c $AVATAR
python3 dsp/ceva/avatar_front.py some
python3 dsp/ceva/build_avatar_dsp.py --check some
$CC -O2 $AVATAR test/avatar_iq_file.c -o /tmp/avatar_iq_file -lm
python3 docs/avatar/check_decoder.py --candidate '/tmp/avatar_iq_file {iq}'
python3 docs/avatar/check_decoder.py --candidate '/tmp/avatar_iq_file {iq}' --snr 17 --cfo 7000 \
    qpsk_1port qpsk_2port 16qam_1port 16qam_2port 64qam_1port 64qam_2port qpsk_2port_both bpsk1_2port_both bpsk2_2port_both ref_link ref_link2 ref_bind ref_bind2 ref_video
# one block without a start signal: nothing in it tells the carrier
python3 docs/avatar/check_decoder.py --candidate '/tmp/avatar_iq_file {iq}' --snr 17 --cfo 0 ref_qpsk ref_16qam ref_64qam
python3 test/avatar_clean_test.py /tmp/avatar_iq_file
# What comes off the air, under ASan and UBSan. GCC 12's ASan dies before main() now and then when the kernel spreads addresses wide, with no report: only then again
asan() {
    n=$1; shift
    $CC -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all service/avatar_stream.c test/$n.c -o /tmp/$n
    for _ in 1 2 3 4 5 6 7 8 9 10; do
        if timeout 300 /tmp/$n "$@" >/tmp/$n.log 2>&1; then cat /tmp/$n.log; return 0; fi
        if ! head -1 /tmp/$n.log | grep -q "^AddressSanitizer:DEADLYSIGNAL" || grep -q "ERROR: \|runtime error\|ssert" /tmp/$n.log; then break; fi
    done
    tail -40 /tmp/$n.log
    return 1
}
asan avatar_stream_test test/data/testsrc-720p.h265 test/data/testsrc-1080p.h265
asan avatar_stream_fuzz 300
$CC -O2 $AVATAR service/avatar_dsp.c service/avatar_front.c service/avatar_stream.c service/avatar_receiver.c $SIM test/avatar_receiver_test.c -o /tmp/avatar_receiver_test -lm
timeout 120 /tmp/avatar_receiver_test test/data/testsrc-1080p.h265
run avatar_dsp_path_test -O2 $AVATAR service/avatar_dsp.c service/avatar_front.c service/avatar_stream.c service/avatar_receiver.c service/ar8030_ldpc.c
# DSP toolchain: assembler and simulator
bash test/lane-dsptests.sh
# The AP firmware on a model of the radio, and all that comes behind it
LINK="service/walk_record.c service/walk_feed.c service/walk_link.c service/walk_track.c service/avatar_stream.c service/avatar_receiver.c service/avatar_dsp.c service/avatar_front.c $AVATAR"
run walk_stream_test -O2 -no-pie $LINK
run walk_dsp_test -O2 -no-pie $LINK $SIM
$CC -O2 -no-pie $LINK $SIM test/walk_link_test.c -o /tmp/walk_link_test -lm -lpthread
rm -rf /tmp/walk_link && mkdir /tmp/walk_link
timeout 600 /tmp/walk_link_test test/data/testsrc-1080p.h265 /tmp/walk_link
$CC -O2 -no-pie $LINK test/walk_record_test.c -o /tmp/walk_record_test -lm -lpthread
timeout 900 python3 test/walkiq_test.py /tmp/walk_record_test /tmp/avatar_iq_file
bash test/lane-w-fuzz-wiq.sh
bash test/lane-w-fuzz-rx.sh
bash test/lane-w-fuzz-link.sh
bash test/lane-w-fuzz-hevc.sh
bash test/lane-w-tsan.sh
bash test/lane-w-leaks.sh
# A few seconds of the whole path (docs/sitl.md), in software: transmitter, air, the radio's two programs, link, receiver
sh test/sitl/build.sh /tmp/sitl
python3 test/sitl/vtx_test.py /tmp/sitl/sitl_wave
python3 test/sitl/run.py /tmp/sitl test/data/testsrc-720p.h265 --noffmpeg --file=test/sitl/short.txt
python3 test/sitl/run.py /tmp/sitl test/data/testsrc-720p.h265 --noffmpeg --file=test/sitl/short-dsp.txt
python3 test/sitl/run.py /tmp/sitl test/data/testsrc-720p.h265 --noffmpeg --file=test/sitl/short.txt --only=short-qpsk --decoder=pipe:/tmp/sitl/sitl_child
echo ALL HOST TESTS OK
