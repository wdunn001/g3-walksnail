#!/bin/sh
# video.sh OUT.h265 [IN [SECONDS]]: a video as an Avatar transmitter sends it (docs/avatar/PROTOCOL.md, 10.4): 720p, 60 a second, 12 slices, one reference, parameter
# sets with each key picture. Each picture carries its MD5 in a suffix SEI message, by which ffmpeg checks what it decodes. Without IN: a moving test picture.
# SPDX-License-Identifier: AGPL-3.0-or-later
set -e
OUT=$1; IN=$2; T=${3:-6}
X="log-level=error:slices=12:bframes=0:ref=1:keyint=60:min-keyint=60:scenecut=0:open-gop=0:repeat-headers=1:hash=1:info=0:aud=0:rc-lookahead=0:pools=4"
V="scale=1280:720:force_original_aspect_ratio=increase,crop=1280:720,setsar=1,fps=60"
if [ -n "$IN" ]; then set -- -i "$IN" -t "$T" -an -vf "$V"; else set -- -f lavfi -i "testsrc2=size=1280x720:rate=60" -t "$T"; fi
ffmpeg -v error -y "$@" -pix_fmt yuv420p -c:v libx265 -preset superfast -tune zerolatency -b:v "${RATE:-3000}k" -maxrate "${RATE:-3000}k" -bufsize "$((${RATE:-3000} / 10))k" -x265-params "$X" -f hevc "$OUT"
