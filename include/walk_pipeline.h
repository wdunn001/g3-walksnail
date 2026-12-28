/*
 * walk_pipeline.h — a receiver's output to the goggles' video plane and OSD overlay.
 *
 * The decoder is opened by the first keyframe whose size is one the video plane takes (1280x720 or 1920x1080).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef WALK_PIPELINE_H
#define WALK_PIPELINE_H

#include <stdint.h>

#include "fpvos_osd_link.h"
#include "video_out.h"
#include "walk_receiver.h"

typedef struct {
    fpvos_video_out *video;
    fpvos_osd_link  *osd;        /* NULL: none */
    uint64_t       (*now_us)(void);
    uint32_t         frame_us;   /* 0: live, else one picture each frame_us (a file) */
    unsigned         width, height;
    uint64_t         next_pts;
    uint32_t         submitted, dropped;
    int              failed;     /* the video plane could not be opened */
    walk_telemetry   last;
} walk_pipeline;

void walk_pipeline_init(walk_pipeline *p, fpvos_osd_link *osd, uint32_t frame_us, uint64_t (*now_us)(void));
walk_sink walk_pipeline_sink(walk_pipeline *p);
void walk_pipeline_close(walk_pipeline *p);

#endif /* WALK_PIPELINE_H */
