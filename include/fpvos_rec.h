/*
 * fpvos_rec.h — recording by itself: is the aircraft armed, and what the goggles' recorder is to do about it.
 *
 * As DJI's UI does it for an O4 aircraft (FlyCtrlManager::fcMotorStateChanged, CameraManager::onLinkCameraCallback, fw
 * 01.00.1600), with its own setting for it: motors on starts a recording unless one runs, motors off ends it, also one started by
 * hand, and so does the loss of the link. The next link with the motors on starts a new one.
 *
 * Pure logic with no I/O or clock, for the host test.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_REC_H
#define FPVOS_REC_H

#include <stdint.h>

/* also on the wire to the preload; it takes silence for FPVOS_ARMED_LOST */
enum { FPVOS_ARMED_LOST = -1, FPVOS_ARMED_NO = 0, FPVOS_ARMED_YES = 1, FPVOS_ARMED_UNTOLD = 2 };
#define FPVOS_ARMED_QUIET_MS  6000      /* the receiver itself gives up after 5 s */
#define FPVOS_ARMED_SETTLE_US 1000000u  /* the setting comes in another report than the power: that one may still be the old one */

/* walksnail_view: the air unit does not say it, but it leaves low power when its flight controller is armed, if it is set to
 * (upstream's air unit report). `since`: when that setting was first seen, 0 at first. */
static inline int fpvos_armed(uint64_t *since, int low_power, int low_setting, uint64_t now) {
    if (low_setting != 1) *since = 0;
    else if (!*since) *since = now;
    if (!*since || now - *since < FPVOS_ARMED_SETTLE_US || low_power < 0) return FPVOS_ARMED_UNTOLD;
    return low_power ? FPVOS_ARMED_NO : FPVOS_ARMED_YES;
}

/* The preload: `was` and then `is`, FPVOS_ARMED_*. Returns 1: start, 0: stop, -1: nothing. `set`: DJI's setting is on. */
static inline int fpvos_rec_change(int was, int is, int set) {
    if (is == was) return -1;
    if (is == FPVOS_ARMED_YES) return set ? 1 : -1;
    if (is == FPVOS_ARMED_NO) return was == FPVOS_ARMED_YES && set ? 0 : -1;
    return is == FPVOS_ARMED_LOST ? 0 : -1;
}

#endif
