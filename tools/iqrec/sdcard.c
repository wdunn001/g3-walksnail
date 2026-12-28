/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "sdcard.h"
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

static int sd_default_mounted(const char *card)
{
    struct stat a, b;
    char up[220];
    snprintf(up, sizeof up, "%s/..", card);
    return stat(card, &a) == 0 && stat(up, &b) == 0 && a.st_dev != b.st_dev;
}

int (*iqrec_sd_mounted)(const char *mount) = sd_default_mounted;

int iqrec_sd_on_usb(void)
{
    char b[8] = "";
    const int fd = open(IQREC_USB_LUN, O_RDONLY | O_CLOEXEC);
    if (fd < 0)
        return 0;
    const ssize_t n = read(fd, b, sizeof b - 1);
    close(fd);
    return n > 0 && b[0] != '\n';
}

int iqrec_sd_present(void) { return iqrec_sd_mounted(IQREC_CARD_MOUNT); }

int iqrec_sd_wait(const int *want, int any_disk, const char *who)
{
    if (any_disk || iqrec_sd_mounted(IQREC_CARD_MOUNT))
        return 1;
    fprintf(stderr, "fpvos iqrec: %s: no SD card yet, waiting up to %.0f s%s\n", who,
            IQREC_CARD_WAIT_MS / 1000.0, iqrec_sd_on_usb() ? " (lent to USB host)" : "");
    for (unsigned waited = 0; waited < IQREC_CARD_WAIT_MS; waited += IQREC_CARD_LOOK_MS) {
        usleep(IQREC_CARD_LOOK_MS * 1000u);
        if (!__atomic_load_n(want, __ATOMIC_ACQUIRE))
            return -1;
        if (iqrec_sd_mounted(IQREC_CARD_MOUNT)) {
            fprintf(stderr, "fpvos iqrec: %s: SD card after %.2f s\n", who,
                    (waited + IQREC_CARD_LOOK_MS) / 1000.0);
            return 1;
        }
    }
    return 0;
}