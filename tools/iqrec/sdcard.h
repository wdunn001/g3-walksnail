/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* SD card presence helpers — derived from OpenOFDM view/cells_rec.c; see ATTRIBUTION.md */
#ifndef FPVOS_IQREC_SDCARD_H
#define FPVOS_IQREC_SDCARD_H

#define IQREC_CARD_MOUNT   "/mnt/media_rw/sdcard0"
#define IQREC_CARD_WAIT_MS 5000u
#define IQREC_CARD_LOOK_MS 250u
/* Configfs USB mass-storage LUN hint (may be absent on device) */
#define IQREC_USB_LUN      "/sys/class/android_usb/android0/f_mass_storage/lun/file"

/* Host tests may replace before recording */
extern int (*iqrec_sd_mounted)(const char *mount);

int  iqrec_sd_wait(const int *want, int any_disk, const char *who);
int  iqrec_sd_present(void);
int  iqrec_sd_on_usb(void);

#endif