/*
 * s2_loader.c — Volatile Sparrow2 (C5) bootloader/LK staging and stock recovery. Upstream's, without the CP
 * image, the transmit power table and every bridge command but reading, tuning and receiving samples.
 *
 * Bootloader USB handshake & LK console staging adapted from tinkerglass
 * mods/analog/view/load.c (AGPL-3.0-or-later) / OpenDJI (MIT).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _DEFAULT_SOURCE
#include "s2_loader.h"
#include "avatar_dsp_stage.h"
#include "walk_bridge.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#ifdef __linux__
#include <linux/usbdevice_fs.h>
#include <sys/ioctl.h>
#endif

#ifdef __ANDROID__
#include <sys/system_properties.h>
#include "fpvos_l1c_lite.h"
#include "tg_contract.h"
#include "tg_walksnail_contract.h"
_Static_assert((uint32_t)TG_S2DSP_L1C_LITE_MAGIC == FPVOS_L1C_MAGIC, "l1c_lite_magic mismatch");
_Static_assert((uint32_t)TG_S2DSP_L1C_DTCM_GLOBAL == FPVOS_L1C_MBOX_GLOBAL, "l1c_dtcm_global mismatch");

static uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

#define AGENT_PROP "dji.sdrs_agent_service"
#define AGENT_SVC  "init.svc.dji_sdrs_agent"
#define AGENT_MS   3000

#define FW_DIR     TG_PATH_RADIO_FIRMWARE "/"
#define SET_DIR    TG_PATH_RADIO_FIRMWARE_SET "/"
#define CALI_DIR   TG_PATH_RADIO_CALIBRATION "/"

#define S2_L1C_MAX         65536u
#define S2_DOWNLOAD_BUF    0x61128000u

/* What DJI's bootloader and our two M7 images need of DJI's; not its l1c, cp, dsp and ap images. */
static const struct { const char *part, *file; } k_stage[] = {
    { "modem-pub_key",         FW_DIR  "bootarea.img" },
    { "modem-sparrow-scp",     SET_DIR "scp.img" },
    { "modem-sparrow-info",    SET_DIR "share_info.bin" },
    { "modem-sparrow-amt",     CALI_DIR "amt.bin" },
    { "modem-sparrow-rfnvram", CALI_DIR "rf_nvram.bin" },
    { "modem-sparrow-ipc",     SET_DIR "ipc.bin" },
};

static uint64_t mono_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

static int s2_fail(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    fprintf(stderr, "s2_loader: ");
    vfprintf(stderr, fmt, ap);
    fputc('\n', stderr);
    va_end(ap);
    return -1;
}

/* The one USB device with these ids. With two of them there is no telling which is the radio: none is taken. */
static int usb_find(int vid, int pid, char path[64]) {
    DIR *d = opendir(TG_PATH_USB_SYSFS);
    int found = 0;
    path[0] = 0;
    if (!d) return 0;
    struct dirent *e;
    while ((e = readdir(d))) {
        if (e->d_name[0] == '.' || strchr(e->d_name, ':')) continue;
        static const char *const k_files[4] = { "idVendor", "idProduct", "busnum", "devnum" };
        long vals[4] = { -1, -1, -1, -1 };
        for (int i = 0; i < 4; i++) {
            char p[300], b[24] = "";
            snprintf(p, sizeof p, TG_PATH_USB_SYSFS "/%s/%s", e->d_name, k_files[i]);
            int fd = open(p, O_RDONLY | O_CLOEXEC);
            ssize_t n = (fd >= 0) ? read(fd, b, sizeof b - 1) : -1;
            if (fd >= 0) close(fd);
            if (n > 0) vals[i] = strtol(b, NULL, i < 2 ? 16 : 10);
        }
        if (vals[0] == vid && vals[1] == pid && found++ == 0) {
            snprintf(path, 64, TG_PATH_USB_NODES "/%03ld/%03ld", vals[2], vals[3]);
        }
    }
    closedir(d);
    if (found > 1) {
        fprintf(stderr, "s2_loader: %d USB devices are %04x:%04x, none taken\n", found, (unsigned)vid, (unsigned)pid);
        path[0] = 0;
    }
    return path[0] != 0;
}

static int usb_wait(int vid, int pid, int ms, const volatile int *stop) {
    uint64_t end = mono_us() + (uint64_t)ms * 1000u;
    do {
        char path[64];
        if (usb_find(vid, pid, path)) {
            int fd = open(path, O_RDWR | O_CLOEXEC);
            unsigned iface = 0;
            if (fd >= 0 && (pid == 0x1020 || ioctl(fd, USBDEVFS_CLAIMINTERFACE, &iface) == 0)) return fd;
            if (fd >= 0) close(fd);
        }
        usleep(50000);
    } while (mono_us() < end && (!stop || !*stop));
    return -1;
}

static int usb_bulk(int fd, int ep, const void *data, unsigned len, unsigned ms) {
    struct usbdevfs_bulktransfer b = { .ep = (unsigned)ep, .len = len, .timeout = ms, .data = (void *)data };
    return ioctl(fd, USBDEVFS_BULK, &b);
}

static uint8_t *slurp_file(const char *path, size_t max, size_t *out_len) {
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return NULL;
    uint8_t *buf = calloc(1, max + 4u);
    size_t got = 0;
    ssize_t n = 0;
    while (buf && got <= max && (n = read(fd, buf + got, max + 1u - got)) > 0) got += (size_t)n;
    close(fd);
    if (buf && n >= 0 && got > 0 && got <= max) {
        *out_len = got;
        return buf;
    }
    free(buf);
    return NULL;
}

static int send_bootloader(int fd) {
    size_t n = 0;
    uint8_t *b = slurp_file(FW_DIR "bootarea.img", 0x38000u, &n);
    if (!b) return s2_fail("cannot read bootarea.img");

    uint32_t sum = 0;
    for (size_t i = 0; i + 3u < n; i += 4u) sum += rd_le32(b + i);
    uint32_t hello = 0x7c2a5260u;
    uint32_t hdr[4] = { 0x7c2a5242u, (uint32_t)n, sum, 0x7c2a5242u + (uint32_t)n + sum };
    uint8_t r[512];
    int ok = usb_bulk(fd, 0x01, &hello, 4, 2000) == 4 && usb_bulk(fd, 0x81, r, sizeof r, 3000) > 0 && r[0] == 'D' &&
             usb_bulk(fd, 0x01, hdr, 16, 3000) == 16 && usb_bulk(fd, 0x81, r, sizeof r, 3000) > 0 && r[0] == 'J' &&
             usb_bulk(fd, 0x01, b, (unsigned)n, 8000) == (int)n && usb_bulk(fd, 0x81, r, sizeof r, 5000) > 0 && r[0] == 'I';
    free(b);
    return ok ? 0 : s2_fail("Sparrow2 ROM rejected bootloader");
}

static int fb_expect(int fd, const char *want, unsigned ms) {
    char r[513];
    for (int i = 0; i < 64; i++) {
        int n = usb_bulk(fd, 0x81, r, sizeof r - 1u, ms);
        if (n < 4) return -1;
        r[n] = 0;
        if (!strncmp(r, want, 4)) return 0;
        if (strncmp(r, "INFO", 4)) return s2_fail("fastboot: %.60s", r);
    }
    return -1;
}

static int fb_send(int fd, const char *part, const uint8_t *b, size_t n) {
    char cmd[80];
    snprintf(cmd, sizeof cmd, "download:%08x", (unsigned)n);
    if (usb_bulk(fd, 0x01, cmd, (unsigned)strlen(cmd), 3000) < 0 || fb_expect(fd, "DATA", 5000) < 0) return -1;
    for (size_t off = 0; off < n;) {
        unsigned chunk = (n - off > 16384u) ? 16384u : (unsigned)(n - off);
        int k = usb_bulk(fd, 0x01, b + off, chunk, 10000);
        if (k <= 0) return -1;
        off += (size_t)k;
    }
    if (fb_expect(fd, "OKAY", 10000) < 0) return -1;
    if (!part) return 0;
    snprintf(cmd, sizeof cmd, "flash:%s", part);
    return (usb_bulk(fd, 0x01, cmd, (unsigned)strlen(cmd), 3000) < 0) ? -1 : fb_expect(fd, "OKAY", 15000);
}

static int fb_file(int fd, const char *part, const char *path) {
    size_t n = 0;
    uint8_t *b = slurp_file(path, 0xfffffu, &n);
    if (!b) return s2_fail("cannot read %s", path);
    int r = fb_send(fd, part, b, n);
    free(b);
    return r < 0 ? s2_fail("fastboot flash:%s failed", part) : 0;
}

static int lk_open(void) {
    int fd = open(TG_PATH_RADIO_CONSOLE, O_RDWR | O_NOCTTY | O_CLOEXEC | O_NONBLOCK);
    struct termios t;
    if (fd < 0 || tcgetattr(fd, &t) < 0) {
        if (fd >= 0) close(fd);
        return s2_fail("open %s: %s", TG_PATH_RADIO_CONSOLE, strerror(errno));
    }
    cfmakeraw(&t);
    cfsetspeed(&t, B921600);
    t.c_cflag |= CLOCAL | CREAD;
    tcsetattr(fd, TCSANOW, &t);
    return fd;
}

static int lk_read_prompt(int fd, char *out, size_t max, int ms) {
    uint64_t end = mono_us() + (uint64_t)ms * 1000u;
    size_t n = 0;
    while (mono_us() < end) {
        struct pollfd p = { .fd = fd, .events = POLLIN };
        if (poll(&p, 1, 20) <= 0) {
            if (n >= 2 && !memcmp(out + n - 2, "] ", 2)) return 1;
            continue;
        }
        ssize_t k = read(fd, out + n, max - 1u - n);
        if (k > 0) n += (size_t)k;
        if (n > max - 256u) {
            memmove(out, out + n - 256u, 256u);
            n = 256u;
        }
        out[n] = 0;
    }
    return 0;
}

static int lk_cmd(int fd, char *out, size_t max, const char *fmt, ...) {
    char buf[96];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf - 1u, fmt, ap);
    va_end(ap);
    buf[n++] = '\r';
    tcflush(fd, TCIFLUSH);
    out[0] = 0;
    if (write(fd, buf, (size_t)n) != n) return -1;
    return lk_read_prompt(fd, out, max, 600) ? 0 : s2_fail("LK timeout (%.*s)", n - 1, buf);
}

static int lk_read_word(int fd, uint32_t addr, uint32_t *val) {
    char out[1024], tag[16];
    if (lk_cmd(fd, out, sizeof out, "dw 0x%x 4", addr) < 0) return -1;
    snprintf(tag, sizeof tag, "0x%08x:", addr);
    for (char *q = out; *q; q++) if (*q >= 'A' && *q <= 'F') *q = (char)(*q + 32);
    char *p = strstr(out, tag);
    if (!p) return -1;
    *val = (uint32_t)strtoul(p + strlen(tag), NULL, 16);
    return 0;
}

static int lk_read_3words(int fd, uint32_t addr, uint32_t *w0, uint32_t *w1, uint32_t *w2) {
    char out[1024], tag[16];
    if (lk_cmd(fd, out, sizeof out, "dw 0x%x 12", addr) < 0) return -1;
    snprintf(tag, sizeof tag, "0x%08x:", addr);
    for (char *q = out; *q; q++) if (*q >= 'A' && *q <= 'F') *q = (char)(*q + 32);
    char *p = strstr(out, tag);
    if (!p) return -1;
    char *cur = p + strlen(tag), *end = NULL;
    *w0 = (uint32_t)strtoul(cur, &end, 16);
    if (!end || end == cur) return -1;
    cur = end;
    *w1 = (uint32_t)strtoul(cur, &end, 16);
    if (!end || end == cur) return -1;
    cur = end;
    *w2 = (uint32_t)strtoul(cur, &end, 16);
    if (!end || end == cur) return -1;
    return 0;
}
static int lk_write_word(int fd, uint32_t addr, uint32_t val) {
    char out[512];
    return lk_cmd(fd, out, sizeof out, "mw 0x%x 0x%08x", addr, val);
}

static int set_agent(int on, int ms) {
    char v[PROP_VALUE_MAX];
    if (__system_property_set(AGENT_PROP, on ? "1" : "0") != 0)
        return s2_fail("cannot %s dji_sdrs_agent", on ? "start" : "stop");
    for (int t = 0;; t += 50) {
        if (__system_property_get(AGENT_SVC, v) > 0 && !strcmp(v, on ? "running" : "stopped")) return 0;
        if (t >= ms) return -1;
        usleep(50000);
    }
}

static void ensure_power(const char *pin) {
    int fd = open(pin, O_RDWR | O_CLOEXEC);
    if (fd < 0) return;
    char v = '1';
    if (pread(fd, &v, 1, 0) == 1 && v == '0') (void)pwrite(fd, "1", 1, 0);
    close(fd);
}

static int reset_radio(int wait_ms) {
    int fd = open(TG_PATH_RADIO_RESET, O_WRONLY | O_CLOEXEC);
    if (fd < 0) return s2_fail("open %s: %s", TG_PATH_RADIO_RESET, strerror(errno));
    int ok = write(fd, "0", 1) == 1;
    ensure_power(TG_PATH_RADIO_POWER_1);
    ensure_power(TG_PATH_RADIO_POWER_2);
    usleep(20000);
    ok &= write(fd, "1", 1) == 1;
    close(fd);
    char path[64];
    for (int i = 0; i < wait_ms / 20 &&
         (usb_find(0x2ca3, 0x1020, path) || usb_find((int)TG_S2DSP_USB_VID, (int)TG_S2DSP_USB_PID, path));
         i++) {
        usleep(20000);
    }
    return ok ? 0 : -1;
}

int s2_radio_stock(int wait) {
    (void)set_agent(0, wait ? AGENT_MS : 500);
    if (reset_radio(wait ? 2000 : 300) < 0) return -1;
    if (set_agent(1, wait ? AGENT_MS : 500) < 0) return -1;
    if (!wait) return 0;
    int fd = usb_wait(0x2ca3, 0x1020, 20000, NULL);
    if (fd < 0) return s2_fail("stock radio did not re-enumerate");
    close(fd);
    return 0;
}

/* The DSP's program and tables in shared memory. The AP firmware looks at their sums before it uses them */
static int stage_dsp(int fd, int tty, const s2_load_plan *plan) {
    const uint8_t *const from[AVATAR_STAGE_PARTS] = { plan->dsp_boot, plan->dsp_image, plan->dsp_tables };
    avatar_dsp_stage s = { .magic = AVATAR_STAGE_MAGIC };
    char out[1024];
    for (int part = 0; part <= AVATAR_STAGE_PARTS; part++) {
        const int last = part == AVATAR_STAGE_PARTS;
        const uint8_t *p = last ? (const uint8_t *)&s : from[part];
        const uint32_t n = last ? (uint32_t)sizeof s : avatar_stage_bytes(part), to = last ? AVATAR_STAGE_AT : avatar_stage_at(part);
        if (last) s.check = avatar_stage_sum(0u, (const uint32_t *)&s, 15u);
        else s.bytes[part] = n;
        for (uint32_t at = 0u; at < n; at += 65536u) {
            const uint32_t piece = n - at < 65536u ? n - at : 65536u;
            for (uint32_t k = 0u; k < piece && !last; k += 4u) {
                const uint32_t v = rd_le32(p + at + k);
                s.sum[part] = avatar_stage_sum(s.sum[part], &v, 1u);
            }
            if (fb_send(fd, NULL, p + at, piece) < 0 || lk_cmd(tty, out, sizeof out, "mc 0x%x 0x%x 0x%x", S2_DOWNLOAD_BUF, to + at, piece) < 0) return -1;
        }
    }
    return 0;
}

int s2_radio_load_volatile(const s2_load_plan *plan, const volatile int *stop) {
    if (!plan || !plan->ap || plan->ap_len < 256u || plan->ap_len > (size_t)TG_S2DSP_AP_STANDALONE_MAX ||
        !plan->l1c || plan->l1c_len < 256u || plan->l1c_len > S2_L1C_MAX) {
        return s2_fail("firmware image size invalid");
    }
    if (set_agent(0, AGENT_MS) < 0) return -1;
    if (reset_radio(2000) < 0) return -1;

    int fd = usb_wait(0x2ca3, 0x0040, 8000, stop);
    if (fd < 0) return s2_fail("Sparrow2 ROM did not enumerate");
    int r = send_bootloader(fd);
    close(fd);
    if (r < 0) return -1;

    fd = usb_wait(0x18d1, 0xd00d, 8000, stop);
    if (fd < 0) return s2_fail("Sparrow2 LK fastboot did not enumerate");

    int tty = lk_open();
    char out[1024];
    r = -1;
    if (tty < 0) goto done;

    for (int i = 0; i < 8 && r < 0; i++) {
        if (write(tty, "\r", 1) != 1) break;
        r = lk_read_prompt(tty, out, sizeof out, 300) ? 0 : -1;
    }
    if (r < 0) { s2_fail("no LK console prompt"); goto done; }
    r = -1;

    for (size_t i = 0; i < sizeof k_stage / sizeof *k_stage; i++) {
        if ((stop && *stop) || fb_file(fd, k_stage[i].part, k_stage[i].file) < 0) goto done;
    }
    /* Zero the shared L1C control SHARERAM blocks (0x733f8100..0x733f86ff). */
    uint8_t zeros[1536];
    memset(zeros, 0, sizeof zeros);
    uint32_t l1c_ctrl = (uint32_t)TG_S2DSP_L1C_CTRL_BASE;
    uint32_t l1c_itcm = (uint32_t)TG_S2DSP_L1C_ITCM_GLOBAL;
    uint32_t l1c_dtcm = (uint32_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    size_t slen = (plan->l1c_len + 0xfffu) & ~(size_t)0xfffu;
    uint32_t vec0 = rd_le32(plan->l1c), vec1 = rd_le32(plan->l1c + 4u);
    uint32_t rb0 = 0u, rb1 = 0u;
    if (fb_send(fd, NULL, zeros, sizeof zeros) < 0 ||
        lk_cmd(tty, out, sizeof out, "mc 0x%x 0x%x 0x%x", S2_DOWNLOAD_BUF, l1c_ctrl, (unsigned)sizeof zeros) < 0 ||
        fb_send(fd, NULL, plan->l1c, plan->l1c_len) < 0 ||
        lk_cmd(tty, out, sizeof out, "mc 0x%x 0x%x 0x%x", S2_DOWNLOAD_BUF, l1c_itcm, (unsigned)slen) < 0 ||
        lk_read_word(tty, l1c_itcm, &rb0) < 0 || rb0 != vec0 ||
        lk_read_word(tty, l1c_itcm + 4u, &rb1) < 0 || rb1 != vec1) {
        s2_fail("standalone L1C staging/verify failed at 0x%08x", l1c_itcm);
        goto done;
    }
    /* Kick standalone L1C out of reset (exact LK tbb[7] sequence). */
    uint32_t rv = 0u;
    if (lk_write_word(tty, (uint32_t)TG_S2DSP_L1C_SYS_GATE1, 0u) < 0 ||
        lk_read_word(tty, (uint32_t)TG_S2DSP_L1C_RST_STAT, &rv) < 0 ||
        lk_write_word(tty, (uint32_t)TG_S2DSP_L1C_RST_CLR, (~rv) | (1u << 4)) < 0 ||
        lk_read_word(tty, (uint32_t)TG_S2DSP_L1C_RST_STAT, &rv) < 0 ||
        lk_write_word(tty, (uint32_t)TG_S2DSP_L1C_RST_SET, rv | (1u << 4)) < 0 ||
        lk_write_word(tty, (uint32_t)TG_S2DSP_L1C_SYS_GATE0, 0u) < 0) {
        s2_fail("standalone L1C reset kickoff failed");
        goto done;
    }
    /* Confirm standalone L1C mailbox magic, version, and advancing heartbeat via single aligned dw. */
    uint32_t magic = 0u, ver = 0u, hb0 = 0u, hb1 = 0u;
    int alive = 0;
    for (int i = 0; i < 20 && (!stop || !*stop); i++) {
        usleep(50000);
        uint32_t m = 0u, v = 0u, h = 0u;
        if (lk_read_3words(tty, l1c_dtcm, &m, &v, &h) == 0) {
            magic = m; ver = v; hb1 = h;
            if (m == (uint32_t)TG_S2DSP_L1C_LITE_MAGIC && v == 1u) {
                if (hb0 == 0u) hb0 = h;
                else if (h != hb0) { alive = 1; break; }
            }
        }
    }
    if (!alive) {
        uint32_t state = 0u, afe = 0u, cfsr = 0u, hfsr = 0u;
        char dump[1024];
        if (lk_cmd(tty, dump, sizeof dump, "dw 0x%x 32", l1c_dtcm) == 0) {
            fprintf(stderr, "s2_loader: standalone L1C mbox dump:\n%s\n", dump);
        }
        (void)lk_read_word(tty, l1c_dtcm + 0x0cu, &state);
        (void)lk_read_word(tty, l1c_dtcm + 0x2cu, &afe);
        (void)lk_read_word(tty, l1c_dtcm + 0x94u, &cfsr);
        (void)lk_read_word(tty, l1c_dtcm + 0x98u, &hfsr);
        s2_fail("standalone L1C did not publish advancing heartbeat (magic=0x%08x ver=%u hb=%u state=%u afe=%u cfsr=0x%08x hfsr=0x%08x)",
                magic, ver, hb1, state, afe, cfsr, hfsr);
        goto done;
    }
    uint32_t afe_ok = 0u;
    (void)lk_read_word(tty, l1c_dtcm + 0x2cu, &afe_ok);
    fprintf(stderr, "s2_loader: standalone L1C alive (%zu B -> 0x%08x, ver=%u hb=%u->%u afe=%u)\n",
            plan->l1c_len, l1c_itcm, ver, hb0, hb1, afe_ok);

    if (plan->dsp_boot && stage_dsp(fd, tty, plan) < 0) fprintf(stderr, "s2_loader: the DSP's program is not all there: samples only\n");

    size_t alen = (plan->ap_len + 0xfffu) & ~(size_t)0xfffu;
    uint32_t ap_base = (uint32_t)TG_S2DSP_AP_STANDALONE_BASE;
    uint32_t avec0 = rd_le32(plan->ap + 0u), avec1 = rd_le32(plan->ap + 4u);
    uint32_t arb0 = 0u, arb1 = 0u;
    if (fb_send(fd, NULL, plan->ap, plan->ap_len) < 0 ||
        lk_cmd(tty, out, sizeof out, "mc 0x%x 0x%x 0x%x", S2_DOWNLOAD_BUF, ap_base, (unsigned)alen) < 0 ||
        lk_read_word(tty, ap_base, &arb0) < 0 || arb0 != avec0 ||
        lk_read_word(tty, ap_base + 4u, &arb1) < 0 || arb1 != avec1) {
        s2_fail("standalone AP staging/verify failed at 0x%08x (got 0x%08x/0x%08x, want 0x%08x/0x%08x)",
                ap_base, arb0, arb1, avec0, avec1);
        goto done;
    }
    fprintf(stderr, "s2_loader: staged standalone DWC3 AP at 0x%08x (%zu B, sp=0x%08x pc=0x%08x, standalone L1C)\n",
            ap_base, plan->ap_len, avec0, avec1);
    /* As LK leaves for the AP: SysTick off, sysctrl flags, chain 0x400 */
    if (lk_write_word(tty, 0xe000e010u, 0x00000004u) < 0 ||
        lk_write_word(tty, 0x48040024u, 0x00736867u) < 0 ||
        lk_write_word(tty, 0x48040028u, 0x00000001u) < 0) {
        goto done;
    }
    fprintf(stderr, "s2_loader: chaining standalone DWC3 AP at 0x400 (standalone L1C)...\n");
    tcflush(tty, TCIFLUSH);
    if (write(tty, "chain 0x400\r", 12) == 12) r = 0;

done:
    if (tty >= 0) close(tty);
    close(fd);
    if (r < 0) return -1;

    int live = usb_wait((int)TG_S2DSP_USB_VID, (int)TG_S2DSP_USB_PID, 8000, stop);
    if (live < 0) return s2_fail("Sparrow2 standalone DWC3 USB3 (1209:5332) did not enumerate after volatile load");
    close(live);
    fprintf(stderr, "s2_loader: standalone Sparrow2 DWC3 USB 3.0 (%04x:%04x) ready\n",
            (unsigned)TG_S2DSP_USB_VID, (unsigned)TG_S2DSP_USB_PID);
    return 0;
}

struct __attribute__((packed)) fpvs_req { uint32_t magic, cmd, a0, a1; };
struct __attribute__((packed)) fpvs_rsp { uint32_t magic, cmd, status, len; };

/* Our AP firmware: interface 0, EP 0x01/0x81 */
static int bridge_open(void) {
    char path[64];
    if (!usb_find((int)TG_S2DSP_USB_VID, (int)TG_S2DSP_USB_PID, path)) return -1;
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) return -1;
    unsigned iface = 0u;
    if (ioctl(fd, USBDEVFS_CLAIMINTERFACE, &iface) < 0) {
        close(fd);
        return -1;
    }
    return fd;
}

/* One command of walk_bridge.h and its answer. All of them can be sent again, so a failed one is, until timeout_ms. */
static int bridge_xfer(uint32_t cmd, uint32_t a0, uint32_t a1, void *out, size_t cap, uint32_t *out_len, uint32_t *out_status,
                       int timeout_ms) {
    static int stale; /* an answer nobody read may still be on its way */
    if (!walk_cmd_allowed(cmd)) return -1;
    const uint64_t deadline = mono_us() + (uint64_t)timeout_ms * 1000u;
    do {
        const int fd = bridge_open();
        if (fd >= 0) {
            struct fpvs_req req = { FPVS_MAGIC, cmd, a0, a1 };
            struct fpvs_rsp rsp;
            memset(&rsp, 0, sizeof rsp);
            if (stale) {
                static uint8_t junk[16384];
                while (usb_bulk(fd, (int)TG_S2DSP_USB_EP_IN, junk, (unsigned)sizeof junk, 20) >= 0 && mono_us() < deadline) { }
                stale = 0;
            }
            int ok = usb_bulk(fd, (int)TG_S2DSP_USB_EP_OUT, &req, (unsigned)sizeof req, 1500) == (int)sizeof req;
            if (ok) {
                int rn = 0;
                for (int z = 0; z < 4; z++) {
                    rn = usb_bulk(fd, (int)TG_S2DSP_USB_EP_IN, &rsp, (unsigned)sizeof rsp, 4000);
                    if (rn != 0) break; /* skip trailing 0-byte ZLP after 512B-aligned IN transfers */
                }
                ok = rn == (int)sizeof rsp && rsp.magic == FPVS_MAGIC && rsp.cmd == cmd && rsp.len <= cap;
            }
            size_t got = 0u;
            for (int zlps = 0; ok && got < rsp.len;) {
                const unsigned chunk = (rsp.len - got > 16384u) ? 16384u : (unsigned)(rsp.len - got);
                const int k = usb_bulk(fd, (int)TG_S2DSP_USB_EP_IN, (uint8_t *)out + got, chunk, 4000);
                if (k == 0 && ++zlps <= 8) continue;
                if (k <= 0) ok = 0;
                else got += (size_t)k;
            }
            close(fd);
            if (ok) {
                if (out_len) *out_len = rsp.len;
                if (out_status) *out_status = rsp.status;
                return rsp.status == 0u || out_status ? 0 : -1;
            }
            fprintf(stderr, "s2_loader: command %u a0=0x%x failed (answer magic=0x%x cmd=%u status=0x%x len=%u)\n",
                    cmd, a0, rsp.magic, rsp.cmd, rsp.status, rsp.len);
            stale = 1;
        }
        usleep(100000);
    } while (mono_us() < deadline);
    return -1;
}

int s2_bridge_read_shm(uint32_t addr, void *out, size_t len, int timeout_ms) {
    if (!out || len > WALK_READ_MAX || !walk_read_allowed(addr, (uint32_t)len)) return -1;
    uint32_t got = 0;
    return (bridge_xfer(FPVS_CMD_RDSHM, addr, (uint32_t)len, out, len, &got, NULL, timeout_ms) == 0 && got == len) ? 0 : -1;
}

static int bridge_tune(uint32_t freq, uint32_t bw_code, s2_rx_stats *out, int timeout_ms) {
    uint32_t w[11] = { 0 };
    uint32_t got = 0, st = 0;
    if (bridge_xfer(FPVS_CMD_TUNE_5G, freq, bw_code, w, sizeof w, &got, &st, timeout_ms) < 0) return -1;
    if (out && got == sizeof w) {
        out->cur_nf = w[0];
        out->meta = w[1];
        for (int i = 0; i < 4; i++) {
            out->rx_power[i] = w[2 + i];
            out->rx_ticks[i] = w[6 + i];
        }
        out->search_br = w[10];
    }
    if (st != 0u || got != sizeof w) {
        fprintf(stderr, "s2_loader: tune to %u failed: status=0x%08x got=%u cur_nf=0x%08x ms=%u\n", freq, st, got, w[0], w[1]);
        return -1;
    }
    return 0;
}

int s2_bridge_tune_5g(uint32_t freq_mhz, uint32_t bw_code, s2_rx_stats *out, int timeout_ms) {
    if (freq_mhz < 5130u || freq_mhz > 5969u) return -1;
    return bridge_tune(freq_mhz - 3186u, bw_code, out, timeout_ms);
}

int s2_bridge_tune_khz(uint32_t khz, uint32_t bw_code, s2_rx_stats *out, int timeout_ms) {
    if (khz < FPVOS_L1C_BAND4_LO_MIN_KHZ || khz > FPVOS_L1C_BAND4_LO_MAX_KHZ) return -1;
    return bridge_tune(khz, bw_code, out, timeout_ms);
}

/* ---- samples: usbfs keeps PORT_URBS reads of 32 KiB waiting, which is 15 ms of the fastest format ---- */

#define PORT_URBS   64
#define PORT_BYTES  32768

struct port {
    int fd, inflight, dead;
    struct usbdevfs_urb urb[PORT_URBS], *given;
    uint8_t *mem;
};

static int port_ask(struct port *p, struct usbdevfs_urb *u) {
    u->status = 0;
    u->actual_length = 0;
    if (ioctl(p->fd, USBDEVFS_SUBMITURB, u) < 0) {
        p->dead = 1;
        return -1;
    }
    p->inflight++;
    return 0;
}

static int port_read(void *ctx, const uint8_t **data, int ms) {
    struct port *p = ctx;
    if (p->given) {
        struct usbdevfs_urb *u = p->given;
        p->given = NULL;
        (void)port_ask(p, u);
    }
    const uint64_t end = mono_us() + (uint64_t)ms * 1000u;
    while (!p->dead) {
        struct usbdevfs_urb *u = NULL;
        if (ioctl(p->fd, USBDEVFS_REAPURBNDELAY, &u) == 0) {
            p->inflight--;
            if (u->status != 0) break;
            if (u->actual_length == 0) {
                (void)port_ask(p, u);
                continue;
            }
            p->given = u;
            *data = u->buffer;
            return u->actual_length;
        }
        if (errno != EAGAIN && errno != EINTR) break;
        const uint64_t now = mono_us();
        if (now >= end) return 0;
        struct pollfd w = { .fd = p->fd, .events = POLLOUT }; /* usbfs: a read has ended */
        if (poll(&w, 1, (int)((end - now) / 1000u) + 1) < 0 && errno != EINTR) break;
        if (w.revents & (POLLERR | POLLNVAL)) break;
    }
    p->dead = 1;
    return -1;
}

static int port_write(void *ctx, const void *data, size_t n) {
    const struct port *p = ctx;
    const uint32_t *w = data;
    if (n < 16u || !walk_cmd_allowed(w[1])) return -1;
    return usb_bulk(p->fd, (int)TG_S2DSP_USB_EP_OUT, data, (unsigned)n, 500) == (int)n ? 0 : -1;
}

static void port_close(void *ctx) {
    struct port *p = ctx;
    for (int i = 0; i < PORT_URBS; i++) (void)ioctl(p->fd, USBDEVFS_DISCARDURB, &p->urb[i]);
    while (p->inflight > 0) {
        struct usbdevfs_urb *u = NULL;
        if (ioctl(p->fd, USBDEVFS_REAPURB, &u) == 0) p->inflight--;
        else if (errno != EINTR) break;
    }
    close(p->fd);
    free(p->mem);
    free(p);
}

int s2_bridge_port(walk_port *port) {
    struct port *p = calloc(1, sizeof *p);
    if (!p) return -1;
    p->mem = malloc((size_t)PORT_URBS * PORT_BYTES);
    p->fd = p->mem ? bridge_open() : -1;
    if (p->fd < 0) {
        free(p->mem);
        free(p);
        return -1;
    }
    *port = (walk_port){ p, port_read, port_write, port_close };
    for (int i = 0; i < PORT_URBS; i++) {
        p->urb[i].type = USBDEVFS_URB_TYPE_BULK;
        p->urb[i].endpoint = (unsigned char)TG_S2DSP_USB_EP_IN;
        p->urb[i].buffer = p->mem + (size_t)i * PORT_BYTES;
        p->urb[i].buffer_length = PORT_BYTES;
        if (port_ask(p, &p->urb[i]) != 0) {
            port_close(p);
            return -1;
        }
    }
    return 0;
}

#else /* Non-Android host stub */

int s2_radio_load_volatile(const s2_load_plan *plan, const volatile int *stop) {
    (void)plan; (void)stop;
    fprintf(stderr, "s2_loader: Sparrow2 hardware unavailable on host\n");
    return -1;
}

int s2_radio_stock(int wait) {
    (void)wait;
    fprintf(stderr, "s2_loader: Sparrow2 hardware unavailable on host\n");
    return -1;
}

int s2_bridge_read_shm(uint32_t addr, void *out, size_t len, int timeout_ms) {
    (void)addr; (void)out; (void)len; (void)timeout_ms;
    return -1;
}

int s2_bridge_tune_5g(uint32_t freq_mhz, uint32_t bw_code, s2_rx_stats *out, int timeout_ms) {
    (void)freq_mhz; (void)bw_code; (void)out; (void)timeout_ms;
    return -1;
}

int s2_bridge_tune_khz(uint32_t khz, uint32_t bw_code, s2_rx_stats *out, int timeout_ms) {
    (void)khz; (void)bw_code; (void)out; (void)timeout_ms;
    return -1;
}

int s2_bridge_port(walk_port *port) {
    (void)port;
    return -1;
}

#endif /* __ANDROID__ */
