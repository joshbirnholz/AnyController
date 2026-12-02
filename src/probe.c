/*
 * Output probe (see probe.h). Observation only.
 */

#include "../include/probe.h"

#include <dirent.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <ps5/klog.h>

#define PROBE_FLAG     "/data/anycontroller.probe"
#define MAX_ENTRIES    512
#define NAME_LEN       64
#define MAX_LOGGED     200   /* reads logged in full; then counted only */

static int  enabled = -1;
static char before[MAX_ENTRIES][NAME_LEN];
static int  before_count;
static unsigned long reads, bytes;

bool probe_enabled(void)
{
    if (enabled < 0) {
#ifdef PROBE_ALWAYS
        enabled = 1;   /* make probe: a build with the probe always on */
#else
        enabled = access(PROBE_FLAG, F_OK) == 0;
#endif
        if (enabled)
            klog_printf("[AnyController] probe: on\n");
    }
    return enabled;
}

static int list_dev(char out[][NAME_LEN], int max)
{
    DIR *d = opendir("/dev");
    if (!d) return 0;
    int n = 0;
    struct dirent *e;
    while ((e = readdir(d)) && n < max)
        snprintf(out[n++], NAME_LEN, "%s", e->d_name);
    closedir(d);
    return n;
}

void probe_snapshot_dev(void)
{
    if (!probe_enabled()) return;
    before_count = list_dev(before, MAX_ENTRIES);
}

void probe_diff_dev(int slot)
{
    static char after[MAX_ENTRIES][NAME_LEN];
    if (!probe_enabled()) return;
    /* Give the system a moment to create anything for the new pad. */
    usleep(300000);
    int n = list_dev(after, MAX_ENTRIES);
    int added = 0;
    for (int i = 0; i < n; i++) {
        bool seen = false;
        for (int j = 0; j < before_count && !seen; j++)
            seen = strcmp(after[i], before[j]) == 0;
        if (!seen) {
            klog_printf("[AnyController] probe: slot %d: new /dev/%s\n", slot, after[i]);
            added++;
        }
    }
    klog_printf("[AnyController] probe: slot %d: %d new /dev entries (%d before, %d after)\n",
                slot, added, before_count, n);
}

void probe_poll_hid(int hid_fd)
{
    static unsigned frames;
    if (!probe_enabled() || hid_fd < 0) return;

    struct pollfd p = {.fd = hid_fd, .events = POLLIN | POLLPRI};
    if (poll(&p, 1, 0) > 0 && (p.revents & (POLLIN | POLLPRI))) {
        unsigned char buf[256];
        ssize_t n = read(hid_fd, buf, sizeof(buf));
        if (n > 0) {
            reads++;
            bytes += (unsigned long)n;
            if (reads <= MAX_LOGGED) {
                char hex[3 * 48 + 1] = {0};
                for (int k = 0; k < n && k < 48; k++)
                    snprintf(hex + 3 * k, 4, "%02x ", buf[k]);
                klog_printf("[AnyController] probe: /dev/hid read %zd bytes: %s\n", n, hex);
            }
        } else {
            /* /dev/hid polls readable but reads empty all the time (seen on
             * 13.60): log that once, not every frame. */
            static bool said;
            if (!said) {
                said = true;
                klog_printf("[AnyController] probe: /dev/hid poll revents=0x%x, read -> %zd "
                            "(logged once)\n", p.revents, n);
            }
        }
    }

    /* Summary every ~10 s, so silence is visible too. */
    if (++frames % 1200 == 0)
        klog_printf("[AnyController] probe: /dev/hid %lu reads, %lu bytes so far\n", reads, bytes);
}
