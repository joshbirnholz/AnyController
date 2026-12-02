/*
 * USB transport over FreeBSD ugen nodes (see usb.h).
 */

#include "../../include/transport/usb.h"
#include "../../include/controller.h"

#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <time.h>
#include <dirent.h>
#include <sys/ioctl.h>
#include <dev/usb/usb.h>
#include <dev/usb/usb_ioctl.h>
#include <ps5/klog.h>

#define REJECT_MAX  32
#define NAME_LEN    16

static UsbDevice usb_devices[USB_MAX_DEVICES];

/* Devices whose descriptor we read and that no driver supports. Rebuilt on
 * every scan from the nodes still present, so a reused address is retried.
 * Keeps the fast rescan from re-opening the PS5's internal USB devices. */
static char rejected[REJECT_MAX][NAME_LEN];
static int  rejected_count;

int usb_init(void)
{
    memset(usb_devices, 0, sizeof(usb_devices));
    rejected_count = 0;
    return 0;
}

static bool is_held(const char *name)
{
    for (int i = 0; i < USB_MAX_DEVICES; i++)
        if (usb_devices[i].active && strcmp(usb_devices[i].name, name) == 0)
            return true;
    return false;
}

static void reject(const char *name)
{
    if (rejected_count < REJECT_MAX)
        snprintf(rejected[rejected_count++], NAME_LEN, "%s", name);
}

/* Endpoint numbers of one interface, read from the configuration
 * descriptor. -1 where the interface has no such endpoint. */
typedef struct {
    int intr_in, intr_out, bulk_in, bulk_out;
} IfaceEndpoints;

static bool read_config_desc(int cfd, uint8_t *buf, int max, int *len)
{
    /* 0xFF (USB_UNCONFIG_INDEX) asks ugen for the active configuration;
     * fall back to configuration 0 if it doesn't take that. */
    const uint8_t indexes[2] = {USB_UNCONFIG_INDEX, 0};
    for (int i = 0; i < 2; i++) {
        struct usb_gen_descriptor gd;
        memset(&gd, 0, sizeof(gd));
        memset(buf, 0, max);
        gd.ugd_data = buf;
        gd.ugd_maxlen = (uint16_t)max;
        gd.ugd_config_index = indexes[i];
        if (ioctl(cfd, USB_GET_FULL_DESC, &gd) == 0 && gd.ugd_actlen >= 9) {
            *len = gd.ugd_actlen;
            return true;
        }
    }
    return false;
}

static bool find_endpoints(const uint8_t *desc, int len, int iface, IfaceEndpoints *out)
{
    out->intr_in = out->intr_out = out->bulk_in = out->bulk_out = -1;
    bool in_iface = false, found = false;
    for (int off = 0; off + 2 <= len; ) {
        int dlen = desc[off];
        int type = desc[off + 1];
        if (dlen < 2 || off + dlen > len) break;
        if (type == UDESC_INTERFACE && dlen >= 9) {
            /* Alternate setting 0 only; an interface's alternate settings
             * follow it, so another number ends it. */
            in_iface = desc[off + 2] == iface && desc[off + 3] == 0;
            found |= in_iface;
        } else if (type == UDESC_ENDPOINT && dlen >= 7 && in_iface) {
            int addr = desc[off + 2];
            int xfer = UE_GET_XFERTYPE(desc[off + 3]);
            int num  = UE_GET_ADDR(addr);
            bool in  = UE_GET_DIR(addr) == UE_DIR_IN;
            int *slot = NULL;
            if (xfer == UE_INTERRUPT) slot = in ? &out->intr_in : &out->intr_out;
            else if (xfer == UE_BULK) slot = in ? &out->bulk_in : &out->bulk_out;
            if (slot && *slot < 0) *slot = num;
        }
        off += dlen;
    }
    return found;
}

static int open_ep(const char *name, int ep, int flags)
{
    char path[64];
    if (ep < 0) return -1;
    snprintf(path, sizeof(path), "/dev/usb/%s.%d", name, ep);
    int fd = open(path, flags | O_NONBLOCK);
    if (fd >= 0 && (flags & O_ACCMODE) == O_RDONLY) {
        int one = 1;
        ioctl(fd, USB_SET_RX_SHORT_XFER, &one);
    }
    return fd;
}

static void claim_iface(int cfd, const char *name, int iface)
{
    int i = iface;
    ioctl(cfd, USB_IFACE_DRIVER_DETACH, &i);
    i = iface;
    if (ioctl(cfd, USB_CLAIM_INTERFACE, &i) != 0)
        klog_printf("[AnyController] usb %s: claim interface %d errno=%d\n", name, iface, errno);
}

static int try_open(const char *name, Controller *ctrl)
{
    char path[64];
    snprintf(path, sizeof(path), "/dev/usb/%s.0", name);

    int cfd = open(path, O_RDWR);
    if (cfd < 0) return -1;

    struct usb_device_descriptor dd;
    memset(&dd, 0, sizeof(dd));
    if (ioctl(cfd, USB_GET_DEVICE_DESC, &dd) != 0) {
        close(cfd);
        return -1;
    }
    uint16_t vid = UGETW(dd.idVendor);
    uint16_t pid = UGETW(dd.idProduct);

    const ControllerDriver *drv = controller_driver_find(vid, pid);
    if (!drv) {
        reject(name);
        close(cfd);
        return -1;
    }

    UsbDevice *slot = NULL;
    for (int i = 0; i < USB_MAX_DEVICES; i++)
        if (!usb_devices[i].active) { slot = &usb_devices[i]; break; }
    if (!slot) {
        close(cfd);
        return -1;
    }

    claim_iface(cfd, name, 0);

    static uint8_t cdesc[1024];
    int cdesc_len = 0;
    IfaceEndpoints hid = {-1, -1, -1, -1}, bulk = {-1, -1, -1, -1};
    bool have_desc = read_config_desc(cfd, cdesc, sizeof(cdesc), &cdesc_len);
    if (have_desc)
        find_endpoints(cdesc, cdesc_len, 0, &hid);

    int in_fd = -1, out_fd = -1, in_ep = 0, out_ep = 0;
    if (hid.intr_in >= 0) {
        /* Use interface 0's interrupt endpoints from the descriptor. */
        in_ep = hid.intr_in;
        in_fd = open_ep(name, in_ep, O_RDONLY);
        if (hid.intr_out >= 0) {
            out_ep = hid.intr_out;
            out_fd = open_ep(name, out_ep, O_WRONLY);
        }
    } else {
        /* ugen exposes each direction of an endpoint separately and refuses
         * an open in a direction the endpoint lacks (EPERM), so probe for the
         * first IN and first OUT endpoint instead of assuming one
         * bidirectional ep. */
        for (int ep = 1; ep <= USB_MAX_ENDPOINT && in_fd < 0; ep++) {
            in_fd = open_ep(name, ep, O_RDONLY);
            in_ep = ep;
        }
        for (int ep = 1; ep <= USB_MAX_ENDPOINT && out_fd < 0; ep++) {
            out_fd = open_ep(name, ep, O_WRONLY);
            out_ep = ep;
        }
    }
    if (in_fd < 0) {
        klog_printf("[AnyController] usb %s: no readable endpoint, skipping device\n", name);
        if (out_fd >= 0) close(out_fd);
        close(cfd);
        reject(name);
        return -1;
    }

    int bulk_in_fd = -1, bulk_out_fd = -1;
    if (drv->has_bulk_iface) {
        if (!have_desc || !find_endpoints(cdesc, cdesc_len, drv->bulk_iface, &bulk))
            klog_printf("[AnyController] usb %s: interface %d not in descriptor\n",
                        name, drv->bulk_iface);
        claim_iface(cfd, name, drv->bulk_iface);
        bulk_in_fd  = open_ep(name, bulk.bulk_in, O_RDONLY);
        bulk_out_fd = open_ep(name, bulk.bulk_out, O_WRONLY);
        klog_printf("[AnyController] usb %s: bulk IN ep%d fd=%d, OUT ep%d fd=%d\n", name,
                    bulk.bulk_in, bulk_in_fd, bulk.bulk_out, bulk_out_fd);
    }
    klog_printf("[AnyController] usb %s: IN ep%d, OUT %s%d%s\n", name, in_ep,
                out_fd >= 0 ? "ep" : "none ", out_fd >= 0 ? out_ep : 0,
                have_desc ? "" : " (no config descriptor, probed)");

    slot->ctrl_fd    = cfd;
    slot->in_fd      = in_fd;
    slot->out_fd     = out_fd;
    slot->bulk_in_fd  = bulk_in_fd;
    slot->bulk_out_fd = bulk_out_fd;
    slot->vendor_id  = vid;
    slot->product_id = pid;
    snprintf(slot->name, NAME_LEN, "%s", name);
    slot->active     = true;

    ctrl->driver    = drv;
    ctrl->transport = TRANSPORT_USB;
    ctrl->fd        = in_fd;
    ctrl->state     = CTRL_STATE_CONNECTING;

    klog_printf("[AnyController] usb %s: opened %s (%04x:%04x)\n",
                name, drv->name, vid, pid);
    return 0;
}

int usb_open_next_controller(Controller *ctrl)
{
    DIR *d = opendir("/dev");
    if (!d) return -1;

    char prev[REJECT_MAX][NAME_LEN];
    int  prev_count = rejected_count;
    memcpy(prev, rejected, sizeof(prev));
    rejected_count = 0;

    int result = -1;
    struct dirent *e;
    while ((e = readdir(d))) {
        if (strncmp(e->d_name, "ugen", 4) != 0) continue;
        const char *name = e->d_name + 4;

        bool was_rejected = false;
        for (int i = 0; i < prev_count && !was_rejected; i++)
            was_rejected = strcmp(prev[i], name) == 0;
        if (was_rejected) {
            reject(name);
            continue;
        }
        if (result == 0 || is_held(name)) continue;
        if (try_open(name, ctrl) == 0) result = 0;
    }
    closedir(d);
    return result;
}

int usb_read_report(int fd, uint8_t *buf, int max_len)
{
    int n = read(fd, buf, max_len);
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK)
            return 0;
        return -1;
    }
    return n;
}

static UsbDevice *find_by_in_fd(int fd)
{
    for (int i = 0; i < USB_MAX_DEVICES; i++)
        if (usb_devices[i].active && usb_devices[i].in_fd == fd)
            return &usb_devices[i];
    return NULL;
}

int usb_write_report(int fd, const uint8_t *buf, int len)
{
    UsbDevice *dev = find_by_in_fd(fd);
    if (!dev || dev->out_fd < 0) return -1;
    int n = write(dev->out_fd, buf, len);
    if (n < 0) return -1;
    return n;
}

static uint64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + ts.tv_nsec / 1000000ULL;
}

int usb_bulk_write(int fd, const uint8_t *buf, int len)
{
    UsbDevice *dev = find_by_in_fd(fd);
    if (!dev || dev->bulk_out_fd < 0) return -1;
    uint64_t end = now_ms() + 200;
    for (;;) {
        int n = write(dev->bulk_out_fd, buf, len);
        if (n >= 0) return n;
        if ((errno != EAGAIN && errno != EWOULDBLOCK) || now_ms() >= end)
            return -1;
        usleep(1000);
    }
}

int usb_bulk_read(int fd, uint8_t *buf, int max_len, int timeout_ms)
{
    UsbDevice *dev = find_by_in_fd(fd);
    if (!dev || dev->bulk_in_fd < 0) return -1;
    uint64_t end = now_ms() + timeout_ms;
    int total = 0;
    /* A reply longer than one packet can arrive as several reads; once the
     * first part is in, wait briefly for the rest. */
    while (total < max_len) {
        int n = read(dev->bulk_in_fd, buf + total, max_len - total);
        if (n > 0) {
            total += n;
            if (n % 64 != 0) break;   /* short packet ends the transfer */
            end = now_ms() + 10;
            continue;
        }
        if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
            return total > 0 ? total : -1;
        if (now_ms() >= end) break;
        usleep(1000);
    }
    return total;
}

/* ---------- USB Audio Class 1 controls ---------- */

#ifndef USB_SHORT_XFER_OK
#define USB_SHORT_XFER_OK 0x0004   /* usbdi.h, kernel-only */
#endif

#define UAC_SET_CUR   0x01
#define UAC_GET_CUR   0x81
#define UAC_GET_MIN   0x82
#define UAC_GET_MAX   0x83
#define UAC_MUTE      0x01
#define UAC_VOLUME    0x02

static int audio_req(int cfd, bool get, uint8_t req, uint8_t cs, uint8_t ch,
                     uint8_t unit, uint8_t iface, void *data, uint16_t len)
{
    struct usb_ctl_request r;
    memset(&r, 0, sizeof(r));
    r.ucr_data = data;
    r.ucr_flags = USB_SHORT_XFER_OK;
    r.ucr_request.bmRequestType = (get ? UT_READ : UT_WRITE) | UT_CLASS | UT_INTERFACE;
    r.ucr_request.bRequest = req;
    USETW(r.ucr_request.wValue, (uint16_t)((cs << 8) | ch));
    USETW(r.ucr_request.wIndex, (uint16_t)((unit << 8) | iface));
    USETW(r.ucr_request.wLength, len);
    return ioctl(cfd, USB_DO_REQUEST, &r);
}

void usb_audio_unmute(int fd)
{
    UsbDevice *dev = find_by_in_fd(fd);
    static uint8_t cdesc[1024];
    int len = 0;
    if (!dev || !read_config_desc(dev->ctrl_fd, cdesc, sizeof(cdesc), &len)) return;

    int ac_iface = -1, units = 0;
    for (int off = 0; off + 2 <= len; ) {
        int dlen = cdesc[off], type = cdesc[off + 1];
        if (dlen < 2 || off + dlen > len) break;
        if (type == UDESC_INTERFACE && dlen >= 9) {
            /* Audio class 1, subclass 1: AudioControl */
            ac_iface = (cdesc[off + 5] == 1 && cdesc[off + 6] == 1) ? cdesc[off + 2] : -1;
        } else if (type == 0x24 && ac_iface >= 0 && dlen >= 7 && cdesc[off + 2] == 0x06) {
            /* Feature unit: id, source, control size, controls per channel */
            uint8_t unit = cdesc[off + 3];
            int csize = cdesc[off + 5];
            int nch = csize ? (dlen - 7) / csize : 0;
            units++;
            for (int ch = 0; ch < nch && csize; ch++) {
                uint8_t ctl = cdesc[off + 6 + ch * csize];
                if (ctl & 0x01) {
                    uint8_t mute = 0xFF;
                    audio_req(dev->ctrl_fd, true, UAC_GET_CUR, UAC_MUTE, ch, unit, ac_iface, &mute, 1);
                    if (mute == 1) {
                        uint8_t off_ = 0;
                        int r = audio_req(dev->ctrl_fd, false, UAC_SET_CUR, UAC_MUTE, ch, unit,
                                          ac_iface, &off_, 1);
                        klog_printf("[AnyController] usb %s: audio unit %u ch %d was muted, unmute -> %d\n",
                                    dev->name, unit, ch, r);
                    } else {
                        klog_printf("[AnyController] usb %s: audio unit %u ch %d mute=%u\n",
                                    dev->name, unit, ch, mute);
                    }
                }
                if (ctl & 0x02) {
                    int16_t cur = 0, min = 0, max = 0;
                    audio_req(dev->ctrl_fd, true, UAC_GET_CUR, UAC_VOLUME, ch, unit, ac_iface, &cur, 2);
                    audio_req(dev->ctrl_fd, true, UAC_GET_MIN, UAC_VOLUME, ch, unit, ac_iface, &min, 2);
                    audio_req(dev->ctrl_fd, true, UAC_GET_MAX, UAC_VOLUME, ch, unit, ac_iface, &max, 2);
                    klog_printf("[AnyController] usb %s: audio unit %u ch %d volume %d (min %d max %d, 1/256 dB)\n",
                                dev->name, unit, ch, cur, min, max);
                    if (cur <= min && max > min) {
                        /* At the bottom: set 0 dB (or the top, if lower). */
                        int16_t want = max < 0 ? max : (min > 0 ? min : 0);
                        int r = audio_req(dev->ctrl_fd, false, UAC_SET_CUR, UAC_VOLUME, ch, unit,
                                          ac_iface, &want, 2);
                        klog_printf("[AnyController] usb %s: audio unit %u ch %d volume -> %d: %d\n",
                                    dev->name, unit, ch, want, r);
                    }
                }
            }
        }
        off += dlen;
    }
    klog_printf("[AnyController] usb %s: %d audio feature units\n", dev->name, units);
}

static void close_device(UsbDevice *dev)
{
    close(dev->in_fd);
    if (dev->out_fd >= 0) close(dev->out_fd);
    if (dev->bulk_in_fd >= 0) close(dev->bulk_in_fd);
    if (dev->bulk_out_fd >= 0) close(dev->bulk_out_fd);
    close(dev->ctrl_fd);
    dev->active = false;
}

void usb_close_device(int fd)
{
    UsbDevice *dev = find_by_in_fd(fd);
    if (dev) close_device(dev);
}

void usb_shutdown(void)
{
    for (int i = 0; i < USB_MAX_DEVICES; i++)
        if (usb_devices[i].active)
            close_device(&usb_devices[i]);
}
