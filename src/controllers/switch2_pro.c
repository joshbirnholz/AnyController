/*
 * Switch 2 Pro Controller driver (see switch2_pro.h).
 */

#include "../../include/controllers/switch2_pro.h"
#include "../../include/transport/usb.h"
#include "../../include/motion.h"

#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
#include <ps5/klog.h>

static uint64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + ts.tv_nsec / 1000000ULL;
}

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void unpack12(const uint8_t b[3], uint16_t *a, uint16_t *c)
{
    *a = (uint16_t)(b[0] | ((b[1] & 0x0F) << 8));
    *c = (uint16_t)((b[1] >> 4) | (b[2] << 4));
}

static bool parse_stick_cal(const uint8_t d[9], Switch2StickCal *out)
{
    Switch2StickCal c;
    unpack12(d + 0, &c.center[0], &c.center[1]);
    unpack12(d + 3, &c.max[0], &c.max[1]);
    unpack12(d + 6, &c.min[0], &c.min[1]);
    for (int i = 0; i < 2; i++)
        if (!c.center[i] || c.center[i] == 0xFFF || !c.max[i] || !c.min[i])
            return false;
    *out = c;
    return true;
}

static void default_stick_cal(Switch2StickCal *c)
{
    c->center[0] = c->center[1] = 2048;
    c->max[0] = c->max[1] = 1400;
    c->min[0] = c->min[1] = 1400;
}

/* Raw 12-bit axis to PlayStation 0..255 (128 center). invert for Y, which
 * is up-positive on the controller and down-positive on PlayStation. */
static uint8_t stick_axis(const Switch2StickCal *c, int axis, uint16_t raw, bool invert)
{
    float v = (float)raw - (float)c->center[axis];
    v /= (float)(v >= 0 ? c->max[axis] : c->min[axis]);
    if (v > 1.0f) v = 1.0f;
    if (v < -1.0f) v = -1.0f;
    if (invert) v = -v;
    int out = 128 + (int)lrintf(v * 127.5f);
    if (out < 0) out = 0;
    if (out > 255) out = 255;
    return (uint8_t)out;
}

/* ---------- bulk commands ---------- */

static int send_cmd(Controller *ctrl, uint8_t cmd, uint8_t sub,
                    const uint8_t *data, uint8_t data_len)
{
    uint8_t buf[64];
    if (S2C_HEADER_LEN + data_len > (int)sizeof(buf)) return -1;
    memset(buf, 0, sizeof(buf));
    buf[0] = cmd;
    buf[1] = S2C_REQUEST;
    buf[2] = 0x00;
    buf[3] = sub;
    buf[5] = data_len;
    if (data_len) memcpy(buf + S2C_HEADER_LEN, data, data_len);
    int len = S2C_HEADER_LEN + data_len;
    return usb_bulk_write(ctrl->fd, buf, len) == len ? 0 : -1;
}

/* Wait for the reply to cmd/sub. Returns its length, or -1. */
static int recv_reply(Controller *ctrl, uint8_t cmd, uint8_t sub,
                      uint8_t *buf, int max, int timeout_ms)
{
    uint64_t end = now_ms() + timeout_ms;
    while (now_ms() < end) {
        int n = usb_bulk_read(ctrl->fd, buf, max, (int)(end - now_ms()) + 1);
        if (n < 0) return -1;
        /* Replies normally read [cmd] 01 .. [sub]; match on cmd only, since
         * SDL ignores replies entirely and we don't want to be stricter
         * than what is known to work. */
        if (n >= S2C_HEADER_LEN && buf[0] == cmd) {
            if (buf[1] != S2C_REPLY || buf[3] != sub)
                klog_printf("[AnyController] switch2: reply to %02x/%02x reads %02x %02x %02x %02x\n",
                            cmd, sub, buf[0], buf[1], buf[2], buf[3]);
            return n;
        }
        if (n > 0)
            klog_printf("[AnyController] switch2: unexpected reply %02x %02x %02x %02x (%d bytes)\n",
                        buf[0], buf[1], buf[2], buf[3], n);
    }
    return -1;
}

static bool command(Controller *ctrl, const char *what, uint8_t cmd, uint8_t sub,
                    const uint8_t *data, uint8_t data_len)
{
    uint8_t reply[64];
    if (send_cmd(ctrl, cmd, sub, data, data_len) != 0) {
        klog_printf("[AnyController] switch2: %s: write failed\n", what);
        return false;
    }
    /* Replies were seen arriving after 150 ms on hardware. */
    int n = recv_reply(ctrl, cmd, sub, reply, sizeof(reply), 400);
    if (n < 0) {
        klog_printf("[AnyController] switch2: %s: no reply\n", what);
        return false;
    }
    return true;
}

/* Read 0x40 bytes of flash, as SDL does over USB (sub 0x01, address in
 * the second data word). The payload is at byte 16 of the 0x50-byte reply. */
static bool read_flash(Controller *ctrl, uint32_t addr, uint8_t out[0x40])
{
    uint8_t req[8] = {0x00, 0x00, 0x00, 0x00,
                      (uint8_t)addr, (uint8_t)(addr >> 8),
                      (uint8_t)(addr >> 16), (uint8_t)(addr >> 24)};
    uint8_t reply[0x50];
    if (send_cmd(ctrl, S2C_MEMORY, S2C_MEMORY_READ_USB, req, sizeof(req)) != 0)
        return false;
    int n = recv_reply(ctrl, S2C_MEMORY, S2C_MEMORY_READ_USB, reply, sizeof(reply), 200);
    if (n < 0x50) {
        klog_printf("[AnyController] switch2: flash %06x: reply %d bytes\n", (unsigned)addr, n);
        return false;
    }
    if (rd32(reply + 12) != addr)
        klog_printf("[AnyController] switch2: flash %06x: reply names %08x\n",
                    (unsigned)addr, (unsigned)rd32(reply + 12));
    memcpy(out, reply + 16, 0x40);
    return true;
}

static void read_calibration(Controller *ctrl)
{
    Switch2ProPrivate *priv = ctrl->priv;
    uint8_t d[0x40];
    bool l = false, r = false, imu = false;

    if (read_flash(ctrl, S2_FLASH_STICK_L, d))
        l = parse_stick_cal(d + 0x28, &priv->cal_left);
    if (read_flash(ctrl, S2_FLASH_STICK_R, d))
        r = parse_stick_cal(d + 0x28, &priv->cal_right);
    /* User recalibration from the console's settings wins if present. */
    if (read_flash(ctrl, S2_FLASH_USER_STICK_L, d) && d[0] == 0xB2 && d[1] == 0xA1)
        l |= parse_stick_cal(d + 2, &priv->cal_left);
    if (read_flash(ctrl, S2_FLASH_USER_STICK_R, d) && d[0] == 0xB2 && d[1] == 0xA1)
        r |= parse_stick_cal(d + 2, &priv->cal_right);

    if (read_flash(ctrl, S2_FLASH_IMU_CAL, d)) {
        float b[3];
        memcpy(b, d + 4, sizeof(b));
        imu = true;
        for (int i = 0; i < 3; i++)
            imu &= b[i] > -0.2f && b[i] < 0.2f;   /* also false for NaN */
        if (imu) memcpy(priv->gyro_bias, b, sizeof(b));
    }

    klog_printf("[AnyController] switch2: calibration left=%d right=%d gyro_bias=%d "
                "L center %u,%u R center %u,%u\n", l, r, imu,
                priv->cal_left.center[0], priv->cal_left.center[1],
                priv->cal_right.center[0], priv->cal_right.center[1]);
}

static int switch2_pro_init(Controller *ctrl)
{
    Switch2ProPrivate *priv = calloc(1, sizeof(*priv));
    if (!priv) return -1;
    default_stick_cal(&priv->cal_left);
    default_stick_cal(&priv->cal_right);
    priv->gyro_full_scale = S2_GYRO_FULL_SCALE_A;
    ctrl->priv = priv;
    return 0;
}

static int switch2_pro_setup(Controller *ctrl)
{
    static const uint8_t player_leds[4] = {0x1, 0x3, 0x7, 0xF};
    const uint8_t features[4] = {S2_FEATURES, 0, 0, 0};
    const uint8_t rumble_cfg[20] = {0x01, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
                                    0xff, 0x35, 0x00, 0x46, 0x00, 0x00, 0x00, 0x00,
                                    0x00, 0x00, 0x00, 0x00};
    const uint8_t grip[4] = {0x01, 0, 0, 0};
    const uint8_t format[4] = {S2_REPORT_UNIFIED, 0, 0, 0};
    /* 0x01 then the host address, which can be anything */
    const uint8_t start[8] = {0x01, 0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
    uint8_t leds[8] = {0};
    leds[0] = player_leds[ctrl->slot & 3];

    /* Drain anything queued from a previous session. */
    uint8_t junk[64];
    while (usb_bulk_read(ctrl->fd, junk, sizeof(junk), 5) > 0) {}

    /* The first command proves the bulk channel works at all. */
    if (send_cmd(ctrl, 0x07, 0x01, NULL, 0) != 0) {
        /* Retried after a back-off by main.c */
        klog_printf("[AnyController] switch2: bulk interface not available\n");
        return -1;
    }
    recv_reply(ctrl, 0x07, 0x01, junk, sizeof(junk), 400);

    read_calibration(ctrl);

    /* SDL's init sequence, captured from a Switch 2 (bytes after 0x07). */
    bool mask  = command(ctrl, "feature mask", S2C_FEATURE, S2C_FEATURE_SET_MASK, features, 4);
    command(ctrl, "0x11", 0x11, 0x01, NULL, 0);
    command(ctrl, "rumble config", 0x0A, 0x08, rumble_cfg, sizeof(rumble_cfg));
    bool feat  = command(ctrl, "feature enable", S2C_FEATURE, S2C_FEATURE_ENABLE, features, 4);
    command(ctrl, "0x01/0x0c", 0x01, 0x0C, NULL, 0);
    command(ctrl, "rumble enable", 0x01, 0x01, NULL, 0);
    command(ctrl, "grip buttons", 0x08, 0x02, grip, 4);
    bool fmt   = command(ctrl, "report format", S2C_REPORT, S2C_REPORT_FORMAT, format, 4);
    bool go    = command(ctrl, "start output", S2C_REPORT, S2C_REPORT_START, start, sizeof(start));
    bool led   = command(ctrl, "player LEDs", S2C_LEDS, S2C_LEDS_SET, leds, sizeof(leds));

    /* Headphone jack: the controller is also a USB audio device. Make
     * sure it isn't left muted or at minimum volume. */
    usb_audio_unmute(ctrl->fd);

    klog_printf("[AnyController] switch2: setup mask=%d features=%d format=%d start=%d leds=%d\n",
                mask, feat, fmt, go, led);
    /* Replies are informational: SDL doesn't check them either. If input
     * never arrives, the stall log in main.c will show it. */
    return 0;
}

static void detect_gyro_range(Switch2ProPrivate *priv, uint32_t ts)
{
    if (priv->imu_detected || !ts) return;
    uint64_t now = now_ms();
    if (!priv->imu_first_ms) {
        priv->imu_first_ts = ts;
        priv->imu_first_ms = now;
        return;
    }
    uint64_t elapsed = now - priv->imu_first_ms;
    if (elapsed < S2_GYRO_DETECT_MS) return;
    float ratio = (float)(uint32_t)(ts - priv->imu_first_ts) / ((float)elapsed * 1000.0f);
    bool micro = ratio > 0.85f && ratio < 1.15f;
    priv->gyro_full_scale = micro ? S2_GYRO_FULL_SCALE_A : S2_GYRO_FULL_SCALE_B;
    priv->imu_detected = true;
    klog_printf("[AnyController] switch2: IMU timestamp ratio %d/1000 -> gyro full scale %s rad/s\n",
                (int)(ratio * 1000.0f), micro ? "34.8" : "40");
}

static void map_buttons(uint32_t b, NormalizedInput *out)
{
    /* By position, as for the Switch Pro Controller */
    out->cross      = !!(b & S2_BTN_B);
    out->circle     = !!(b & S2_BTN_A);
    out->square     = !!(b & S2_BTN_Y);
    out->triangle   = !!(b & S2_BTN_X);
    out->l1         = !!(b & S2_BTN_L);
    out->r1         = !!(b & S2_BTN_R);
    out->l2_analog  = (b & S2_BTN_ZL) ? 255 : 0;
    out->r2_analog  = (b & S2_BTN_ZR) ? 255 : 0;
    /* GL / GR as stick clicks, like switch2-pico's default */
    out->l3         = !!(b & (S2_BTN_LSTICK | S2_BTN_GL));
    out->r3         = !!(b & (S2_BTN_RSTICK | S2_BTN_GR));
    out->dpad_up    = !!(b & S2_BTN_UP);
    out->dpad_down  = !!(b & S2_BTN_DOWN);
    out->dpad_left  = !!(b & S2_BTN_LEFT);
    out->dpad_right = !!(b & S2_BTN_RIGHT);
    out->options    = !!(b & S2_BTN_PLUS);
    out->create     = !!(b & S2_BTN_MINUS);
    out->ps_button  = !!(b & S2_BTN_HOME);
    out->touchpad   = !!(b & S2_BTN_CAPTURE);
    out->mute       = !!(b & S2_BTN_C);   /* C sits where DualSense's mute is */
}

static void map_sticks(Switch2ProPrivate *priv, const uint8_t *l, const uint8_t *r,
                       NormalizedInput *out)
{
    uint16_t lx, ly, rx, ry;
    unpack12(l, &lx, &ly);
    unpack12(r, &rx, &ry);
    out->left_stick_x  = stick_axis(&priv->cal_left, 0, lx, false);
    out->left_stick_y  = stick_axis(&priv->cal_left, 1, ly, true);
    out->right_stick_x = stick_axis(&priv->cal_right, 0, rx, false);
    out->right_stick_y = stick_axis(&priv->cal_right, 1, ry, true);
}

static int parse_unified(Switch2ProPrivate *priv, const uint8_t *d, NormalizedInput *out)
{
    map_buttons(rd32(d + S2U_BUTTONS), out);
    map_sticks(priv, d + S2U_STICK_L, d + S2U_STICK_R, out);

    uint32_t ts = rd32(d + S2U_IMU_TIMESTAMP);
    if (!ts) return 0;   /* IMU not running yet */
    detect_gyro_range(priv, ts);

    float a[3], g[3];
    for (int i = 0; i < 3; i++) {
        a[i] = (float)(int16_t)rd16(d + S2U_ACCEL + 2 * i);
        g[i] = (float)(int16_t)rd16(d + S2U_GYRO + 2 * i);
    }
    const float as = STANDARD_GRAVITY / S2_ACCEL_LSB_PER_G;
    const float gs = priv->gyro_full_scale / 32767.0f;

    /* Controller axes to PlayStation axes, as SDL does: x = x, y = z,
     * z = -y, for both sensors (bias in controller axes, rad/s). */
    out->has_motion = true;
    out->accel_x =  a[0] * as;
    out->accel_y =  a[2] * as;
    out->accel_z = -a[1] * as;
    out->gyro_x  =  g[0] * gs - priv->gyro_bias[0];
    out->gyro_y  =  g[2] * gs - priv->gyro_bias[2];
    out->gyro_z  = -g[1] * gs + priv->gyro_bias[1];
    return 0;
}

/* Report 0x09, in case the controller ignores the format request.
 * Buttons and sticks only: its motion is a packed quaternion. */
static int parse_pro(Switch2ProPrivate *priv, const uint8_t *d, NormalizedInput *out)
{
    uint32_t b = 0;
    if (d[3] & 0x01) b |= S2_BTN_B;
    if (d[3] & 0x02) b |= S2_BTN_A;
    if (d[3] & 0x04) b |= S2_BTN_Y;
    if (d[3] & 0x08) b |= S2_BTN_X;
    if (d[3] & 0x10) b |= S2_BTN_R;
    if (d[3] & 0x20) b |= S2_BTN_ZR;
    if (d[3] & 0x40) b |= S2_BTN_PLUS;
    if (d[3] & 0x80) b |= S2_BTN_RSTICK;
    if (d[4] & 0x01) b |= S2_BTN_DOWN;
    if (d[4] & 0x02) b |= S2_BTN_RIGHT;
    if (d[4] & 0x04) b |= S2_BTN_LEFT;
    if (d[4] & 0x08) b |= S2_BTN_UP;
    if (d[4] & 0x10) b |= S2_BTN_L;
    if (d[4] & 0x20) b |= S2_BTN_ZL;
    if (d[4] & 0x40) b |= S2_BTN_MINUS;
    if (d[4] & 0x80) b |= S2_BTN_LSTICK;
    if (d[5] & 0x01) b |= S2_BTN_HOME;
    if (d[5] & 0x02) b |= S2_BTN_CAPTURE;
    if (d[5] & 0x04) b |= S2_BTN_GR;
    if (d[5] & 0x08) b |= S2_BTN_GL;
    if (d[5] & 0x10) b |= S2_BTN_C;
    map_buttons(b, out);
    map_sticks(priv, d + 6, d + 9, out);
    return 0;
}

static int switch2_pro_parse_input(Controller *ctrl, const uint8_t *report, int len,
                                   NormalizedInput *out)
{
    Switch2ProPrivate *priv = ctrl->priv;
    if (len < S2_REPORT_LEN) return -1;

    if (report[0] != priv->last_report_id) {
        priv->last_report_id = report[0];
        klog_printf("[AnyController] switch2: input report 0x%02x%s\n", report[0],
                    report[0] == S2_REPORT_PRO ? " (no motion in this format)" : "");
    }

    memset(out, 0, sizeof(*out));
    switch (report[0]) {
    case S2_REPORT_UNIFIED: return parse_unified(priv, report, out);
    case S2_REPORT_PRO:     return parse_pro(priv, report, out);
    default:                return -1;
    }
}

/* Rumble, as SDL sends it to a Switch 2 Pro Controller over USB: report
 * 0x02 on the HID OUT endpoint, a sequence nibble, then the same 5-byte HD
 * rumble sample for each actuator (at 0x02 and 0x12). Large motor drives
 * the low band, small motor the high band, at SDL's frequencies and with
 * SDL's strength cap. */
#define S2_RUMBLE_REPORT   0x02
#define S2_RUMBLE_HI_FREQ  0x187
#define S2_RUMBLE_LO_FREQ  0x112
#define S2_RUMBLE_MAX      29000

static void encode_hd_rumble(uint16_t hi_freq, uint16_t hi_amp, uint16_t lo_freq,
                             uint16_t lo_amp, uint8_t d[5])
{
    d[0] = (uint8_t)(hi_freq & 0xFF);
    d[1] = (uint8_t)(((hi_amp >> 4) & 0xFC) | ((hi_freq >> 8) & 0x03));
    d[2] = (uint8_t)((hi_amp >> 12) | (lo_freq << 4));
    d[3] = (uint8_t)((lo_amp & 0xC0) | ((lo_freq >> 4) & 0x3F));
    d[4] = (uint8_t)(lo_amp >> 8);
}

/* Motor level 0..255 to HD rumble amplitude. Square-root curve: games on
 * PS5 (Astro's Playroom, through the system's haptics fallback) drive both
 * motors at only ~50/255, which a linear map turns into a barely felt
 * buzz on the Switch 2's actuators. */
static uint16_t rumble_amp(uint8_t level)
{
    if (!level) return 0;
    return (uint16_t)lrintf(sqrtf((float)level / 255.0f) * S2_RUMBLE_MAX);
}

static int switch2_pro_build_output(Controller *ctrl, uint8_t large_motor, uint8_t small_motor,
                                    uint8_t r, uint8_t g, uint8_t b, uint8_t *buf, int max_len)
{
    Switch2ProPrivate *priv = ctrl->priv;
    (void)r; (void)g; (void)b;
    if (max_len < S2_REPORT_LEN) return 0;

    uint16_t lo = rumble_amp(large_motor);
    uint16_t hi = rumble_amp(small_motor);
    memset(buf, 0, S2_REPORT_LEN);
    buf[0] = S2_RUMBLE_REPORT;
    buf[1] = 0x50 | (priv->rumble_seq++ & 0x0F);
    encode_hd_rumble(S2_RUMBLE_HI_FREQ, hi, S2_RUMBLE_LO_FREQ, lo, buf + 2);
    memcpy(buf + 0x11, buf + 0x01, 6);
    return S2_REPORT_LEN;
}

static void switch2_pro_cleanup(Controller *ctrl)
{
    free(ctrl->priv);
    ctrl->priv = NULL;
}

static const ControllerDriver switch2_pro_driver = {
    .name           = "Switch 2 Pro Controller",
    .type           = CTRL_TYPE_SWITCH2_PRO,
    .vendor_id      = SWITCH2_VID,
    .product_id     = SWITCH2_PRO_PID,
    .has_bulk_iface = true,
    .bulk_iface     = SWITCH2_CMD_IFACE,
    .init           = switch2_pro_init,
    .setup          = switch2_pro_setup,
    .parse_input    = switch2_pro_parse_input,
    .forwards_rumble = true,
    .build_output   = switch2_pro_build_output,
    .cleanup        = switch2_pro_cleanup,
};

const ControllerDriver *switch2_pro_get_driver(void)
{
    return &switch2_pro_driver;
}
