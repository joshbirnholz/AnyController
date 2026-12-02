/*
 * Virtual Pad — register virtual DualSense controllers via /dev/hid ioctls.
 */

#include "../include/vpad.h"

#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <ps5/klog.h>

static int  g_hid_fd = -1;
static Vpad g_vpads[MAX_CONTROLLERS];

int vpad_init(void)
{
    g_hid_fd = open("/dev/hid", O_RDWR);
    if (g_hid_fd < 0) return -1;

    memset(g_vpads, 0, sizeof(g_vpads));
    return 0;
}

/* Remote Play's rest pose: level, not turning, gravity along +Y. */
static void vpad_rest_motion(Vpad *vpad)
{
    VpadReport *rpt = &vpad->report;
    rpt->orient_x = rpt->orient_y = rpt->orient_z = 0.0f;
    rpt->orient_w = 1.0f;
    rpt->gyro_x = rpt->gyro_y = rpt->gyro_z = 0.0f;
    rpt->accel_x = 0.0f;
    rpt->accel_y = 1.0f;
    rpt->accel_z = 0.0f;
}

static void vpad_update_motion(Vpad *vpad, const NormalizedInput *input)
{
    VpadReport *rpt = &vpad->report;
    float gyro[3]  = {input->gyro_x, input->gyro_y, input->gyro_z};
    float accel[3] = {input->accel_x / STANDARD_GRAVITY,
                      input->accel_y / STANDARD_GRAVITY,
                      input->accel_z / STANDARD_GRAVITY};

    float dt = 0.0f;
    if (vpad->last_motion_us && input->timestamp_us > vpad->last_motion_us)
        dt = (float)(input->timestamp_us - vpad->last_motion_us) * 1e-6f;
    if (dt > 0.05f) dt = 0.05f;   /* after a stall, don't integrate a jump */
    vpad->last_motion_us = input->timestamp_us;

    motion_update(&vpad->motion, gyro, accel, dt);

    rpt->gyro_x  = gyro[0];
    rpt->gyro_y  = gyro[1];
    rpt->gyro_z  = gyro[2];
    rpt->accel_x = accel[0];
    rpt->accel_y = accel[1];
    rpt->accel_z = accel[2];

    if (input->has_orientation) {
        rpt->orient_x = input->orient_x;
        rpt->orient_y = input->orient_y;
        rpt->orient_z = input->orient_z;
        rpt->orient_w = input->orient_w;
    } else {
        rpt->orient_w = vpad->motion.q[0];
        rpt->orient_x = vpad->motion.q[1];
        rpt->orient_y = vpad->motion.q[2];
        rpt->orient_z = vpad->motion.q[3];
    }
}

/* Experiment: /data/anycontroller.devtype holding two numbers ("3 1")
 * registers the pad with that device class and subtype instead of the
 * standard controller's (3, 1), to see which type the system sends full
 * haptics to. Logged either way. */
static void read_devtype_override(unsigned *cls, unsigned *sub)
{
    FILE *f = fopen("/data/anycontroller.devtype", "r");
    if (f) {
        int c, s;
        if (fscanf(f, "%i %i", &c, &s) == 2 && c >= 0 && c < 256 && s >= 0 && s < 256) {
            *cls = (unsigned)c;
            *sub = (unsigned)s;
        }
        fclose(f);
    }
    klog_printf("[AnyController] vpad: device class %u subtype %u%s\n", *cls, *sub,
                f ? " (from /data/anycontroller.devtype)" : "");
}

Vpad *vpad_create(uint32_t user_id)
{
    if (g_hid_fd < 0) return NULL;

    Vpad *vpad = NULL;
    for (int i = 0; i < MAX_CONTROLLERS; i++)
        if (!g_vpads[i].active) { vpad = &g_vpads[i]; break; }
    if (!vpad) return NULL;
    memset(vpad, 0, sizeof(*vpad));

    uint8_t desc[VDEV_DESC_SIZE];
    memset(desc, 0, sizeof(desc));
    unsigned cls = VDEV_PROTO, sub = VDEV_CLASS_PAD;
    read_devtype_override(&cls, &sub);
    desc[VDEV_PROTO_OFF] = (uint8_t)cls;
    memcpy(desc + VDEV_USER_OFF, &user_id, sizeof(user_id));
    desc[VDEV_CLASS_OFF] = (uint8_t)sub;

    int32_t handle = -1;
    HidRequest req;
    memset(&req, 0, sizeof(req));
    req.cmd  = HID_CMD_ADD;
    req.data = desc;
    req.out  = &handle;

    if (ioctl(g_hid_fd, HID_ADD_DEVICE, &req) != 0)
        return NULL;

    vpad->handle  = handle;
    vpad->user_id = user_id;
    vpad->active  = true;

    vpad->report.left_stick_x  = 128;
    vpad->report.left_stick_y  = 128;
    vpad->report.right_stick_x = 128;
    vpad->report.right_stick_y = 128;
    vpad->report.active        = 1;
    motion_reset(&vpad->motion);
    vpad_rest_motion(vpad);

    return vpad;
}

uint32_t vpad_button_word(const NormalizedInput *input)
{
    uint32_t buttons = 0;

    if (input->cross)      buttons |= SCE_PAD_BUTTON_CROSS;
    if (input->circle)     buttons |= SCE_PAD_BUTTON_CIRCLE;
    if (input->square)     buttons |= SCE_PAD_BUTTON_SQUARE;
    if (input->triangle)   buttons |= SCE_PAD_BUTTON_TRIANGLE;
    if (input->l1)         buttons |= SCE_PAD_BUTTON_L1;
    if (input->r1)         buttons |= SCE_PAD_BUTTON_R1;
    if (input->l3)         buttons |= SCE_PAD_BUTTON_L3;
    if (input->r3)         buttons |= SCE_PAD_BUTTON_R3;
    if (input->dpad_up)    buttons |= SCE_PAD_BUTTON_UP;
    if (input->dpad_down)  buttons |= SCE_PAD_BUTTON_DOWN;
    if (input->dpad_left)  buttons |= SCE_PAD_BUTTON_LEFT;
    if (input->dpad_right) buttons |= SCE_PAD_BUTTON_RIGHT;
    if (input->options)    buttons |= SCE_PAD_BUTTON_OPTIONS;
    if (input->create)     buttons |= SCE_PAD_BUTTON_CREATE;
    if (input->touchpad)   buttons |= SCE_PAD_BUTTON_TOUCH_PAD;
    if (input->mute)       buttons |= SCE_PAD_BUTTON_MUTE;
    if (input->ps_button)  buttons |= SCE_PAD_BUTTON_PS;
    if (input->l2_analog > 128) buttons |= SCE_PAD_BUTTON_L2;
    if (input->r2_analog > 128) buttons |= SCE_PAD_BUTTON_R2;
    return buttons;
}

void vpad_describe_buttons(uint32_t b, char *out, int len)
{
    static const struct { uint32_t bit; const char *name; } names[] = {
        {SCE_PAD_BUTTON_CROSS, "Cross"}, {SCE_PAD_BUTTON_CIRCLE, "Circle"},
        {SCE_PAD_BUTTON_SQUARE, "Square"}, {SCE_PAD_BUTTON_TRIANGLE, "Triangle"},
        {SCE_PAD_BUTTON_L1, "L1"}, {SCE_PAD_BUTTON_R1, "R1"},
        {SCE_PAD_BUTTON_L2, "L2"}, {SCE_PAD_BUTTON_R2, "R2"},
        {SCE_PAD_BUTTON_L3, "L3"}, {SCE_PAD_BUTTON_R3, "R3"},
        {SCE_PAD_BUTTON_UP, "Up"}, {SCE_PAD_BUTTON_DOWN, "Down"},
        {SCE_PAD_BUTTON_LEFT, "Left"}, {SCE_PAD_BUTTON_RIGHT, "Right"},
        {SCE_PAD_BUTTON_OPTIONS, "Options"}, {SCE_PAD_BUTTON_CREATE, "Create"},
        {SCE_PAD_BUTTON_TOUCH_PAD, "Touchpad"}, {SCE_PAD_BUTTON_PS, "PS"},
        {SCE_PAD_BUTTON_MUTE, "Mute?"},
    };
    int used = 0;
    out[0] = 0;
    for (unsigned i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
        if (!(b & names[i].bit)) continue;
        int n = snprintf(out + used, len - used, "%s%s", used ? " " : "", names[i].name);
        if (n < 0 || n >= len - used) break;
        used += n;
    }
    if (!used) snprintf(out, len, "none");
}

int vpad_submit_input(Vpad *vpad, const NormalizedInput *input)
{
    if (!vpad || !vpad->active) return -1;

    VpadReport *rpt = &vpad->report;
    uint32_t buttons = vpad_button_word(input);

    rpt->buttons       = buttons;
    rpt->left_stick_x  = input->left_stick_x;
    rpt->left_stick_y  = input->left_stick_y;
    rpt->right_stick_x = input->right_stick_x;
    rpt->right_stick_y = input->right_stick_y;
    rpt->l2_analog     = input->l2_analog;
    rpt->r2_analog     = input->r2_analog;
    rpt->active        = 1;

    if (input->has_motion) {
        vpad_update_motion(vpad, input);
    } else if (vpad->last_motion_us) {
        /* Motion stopped (neutral frame during a USB drop): back to rest. */
        vpad->last_motion_us = 0;
        motion_reset(&vpad->motion);
        vpad_rest_motion(vpad);
    }

    HidRequest req;
    memset(&req, 0, sizeof(req));
    req.cmd  = (uint32_t)vpad->handle;
    req.data = rpt;

    return ioctl(g_hid_fd, HID_INSERT_DATA, &req);
}

void vpad_destroy(Vpad *vpad)
{
    if (!vpad || !vpad->active) return;

    HidDelRequest del;
    memset(&del, 0, sizeof(del));
    del.cmd    = HID_CMD_DEL;
    del.handle = (uint32_t)vpad->handle;
    ioctl(g_hid_fd, HID_DEL_DEVICE, &del);

    vpad->active = false;
    vpad->handle = -1;
}

int vpad_read_output(const Vpad *vpad, VpadOutput *out)
{
    if (!vpad || !vpad->active || g_hid_fd < 0) return -1;
    memset(out, 0, sizeof(*out));
    struct {
        uint32_t handle;
        uint32_t pad;
        void    *fields[12];
    } req = {
        (uint32_t)vpad->handle, 0,
        {&out->flag_a, out->flags, out->motors, out->color, out->triggers,
         &out->values[0], &out->values[1], &out->values[2], &out->values[3],
         &out->values[4], &out->values[5], &out->flag_b}
    };
    _Static_assert(sizeof(req) == 0x68, "output request is 104 bytes");
    return ioctl(g_hid_fd, HID_READ_OUTPUT, &req);
}

int vpad_hid_fd(void)
{
    return g_hid_fd;
}

void vpad_shutdown(void)
{
    for (int i = 0; i < MAX_CONTROLLERS; i++)
        vpad_destroy(&g_vpads[i]);

    if (g_hid_fd >= 0) {
        close(g_hid_fd);
        g_hid_fd = -1;
    }
}
