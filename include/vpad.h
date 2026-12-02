/*
 * Virtual Pad — register virtual DualSense controllers via /dev/hid.
 *
 * libScePad's virtual-device functions are thin wrappers over three ioctls on
 * /dev/hid that don't check the caller, so a payload can register a pad the
 * whole system (home screen, user picker, games) treats as a DualSense.
 * Interface as used by FGG-XSense (https://github.com/FGGstore/FGG-XSense).
 */

#ifndef VPAD_H
#define VPAD_H

#include "anycontroller.h"
#include "sce_pad.h"
#include "controller.h"
#include "motion.h"

#include <stdint.h>
#include <stdbool.h>

#define HID_ADD_DEVICE   0xC018482AUL   /* _IOWR('H', 0x2A, 24) */
#define HID_INSERT_DATA  0x8018482CUL   /* _IOW ('H', 0x2C, 24) */
#define HID_DEL_DEVICE   0x80104850UL   /* _IOW ('H', 0x50, 16) */
#define HID_READ_OUTPUT  0x80684830UL   /* _IOW ('H', 0x30, 104) */

#define HID_CMD_ADD      3
#define HID_CMD_DEL      5

/* Device descriptor handed to HID_ADD_DEVICE */
#define VDEV_DESC_SIZE   168
#define VDEV_PROTO_OFF   0x00
#define VDEV_USER_OFF    0x1C
#define VDEV_CLASS_OFF   0x20
#define VDEV_PROTO       3
#define VDEV_CLASS_PAD   1

/* User id FGG-XSense registers pads under; verified on hardware. */
#define VPAD_DEFAULT_USER 1

/* Request taken by HID_ADD_DEVICE and HID_INSERT_DATA */
typedef struct {
    uint32_t  cmd;       /* HID_CMD_ADD, or the device handle for insert */
    uint32_t  reserved;
    void     *data;      /* descriptor (add) or VpadReport (insert) */
    void     *out;       /* int32_t handle (add) */
} HidRequest;

/* Request taken by HID_DEL_DEVICE */
typedef struct {
    uint8_t   cmd;       /* HID_CMD_DEL */
    uint8_t   pad[7];
    uint32_t  handle;
    uint32_t  pad2;
} HidDelRequest;

/* The report the kernel reads. NOT a ScePadData: these are the offsets
 * libScePad copies ScePadData fields to. Sticks use PlayStation convention
 * (0..255, center 128, Y increasing downwards). */
typedef struct __attribute__((packed)) {
    uint8_t  reserved0[0x0C];
    uint32_t buttons;           /* 0x0C: SCE_PAD_BUTTON_* */
    uint8_t  left_stick_x;      /* 0x10 */
    uint8_t  left_stick_y;      /* 0x11 */
    uint8_t  right_stick_x;     /* 0x12 */
    uint8_t  right_stick_y;     /* 0x13 */
    uint8_t  l2_analog;         /* 0x14 */
    uint8_t  r2_analog;         /* 0x15 */
    uint8_t  reserved1;         /* 0x16 */
    uint8_t  active;            /* 0x17: libScePad always writes 1 */
    uint8_t  reserved2[0x60];   /* 0x18 */
    /* Motion. Layout from ps5-gamepad-bridge (client/hidpad.c), whose rest
     * pose is Remote Play's: identity orientation, no rotation, gravity
     * (0, 1, 0). Axes are PlayStation's (see motion.h). */
    float    orient_x;          /* 0x78: orientation quaternion */
    float    orient_y;
    float    orient_z;
    float    orient_w;
    float    gyro_x;            /* 0x88: angular velocity, rad/s */
    float    gyro_y;
    float    gyro_z;
    float    accel_x;           /* 0x94: acceleration, g */
    float    accel_y;
    float    accel_z;
} VpadReport;

_Static_assert(sizeof(VpadReport) == 0xA0, "kernel reads a 0xA0-byte report");
_Static_assert(__builtin_offsetof(VpadReport, orient_x) == 0x78, "orientation at 0x78");
_Static_assert(__builtin_offsetof(VpadReport, gyro_x) == 0x88, "angular velocity at 0x88");
_Static_assert(__builtin_offsetof(VpadReport, accel_x) == 0x94, "acceleration at 0x94");

/* What the system wants the pad to do, read the way Remote Play reads it
 * (ioctl layout from ps5-gamepad-bridge, client/hidpad.c, FW 13.00). The
 * kernel writes each field through its own pointer. Only the motors are
 * understood: classic rumble, 0..255 each. DualSense audio haptics are not
 * in here. */
typedef struct {
    uint32_t flag_a;
    uint8_t  flags[4];
    uint8_t  motors[4];     /* [0] large / left, [1] small / right */
    uint8_t  color[4];      /* light bar r, g, b */
    uint8_t  triggers[24];  /* adaptive trigger effects, layout unknown */
    uint32_t values[6];
    uint32_t flag_b;
} VpadOutput;

typedef struct {
    int32_t     handle;
    uint32_t    user_id;
    bool        active;
    VpadReport  report;
    MotionFilter motion;
    uint64_t    last_motion_us;
} Vpad;

/* Open /dev/hid. Returns 0 on success. */
int vpad_init(void);

/* Register a virtual DualSense owned by user_id. NULL on failure (errno set). */
Vpad *vpad_create(uint32_t user_id);

/* The SCE_PAD_BUTTON_* word sent for this input, and its names for logs. */
uint32_t vpad_button_word(const NormalizedInput *input);
void vpad_describe_buttons(uint32_t buttons, char *out, int len);

/* Translate and submit one frame of input. Returns 0 on success. */
int vpad_submit_input(Vpad *vpad, const NormalizedInput *input);

/* Remove a virtual pad. A pad left registered outlives the payload. */
void vpad_destroy(Vpad *vpad);

/* Read the pad's output state (rumble motors, light bar, triggers).
 * Returns 0 on success. */
int vpad_read_output(const Vpad *vpad, VpadOutput *out);

/* The /dev/hid descriptor pads are registered on (for the probe). */
int vpad_hid_fd(void);

/* Remove all pads and close /dev/hid. */
void vpad_shutdown(void);

#endif /* VPAD_H */
