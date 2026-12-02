/*
 * Nintendo Switch 2 Pro Controller (057e:2069) over USB.
 *
 * The controller has a HID interface (0) whose interrupt IN endpoint sends
 * 64-byte input reports, and a vendor interface (1) with bulk endpoints that
 * takes commands. Nothing arrives on the HID endpoint until the host sends
 * the init sequence and "start output" over bulk.
 *
 * References:
 *   SDL src/joystick/hidapi/SDL_hidapi_switch2.c (init sequence, flash
 *     layout, report formats, IMU scaling)
 *   https://switchbrew.org/wiki/Switch_2:_Pro_Controller
 *   switch2-pico core/src/s2_proto.c (the same report over Bluetooth)
 */

#ifndef SWITCH2_PRO_H
#define SWITCH2_PRO_H

#include "../controller.h"

#define SWITCH2_VID              0x057E
#define SWITCH2_PRO_PID          0x2069
#define SWITCH2_CMD_IFACE        1

/* Commands: [cmd] 0x91 0x00 [sub] 0x00 [data len] 0x00 0x00 [data...]
 * Replies:  [cmd] 0x01 ...  [sub] at 3, then data from byte 8. */
#define S2C_HEADER_LEN           8
#define S2C_REQUEST              0x91
#define S2C_REPLY                0x01

#define S2C_MEMORY               0x02
#define S2C_MEMORY_READ_USB      0x01   /* Bluetooth uses 0x04 */
#define S2C_REPORT               0x03
#define S2C_REPORT_FORMAT        0x0A
#define S2C_REPORT_START         0x0D
#define S2C_LEDS                 0x09
#define S2C_LEDS_SET             0x07
#define S2C_FEATURE              0x0C
#define S2C_FEATURE_SET_MASK     0x02
#define S2C_FEATURE_ENABLE       0x04

/* Feature bits: buttons, sticks, IMU, rumble */
#define S2_FEATURES              0x27

/* Flash addresses */
#define S2_FLASH_IMU_CAL         0x013040   /* gyro bias floats at +4 */
#define S2_FLASH_STICK_L         0x013080   /* stick calibration at +0x28 */
#define S2_FLASH_STICK_R         0x0130C0
#define S2_FLASH_USER_STICK_L    0x1FC040   /* magic b2 a1, calibration at +2 */
#define S2_FLASH_USER_STICK_R    0x1FC080

/* Input reports */
#define S2_REPORT_UNIFIED        0x05   /* requested: has raw IMU */
#define S2_REPORT_PRO            0x09   /* the Pro Controller's own format */
#define S2_REPORT_LEN            64

/* Report 0x05 offsets (report id at byte 0) */
#define S2U_BUTTONS              5      /* 4 bytes, S2_BTN_* below */
#define S2U_STICK_L              11     /* 2 x 12 bits */
#define S2U_STICK_R              14
#define S2U_IMU_TIMESTAMP        0x2B   /* u32, microseconds on most pads */
#define S2U_ACCEL                0x31   /* 3 x s16, 4096 per g */
#define S2U_GYRO                 0x37   /* 3 x s16 */

/* Report 0x05 buttons, as a little-endian u32 from S2U_BUTTONS */
#define S2_BTN_Y        (1u << 0)
#define S2_BTN_X        (1u << 1)
#define S2_BTN_B        (1u << 2)
#define S2_BTN_A        (1u << 3)
#define S2_BTN_R        (1u << 6)
#define S2_BTN_ZR       (1u << 7)
#define S2_BTN_MINUS    (1u << 8)
#define S2_BTN_PLUS     (1u << 9)
#define S2_BTN_RSTICK   (1u << 10)
#define S2_BTN_LSTICK   (1u << 11)
#define S2_BTN_HOME     (1u << 12)
#define S2_BTN_CAPTURE  (1u << 13)
#define S2_BTN_C        (1u << 14)
#define S2_BTN_DOWN     (1u << 16)
#define S2_BTN_UP       (1u << 17)
#define S2_BTN_RIGHT    (1u << 18)
#define S2_BTN_LEFT     (1u << 19)
#define S2_BTN_L        (1u << 22)
#define S2_BTN_ZL       (1u << 23)
#define S2_BTN_GR       (1u << 24)
#define S2_BTN_GL       (1u << 25)

/* IMU scaling. Accel: ±8 g. Gyro: full scale 34.8 rad/s (±2000 dps), or
 * 40 rad/s on controllers whose IMU timestamp doesn't count microseconds
 * (SDL found both; switch2-pico detects it the same way). */
#define S2_ACCEL_LSB_PER_G       4096.0f
#define S2_GYRO_FULL_SCALE_A     34.8f
#define S2_GYRO_FULL_SCALE_B     40.0f
#define S2_GYRO_DETECT_MS        2000

typedef struct {
    uint16_t center[2];
    uint16_t max[2];    /* deflection above center */
    uint16_t min[2];    /* deflection below center */
} Switch2StickCal;

typedef struct {
    Switch2StickCal cal_left, cal_right;
    float    gyro_bias[3];      /* rad/s, from flash, controller axes */
    float    gyro_full_scale;   /* rad/s at int16 full scale */

    /* Gyro range detection */
    bool     imu_detected;
    uint32_t imu_first_ts;
    uint64_t imu_first_ms;

    uint8_t  last_report_id;
    uint8_t  rumble_seq;
} Switch2ProPrivate;

const ControllerDriver *switch2_pro_get_driver(void);

#endif /* SWITCH2_PRO_H */
