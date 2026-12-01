/*
 * Motion processing shared by all controllers: gyro bias learned while the
 * controller rests, and an orientation quaternion fused from gyro and
 * accelerometer (Mahony filter), for the virtual DualSense's motion block.
 *
 * Axes are PlayStation's (the same as SDL's sensor axes): X to the right,
 * Y up out of the face, Z toward the player. At rest, lying flat, the
 * accelerometer reads +1 g on Y.
 */

#ifndef MOTION_H
#define MOTION_H

#include <stdbool.h>
#include <stdint.h>

#define STANDARD_GRAVITY 9.80665f

typedef struct {
    bool  started;
    float q[4];            /* w, x, y, z: controller to world */
    float bias[3];         /* rad/s, learned at rest */

    /* Rest detection */
    float rest_time;       /* seconds the controller has been still */
    float rest_sum[3];
    int   rest_samples;
} MotionFilter;

void motion_reset(MotionFilter *m);

/* One step. gyro in rad/s, accel in g, dt in seconds. gyro is corrected
 * in place by the learned bias. */
void motion_update(MotionFilter *m, float gyro[3], const float accel[3], float dt);

#endif /* MOTION_H */
