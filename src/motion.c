/*
 * Gyro bias learning and orientation fusion (see motion.h).
 */

#include "../include/motion.h"

#include <math.h>
#include <string.h>

#define KP             1.0f    /* how strongly gravity pulls the tilt back */
#define REST_GYRO      0.06f   /* rad/s (~3.4 dps): below this counts as still */
#define REST_ACCEL     0.06f   /* g: |accel| this close to 1 g counts as still */
#define REST_SECONDS   1.0f    /* stillness needed before the bias is updated */
#define MAX_BIAS       0.12f   /* rad/s: anything bigger is not a bias */

void motion_reset(MotionFilter *m)
{
    memset(m, 0, sizeof(*m));
    m->q[0] = 1.0f;
}

static void learn_bias(MotionFilter *m, const float gyro[3], const float accel[3], float dt)
{
    float g0 = gyro[0] - m->bias[0];
    float g1 = gyro[1] - m->bias[1];
    float g2 = gyro[2] - m->bias[2];
    float gmag = sqrtf(g0 * g0 + g1 * g1 + g2 * g2);
    float amag = sqrtf(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);

    if (gmag > REST_GYRO || fabsf(amag - 1.0f) > REST_ACCEL) {
        m->rest_time = 0;
        m->rest_samples = 0;
        m->rest_sum[0] = m->rest_sum[1] = m->rest_sum[2] = 0;
        return;
    }

    m->rest_time += dt;
    for (int i = 0; i < 3; i++)
        m->rest_sum[i] += gyro[i];
    m->rest_samples++;

    if (m->rest_time >= REST_SECONDS && m->rest_samples > 0) {
        for (int i = 0; i < 3; i++) {
            float avg = m->rest_sum[i] / (float)m->rest_samples;
            if (avg > MAX_BIAS) avg = MAX_BIAS;
            if (avg < -MAX_BIAS) avg = -MAX_BIAS;
            m->bias[i] = avg;
            m->rest_sum[i] = 0;
        }
        m->rest_time = 0;
        m->rest_samples = 0;
    }
}

void motion_update(MotionFilter *m, float gyro[3], const float accel[3], float dt)
{
    if (!m->started) {
        motion_reset(m);
        m->started = true;
    }

    learn_bias(m, gyro, accel, dt);
    for (int i = 0; i < 3; i++)
        gyro[i] -= m->bias[i];

    if (dt <= 0.0f) return;

    float w = m->q[0], x = m->q[1], y = m->q[2], z = m->q[3];
    float gx = gyro[0], gy = gyro[1], gz = gyro[2];

    /* Tilt correction: world "up" seen from the controller should match
     * the measured acceleration when it isn't being shaken. */
    float an = sqrtf(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);
    if (an > 0.7f && an < 1.3f) {
        float ax = accel[0] / an, ay = accel[1] / an, az = accel[2] / an;
        /* Second row of the rotation matrix: world +Y in controller axes */
        float vx = 2.0f * (x * y + w * z);
        float vy = 1.0f - 2.0f * (x * x + z * z);
        float vz = 2.0f * (y * z - w * x);
        gx += KP * (ay * vz - az * vy);
        gy += KP * (az * vx - ax * vz);
        gz += KP * (ax * vy - ay * vx);
    }

    /* q += 0.5 * q * (0, g) * dt */
    float hd = 0.5f * dt;
    float nw = w + hd * (-x * gx - y * gy - z * gz);
    float nx = x + hd * ( w * gx + y * gz - z * gy);
    float ny = y + hd * ( w * gy - x * gz + z * gx);
    float nz = z + hd * ( w * gz + x * gy - y * gx);

    float n = sqrtf(nw * nw + nx * nx + ny * ny + nz * nz);
    if (n < 1e-6f) {
        motion_reset(m);
        m->started = true;
        return;
    }
    m->q[0] = nw / n;
    m->q[1] = nx / n;
    m->q[2] = ny / n;
    m->q[3] = nz / n;
}
