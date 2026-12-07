#ifndef GIMBAL_IMU_CONFIG_H
#define GIMBAL_IMU_CONFIG_H

#include "../bench_features.h"
#include "gimbal_dual_config.h"

/* Compatibility name; edit the central bench_features.h switches. */
#define GIMBAL_IMU_ENABLED BENCH_ENABLE_IMU
#define GIMBAL_IMU_PERIOD_MS 2U

/* Signed BMI088 axes for body X forward, Y left, Z up. Identity assumes the
 * board is aligned with the camera. Selecting motor output confirms this map. */
#define GIMBAL_IMU_ON_GIMBAL 1
#define GIMBAL_IMU_AXIS_MAP {1, 2, 3}
#define GIMBAL_IMU_MOUNTING_CONFIRMED (GIMBAL_IMU_ON_GIMBAL && GIMBAL_ENABLE_MOTOR_OUTPUT)

#define GIMBAL_ATTITUDE_CONFIG                  \
{                                              \
    .axis_map = GIMBAL_IMU_AXIS_MAP,            \
    .gravity_m_s2 = 9.80665f,                   \
    .accel_gate_m_s2 = 1.0f,                    \
    .correction_gain_s = 2.0f,                  \
    .stationary_gyro_rad_s = 0.05f,             \
    .stationary_gyro_span = 0.01f,              \
    .stationary_accel_span = 0.2f,              \
    .max_gyro_rad_s = 35.0f,                    \
    .calibration_samples = 1000U,               \
    .max_step_ms = 10U,                         \
    .stale_ms = 20U                            \
}

#endif
