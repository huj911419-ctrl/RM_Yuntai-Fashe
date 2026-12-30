#ifndef GIMBAL_IMU_CONFIG_H
#define GIMBAL_IMU_CONFIG_H

#include "../bench_features.h"
#include "gimbal_dual_config.h"

/* Compatibility name; edit the central bench_features.h switches. */
#define GIMBAL_IMU_ENABLED BENCH_ENABLE_IMU
#define GIMBAL_IMU_PERIOD_MS 2U

/* Signed BMI088 axes for body X, Y, Z (det = +1).
 * 2026-12-25 live <=3.72 deg Pitch/Yaw axis identification verified {2, -1, 3} upright.
 * 2026-12-29 confirmed board is upright in forward firing pose (backwards stow flips roll ~180 deg);
 * restored {2, -1, 3} while friction_bench runs full_pitch_sweep_mode across +/-90 deg. */
#define GIMBAL_IMU_ON_GIMBAL 1
#define GIMBAL_IMU_AXIS_MAP {2, -1, 3}
#ifndef GIMBAL_IMU_MOUNTING_CONFIRMED
#define GIMBAL_IMU_MOUNTING_CONFIRMED (GIMBAL_IMU_ON_GIMBAL && GIMBAL_ENABLE_MOTOR_OUTPUT)
#endif

#define GIMBAL_IMU_CALIBRATION_SAMPLES 250U /* 0.5 s at 500 Hz */

#define GIMBAL_ATTITUDE_CONFIG                  \
{                                              \
    .axis_map = GIMBAL_IMU_AXIS_MAP,            \
    .gravity_m_s2 = 9.80665f,                   \
    .accel_gate_m_s2 = 0.45f,                   \
    .correction_gain_s = 0.25f,                 \
    .stationary_gyro_rad_s = 0.05f,             \
    .stationary_gyro_span = 0.04f,              \
    .stationary_accel_span = 0.6f,              \
    .max_gyro_rad_s = 35.0f,                    \
    .calibration_samples = GIMBAL_IMU_CALIBRATION_SAMPLES, \
    .max_step_ms = 10U,                         \
    .stale_ms = 20U                            \
}

#endif
