/** @file gimbal_imu_window.h
 * @brief A short, read-only history of the board's measured attitude. */
#ifndef GIMBAL_IMU_WINDOW_H
#define GIMBAL_IMU_WINDOW_H

#include <stdint.h>

#define GIMBAL_IMU_WINDOW_SAMPLES 32U

typedef struct
{
    double yaw_rad; /**< Continuous, relative six-axis heading. */
    float pitch_rad;
    uint32_t sample_ms;
} GimbalImuAngleSample_s;

typedef struct
{
    GimbalImuAngleSample_s samples[GIMBAL_IMU_WINDOW_SAMPLES];
    unsigned count;
    uint32_t reference_id;
} GimbalImuWindow_s;

typedef enum
{
    GIMBAL_IMU_WINDOW_WAITING,
    GIMBAL_IMU_WINDOW_READY,
    GIMBAL_IMU_WINDOW_INVALID,
    GIMBAL_IMU_WINDOW_STALE
} GimbalImuWindowState_e;

/** Return a coherent window in acquisition order. Available in the USB observation build. */
GimbalImuWindowState_e GimbalImuReadWindow(GimbalImuWindow_s *out);

#endif
