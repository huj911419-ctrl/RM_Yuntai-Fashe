#ifndef DUAL_GIMBAL_TYPES_H
#define DUAL_GIMBAL_TYPES_H

#include <stdbool.h>
#include <stdint.h>

enum { GIMBAL_YAW = 0, GIMBAL_PITCH = 1, GIMBAL_AXES = 2, GIMBAL_BOTH_AXES = 3 };
typedef enum { DUAL_GIMBAL_OFF, DUAL_GIMBAL_MANUAL, DUAL_GIMBAL_AUTO } DualGimbalMode_e;
typedef enum { GIMBAL_FRAME_UNCONFIRMED, GIMBAL_FRAME_RELATIVE_INERTIAL } GimbalTargetFrame_e;

typedef struct
{
    float rate_rad_s[GIMBAL_AXES]; /* Inertial Euler rates; NOT raw body gyro axes. */
    uint32_t received_ms;         /* Original RC frame timestamp. */
    uint32_t sequence;
    uint8_t axes;
    DualGimbalMode_e mode;
    bool valid;
    bool centered;
    bool stop_requested;        /* Retains any intervening OFF/invalid/source stop. */
} DualGimbalRequest_s;

typedef struct
{
    double angle_rad[GIMBAL_AXES]; /* Continuous Yaw, elevation Pitch. */
    float rate_rad_s[GIMBAL_AXES];
    float acceleration_rad_s2[GIMBAL_AXES];
    uint32_t received_ms;
    uint32_t sample_ms;            /* Only meaningful when sample_clock_synced. */
    uint32_t sequence;
    uint32_t reference_id;         /* Must match the IMU zero/reference epoch. */
    uint32_t valid_for_ms;
    GimbalTargetFrame_e frame;
    uint8_t rate_valid_mask;
    uint8_t acceleration_valid_mask;
    bool sample_clock_synced;
    bool valid;
} GimbalVisionTarget_s;

#endif
