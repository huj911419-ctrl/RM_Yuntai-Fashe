#ifndef DUAL_GIMBAL_TYPES_H
#define DUAL_GIMBAL_TYPES_H

#include <stdbool.h>
#include <stdint.h>

enum { GIMBAL_YAW = 0, GIMBAL_PITCH = 1, GIMBAL_AXES = 2, GIMBAL_BOTH_AXES = 3 };
typedef enum { DUAL_GIMBAL_OFF, DUAL_GIMBAL_MANUAL, DUAL_GIMBAL_AUTO } DualGimbalMode_e;
typedef enum { GIMBAL_YAW_CTRL_TORQUE_LQR = 0, GIMBAL_YAW_CTRL_VELOCITY_CASCADE = 1 } GimbalYawControlMode_e;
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
    double angle_rad[GIMBAL_AXES]; /* Yaw orientation (modulo 2*pi), elevation Pitch. */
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

#ifndef GIMBAL_SERVO_OUTPUT_DEFINED
#define GIMBAL_SERVO_OUTPUT_DEFINED
typedef struct
{
    double error_rad;
    float target_rate_rad_s;
    float filtered_rate_rad_s;
    float integral_nm;
    float feedback_nm;
    float gravity_nm;
    float inertia_nm;
    float torque_nm;
    float velocity_cmd_rad_s;
    float base_rate_est_rad_s;
    bool saturated;
} GimbalServoOutput_s;
#endif

#endif
