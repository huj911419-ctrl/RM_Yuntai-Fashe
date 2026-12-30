/** @file dual_gimbal.h
 * @brief Single-owner dual-axis torque control and authorization contract. */
#ifndef DUAL_GIMBAL_H
#define DUAL_GIMBAL_H

#include "dual_gimbal_types.h"
#include "gimbal_controller.h"
#include "gimbal_coordinates.h"
#include "gimbal_trajectory.h"
#include "yaw_velocity_cascade.h"
#include "attitude.h"

typedef struct
{
    YawConfig lqr;
    float gravity_cos_nm;           /* Pitch holding torque at horizontal. */
    float gravity_sin_nm;
    GimbalTrajectoryConfig_s trajectory;
    bool limit_enabled;             /* Required for Pitch; optional continuous Yaw. */
    float mechanical_min_rad;       /* Joint relative to base, calibrated encoder. */
    float mechanical_max_rad;
    float soft_margin_rad;
    float maximum_measured_rate_rad_s;
    float maximum_temperature_c;
    float maximum_tracking_error_rad;
} DualGimbalAxisConfig_s;

typedef struct
{
    DualGimbalAxisConfig_s axis[GIMBAL_AXES];
    uint32_t max_step_ms;
    uint32_t remote_timeout_ms;
    uint32_t imu_timeout_ms;
    uint32_t motor_timeout_ms;
    uint32_t vision_timeout_ms;
    uint8_t installed_axes;         /* Axes fitted and supervised on this build. */
    bool hardware_confirmed;        /* IDs, units, directions, limits, torque budget. */
    bool velocity_feedforward;
    bool acceleration_feedforward;
    bool auto_arm_centered_manual;
    bool auto_rearm_centered_manual;
    GimbalYawControlMode_e yaw_control_mode;
    YawVelCascadeConfig_s yaw_velocity;
    bool yaw_window_braking;       /* Fixed-base manual velocity cascade only. */
} DualGimbalConfig_s;

typedef struct
{
    double angle_rad[GIMBAL_AXES];   /* IMU, relative inertial frame. */
    float rate_rad_s[GIMBAL_AXES];   /* ZYX Euler derivatives from body rates. */
    float world_yaw_rate_rad_s;      /* Exact world-Z angular rate from 3D R_WS * gyro. */
    bool world_yaw_rate_valid;
    float mechanical_rad[GIMBAL_AXES]; /* NOT interchangeable with inertial angles. */
    float joint_velocity_rad_s[GIMBAL_AXES]; /* Encoder-relative joint rates. */
    float temperature_c[GIMBAL_AXES];
    uint32_t attitude_ms;
    uint32_t motor_ms[GIMBAL_AXES];
    uint32_t reference_id;
    uint8_t drive_ready_mask;       /* Confirmed MIT mode, feedback and drive health. */
    bool attitude_valid;
    bool installation_confirmed;   /* Both axes observable; rigidly on Pitch platform. */
} DualGimbalFeedback_s;

enum
{
    DUAL_FAULT_CONFIG = 1U,
    DUAL_FAULT_REMOTE = 2U,
    DUAL_FAULT_IMU = 4U,
    DUAL_FAULT_MOTOR = 8U,
    DUAL_FAULT_TIMING = 16U,
    DUAL_FAULT_LIMIT = 32U,
    DUAL_FAULT_DATA = 64U,
    DUAL_FAULT_REFERENCE = 128U,
    DUAL_FAULT_VISION = 256U,
    DUAL_FAULT_TRACKING = 512U,
    DUAL_FAULT_TRANSPORT = 1024U
};

typedef struct
{
    GimbalTrajectory_s reference[GIMBAL_AXES];
    GimbalServoOutput_s axis[GIMBAL_AXES];
    uint32_t sample_ms;
    uint32_t fault;
    uint8_t enabled_mask;          /* Software request only, never drive-ON evidence. */
    DualGimbalMode_e mode;
    bool needs_off;
    bool boot_armed_once;
} DualGimbalStatus_s;

typedef struct
{
    bool active;
    double angle_rad[GIMBAL_AXES];
    float rate_rad_s[GIMBAL_AXES];
    uint8_t rate_valid_mask;
} DualGimbalTrackTarget_s;

typedef struct
{
    bool enabled;
    double center_mech_rad;
    double half_span_rad;
} DualGimbalYawSoftSpan_s;

typedef struct
{
    DualGimbalConfig_s config;
    YawController yaw;
    YawVelCascade_s yaw_cascade;
    GimbalController pitch;
    DualGimbalStatus_s status;
    DualGimbalTrackTarget_s track_target;
    DualGimbalYawSoftSpan_s yaw_soft_span;
    uint32_t last_ms;
    uint32_t arm_dwell_ms;
    uint32_t reference_id;
    uint8_t previous_axes;
    DualGimbalMode_e previous_mode;
    bool have_step;
    bool configured;
    bool off_seen;
    bool boot_armed_once;
    bool prev_track_active;
} DualGimbal_s;

/** Pure, instance-based single owner. Config copied; no HAL, DBUS or CAN access.
 * Default/zero config fails closed. Used by the dual runtime; the legacy
 * velocity bench remains separate. Units are JOINT rad/rad/s/Nm. */
bool DualGimbalInit(DualGimbal_s *gimbal, const DualGimbalConfig_s *config);
/** Call once per control cycle. RC authorization is required even in AUTO.
 * Faults latch; fresh healthy centered OFF clears runtime faults, then a new
 * active selection is required. Axis changes require OFF. Mode changes capture
 * actual pose, reset ESO and trajectory; AUTO loss disables, never auto-restarts.
 * Feed output to an independently guarded/confirmed MIT adapter only. */
bool DualGimbalStep(DualGimbal_s *gimbal, const DualGimbalRequest_s *request,
                    const GimbalVisionTarget_s *vision, const DualGimbalFeedback_s *feedback,
                    uint32_t now_ms);
/** Converts one valid ZYX IMU snapshot, preserving its timestamp. Does not fill
 * motor data/installation/drive-ready flags. Rejects Euler singularities. */
bool DualGimbalSetAttitude(DualGimbalFeedback_s *feedback, const AttitudeOutput_s *attitude,
                           uint32_t reference_id, float minimum_cos_pitch);
/** Owner-only immediate stop; input recovery cannot undo this without centered OFF. */
void DualGimbalInhibit(DualGimbal_s *gimbal, uint32_t fault);
/** Owner-only during drive startup: track actual pose with zero ESO/trajectory
 * output while preserving authorization. Does not grant actuator permission. */
void DualGimbalAwaitDrives(DualGimbal_s *gimbal, const DualGimbalFeedback_s *feedback);
/** Optional hold-on-loss tracking target applied while in MANUAL mode.
 * When active transitions true -> false, locks actual pose with full gravity
 * compensation and zero fault. NULL clears active=false. */
void DualGimbalSetTrackTarget(DualGimbal_s *gimbal, const DualGimbalTrackTarget_s *target);
/** Configure a non-faulting software travel limit around a boot mechanical Yaw center. */
void DualGimbalSetYawSoftSpan(DualGimbal_s *gimbal, bool enable,
                              double center_mech_rad, double half_span_rad);

#endif
