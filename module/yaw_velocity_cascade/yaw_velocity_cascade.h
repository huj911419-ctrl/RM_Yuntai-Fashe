/** @file yaw_velocity_cascade.h
 * @brief Portable single-owner Yaw C2 (0x1C) velocity-cascade outer loop with
 *        3D base-rate feedforward. Pure C11; no HAL, RTOS, or vendor headers.
 *
 * Control law (executed at 500 Hz on the host MCU, feeding HighTorque S2 0x1C):
 *   omega_base = omega_imu_world_z - qdot_yaw
 *   omega_cmd  = (ff_vel ? omega_ref : 0)
 *              + accel_ff (optionally shaped before the notch)
 *              - (ff_base ? omega_base_filt : 0)
 *              + kp_out * (psi_ref_filtered - psi_imu) + integral
 *
 * Design decisions backed by 2026-12-23 / 2026-12-24 DM-MC02 + HTDW-5036-02-CNE tests:
 *   - No outer integral term (motor internal 3 kHz pi_vel already carries I action;
 *     unloaded 45 rpm base-rotation steady mean error was 0.02..0.07 deg).
 *   - No torque-domain ESO injected into a velocity command.
 *   - Velocity baseline defaults to 50 rpm (rated); hard cap 65 rpm (<66 rpm Flash limit,
 *     <83 rpm 24 V saturation wall).
 *   - Default kp_out = 4.5 s^-1 (full-load 64.79 s +/-30 deg RMS 0.39 deg).
 */
#ifndef YAW_VELOCITY_CASCADE_H
#define YAW_VELOCITY_CASCADE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Conservative rated baseline (50 rpm = 300 deg/s). */
#define YAW_VC_RATED_SPEED_RAD_S       5.2359877559829887f
/* Upper permitted software limit (65 rpm, below 66 rpm Flash & 83 rpm 24 V limit). */
#define YAW_VC_MAX_ALLOWED_SPEED_RAD_S 6.8067840827778850f
/* Verified full-load starting outer proportional gain [1/s]. */
#define YAW_VC_DEFAULT_KP_OUT_S        4.5f
#define YAW_VC_MAX_KP_OUT_S            30.0f

typedef struct
{
    float kp_out_s;                    /* Outer world-angle P gain [1/s], >0, <=30. */
    float velocity_limit_rad_s;        /* Output clamp [rad/s], >0, <=65 rpm. */
    float velocity_slew_rad_s2;        /* Output accel limit [rad/s^2], >=0 (0 bypasses). */
    float base_rate_lpf_tau_s;         /* 1st-order LPF tau for omega_base [s], >=0 (0 bypasses). */
    float tracking_error_limit_rad;    /* Fault latch threshold |psi_ref - psi_imu| [rad]. */
    float maximum_measured_rate_rad_s; /* Fault latch threshold for world/joint rates [rad/s]. */
    float dt_min_s;                    /* Min valid loop period [s], >0. */
    float dt_max_s;                    /* Max valid loop period [s], >=dt_min_s. */
    float feedback_timeout_s;          /* Max feedback age [s], >0. */
    float reference_timeout_s;         /* Max reference age [s], >0. */
    bool limit_enabled;                /* Optional joint-angle hard/soft bounds. */
    float mechanical_min_rad;          /* Hard lower joint limit [rad] when limit_enabled. */
    float mechanical_max_rad;          /* Hard upper joint limit [rad] when limit_enabled. */
    float soft_margin_rad;             /* Soft-stop inset [rad] when limit_enabled. */
    bool velocity_feedforward;         /* Add ref->velocity_rad_s feedforward. */
    bool base_rate_feedforward;        /* Subtract estimated world base yaw rate. */
    float notch_freq_hz;               /* Biquad resonance damper freq [Hz], 0 bypasses (0.5..15). */
    float notch_z_num;                 /* Plant damping ratio to cancel [0.05..1.5]. */
    float notch_z_den;                 /* Target damping ratio [0.10..2.5]. */
    float accel_ff_s;                  /* Trajectory accel feedforward gain [s] (0..0.25, 0 bypasses). */
    float ref_lpf_tau_s;               /* 2-DOF reference pos phase-align LPF tau [s] (0..0.20, 0 bypasses). */
    float ki_out_s2;                   /* Conditional anti-stiction outer integral [1/s^2] (0..20, 0 bypasses). */
    bool shape_accel_ff;               /* Opt in to 40 ms smoothing and 60% of slew for accel FF. */
} YawVelCascadeConfig_s;

typedef struct
{
    double world_angle_rad;      /* Unwrapped inertial yaw angle [rad]. */
    float world_rate_rad_s;      /* Inertial Z-axis angular rate [rad/s]. */
    float mechanical_rad;        /* Calibrated joint encoder angle [rad]. */
    float joint_velocity_rad_s;  /* Encoder-derived joint yaw rate [rad/s]. */
    float age_s;                 /* Monotonic age of feedback sample [s]. */
    bool valid;
} YawVelCascadeFeedback_s;

typedef struct
{
    double position_rad;         /* Continuous target world yaw angle [rad]. */
    float velocity_rad_s;        /* Target world yaw rate feedforward [rad/s]. */
    float acceleration_rad_s2;   /* Optional trajectory accel feedforward [rad/s^2]. */
    float age_s;                 /* Monotonic age of reference sample [s]. */
    bool valid;
} YawVelCascadeReference_s;

typedef enum
{
    YAW_VC_OK = 0,
    YAW_VC_BAD_ARGUMENT = 1,
    YAW_VC_BAD_CONFIG = 2,
    YAW_VC_BAD_TIMING = 3,
    YAW_VC_BAD_FEEDBACK = 4,
    YAW_VC_STALE_FEEDBACK = 5,
    YAW_VC_BAD_REFERENCE = 6,
    YAW_VC_STALE_REFERENCE = 7,
    YAW_VC_POSITION_LIMIT = 8,
    YAW_VC_VELOCITY_LIMIT = 9,
    YAW_VC_TRACKING_LIMIT = 10,
    YAW_VC_NUMERIC_FAULT = 11
} YawVelCascadeStatus_e;

enum
{
    YAW_VC_VEL_LIMITED       = 1U << 0,
    YAW_VC_SLEW_LIMITED      = 1U << 1,
    YAW_VC_SOFT_LIMIT_ACTIVE = 1U << 2
};

typedef struct
{
    float velocity_cmd_rad_s;         /* Final limited 0x1C joint velocity command [rad/s]. */
    float unconstrained_velocity_rad_s;
    double position_error_rad;        /* ref - feedback [rad]. */
    float position_term_rad_s;        /* kp_out * position_error [rad/s]. */
    float feedforward_rad_s;          /* Velocity + acceleration contributions before notch [rad/s]. */
    float base_rate_est_rad_s;        /* Filtered estimated base world Z rate [rad/s]. */
    uint32_t flags;                   /* YAW_VC_* limiting flags. */
    YawVelCascadeStatus_e status;
} YawVelCascadeOutput_s;

typedef struct
{
    YawVelCascadeConfig_s config;
    float base_rate_filtered_rad_s;
    float last_cmd_rad_s;
    float accel_ff_rad_s;             /* Shaped acceleration contribution in velocity units. */
    float notch_x1;
    float notch_x2;
    float notch_y1;
    float notch_y2;
    double ref_pos_filtered_rad;
    float integral_rad_s;
    bool initialized;
    bool base_rate_seeded;
    bool notch_seeded;
    bool ref_pos_seeded;
    YawVelCascadeStatus_e fault;
} YawVelCascade_s;

/** Returns the verified 500 Hz full-load C2 starting configuration (no hardware output). */
YawVelCascadeConfig_s YawVelCascadeDefaultBenchConfig(void);

/** True iff config fields are finite and within permitted bounds. */
bool YawVelCascadeConfigValid(const YawVelCascadeConfig_s *cfg);

/** Copies and validates cfg; fails closed on invalid input. */
bool YawVelCascadeInit(YawVelCascade_s *ctrl, const YawVelCascadeConfig_s *cfg);

/** Clears latched runtime fault, filter seed, and slew history; next step starts from 0. */
void YawVelCascadeReset(YawVelCascade_s *ctrl);

/** Projects Pitch-platform body gyro [rad/s] into world Z angular velocity [rad/s]
 * using the exact ZYX rotation row:
 *   omega_z^W = -sin(pitch)*wx + cos(pitch)*sin(roll)*wy + cos(pitch)*cos(roll)*wz.
 * Rejects non-finite inputs. */
bool YawVelCascadeEstimateWorldRate3D(float roll_rad, float pitch_rad,
                                      const float body_gyro_rad_s[3],
                                      float *world_yaw_rate_rad_s);

/** Estimates chassis world-Z yaw rate assuming a standard horizontal Pitch axis
 * orthogonal to the vertical Yaw axis:
 *   omega_base_z^W = omega_z^W - joint_yaw_rate_rad_s.
 * Validates finite joint_yaw_rate_rad_s and joint_pitch_rate_rad_s. */
bool YawVelCascadeEstimateBaseRate3D(float roll_rad, float pitch_rad,
                                     const float body_gyro_rad_s[3],
                                     float joint_yaw_rate_rad_s,
                                     float joint_pitch_rate_rad_s,
                                     float *base_yaw_rate_rad_s);

/** Executes one bounded C2 outer-loop control step. Faults latch and return exact 0
 * velocity command until explicit YawVelCascadeReset(). */
YawVelCascadeStatus_e YawVelCascadeStep(YawVelCascade_s *ctrl,
                                        const YawVelCascadeFeedback_s *fb,
                                        const YawVelCascadeReference_s *ref,
                                        float dt_s,
                                        YawVelCascadeOutput_s *out);

#ifdef __cplusplus
}
#endif

#endif /* YAW_VELOCITY_CASCADE_H */
