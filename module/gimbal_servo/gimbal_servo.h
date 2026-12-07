/** @file gimbal_servo.h
 * @brief Instance-owned joint torque servo with angle P, rate PI and feedforward. */
#ifndef GIMBAL_SERVO_H
#define GIMBAL_SERVO_H

#include <stdbool.h>

typedef struct
{
    bool enabled;
    float gain_nm;       /* Signed, measured at the controlled joint. */
    float offset_rad;
    float limit_nm;      /* Separate from the complete actuator limit. */
} GimbalGravityConfig_s;

typedef struct
{
    float angle_kp_s;            /* 1/s, strictly positive. */
    float rate_kp_nm_s;          /* Nm*s/rad, strictly positive. */
    float rate_ki_nm;            /* Nm/rad, nonnegative; zero disables integration. */
    float integral_limit_nm;
    float torque_limit_nm;       /* Allowed joint torque, NOT protocol TMAX. */
    float rate_limit_rad_s;
    float feedback_cutoff_hz;    /* 0 bypasses the optional one-pole rate filter. */
    float inertia_kg_m2;
    bool inertia_enabled;
    GimbalGravityConfig_s gravity;
} GimbalServoConfig_s;

typedef struct
{
    double target_rad;
    double measured_rad;        /* Same continuous coordinate; no modulo wrap. */
    float measured_rate_rad_s;
    float reference_rate_rad_s;  /* Desired trajectory derivative, not body gyro Z. */
    float reference_accel_rad_s2;
    float gravity_angle_rad;    /* Physical elevation, separately calibrated. */
    float minimum_torque_nm;    /* Final directional safety envelope. */
    float maximum_torque_nm;
    float dt_s;                 /* (0, 0.1], caller checks timestamps. */
    bool velocity_feedforward;
    bool acceleration_feedforward;
} GimbalServoInput_s;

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
    bool saturated;
} GimbalServoOutput_s;
#endif

typedef struct
{
    GimbalServoConfig_s config;
    GimbalServoOutput_s output;
    bool configured;
    bool have_rate;
} GimbalServo_s;

/** Single owner, copied config, SI units, no hardware access. Angle P + rate PI.
 * Positive joint torque must increase measured angle. Config is not motor tuning.
 * Reset on OFF, faults and source/reference changes; never call concurrently. */
bool GimbalServoInit(GimbalServo_s *servo, const GimbalServoConfig_s *config);
void GimbalServoReset(GimbalServo_s *servo);
/** False clears all output/integrator/filter state. Caller must revoke enable.
 * Conditional integration uses the final envelope AFTER gravity/inertia terms. */
bool GimbalServoStep(GimbalServo_s *servo, const GimbalServoInput_s *input);

#endif
