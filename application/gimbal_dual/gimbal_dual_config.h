#ifndef GIMBAL_DUAL_CONFIG_H
#define GIMBAL_DUAL_CONFIG_H

#include "dual_gimbal.h"

/* Pitch DM4310 MIT wire full scales supplied for this project. The encoder
 * reference, mechanical travel, load and allowable torque are unmeasured. */
#define GIMBAL_PITCH_MIT_PMAX_RAD  12.5f
#define GIMBAL_PITCH_MIT_VMAX_RAD_S 30.0f
#define GIMBAL_PITCH_MIT_TMAX_NM    10.0f

/** Production dual-axis configuration entry. Intentionally UNCOMMISSIONED:
 * no guessed gains, mechanical travel, torque budget or motor configuration.
 * Fill axis[Yaw/Pitch] independently from hardware-profile.json and tests;
 * then confirm hardware. Switching this flag alone still fails validation.
 * Used by the dual-axis production hardware profile. */
static inline DualGimbalConfig_s GimbalDualUncommissionedConfig(void)
{
    DualGimbalConfig_s config =
    {
        .hardware_confirmed = false,
        .max_step_ms = 10U,
        .remote_timeout_ms = 100U,
        .imu_timeout_ms = 20U,
        .motor_timeout_ms = 100U,
        .vision_timeout_ms = 100U,
        .velocity_feedforward = false,
        .acceleration_feedforward = false
    };
    config.axis[GIMBAL_PITCH].limit_enabled = true;
    return config;
}

#endif
