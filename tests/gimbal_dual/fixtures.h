#ifndef GIMBAL_DUAL_TEST_FIXTURES_H
#define GIMBAL_DUAL_TEST_FIXTURES_H
#include "dual_gimbal.h"

/* Synthetic model parameters ONLY. Never include this file in firmware. */
static inline DualGimbalConfig_s TestConfig(void)
{
    DualGimbalConfig_s c =
    {
        .max_step_ms = 10U, .remote_timeout_ms = 100U, .imu_timeout_ms = 20U,
        .motor_timeout_ms = 50U, .vision_timeout_ms = 80U,
        .hardware_confirmed = true, .velocity_feedforward = true
    };
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        c.axis[i] = (DualGimbalAxisConfig_s)
        {
            .servo = {.angle_kp_s = 8.0f, .rate_kp_nm_s = 0.12f, .rate_ki_nm = 0.8f,
                      .integral_limit_nm = 0.2f, .torque_limit_nm = 0.5f, .rate_limit_rad_s = 3.0f},
            .trajectory = {.max_rate_rad_s = 2.0f, .acceleration_rad_s2 = 5.0f,
                           .deceleration_rad_s2 = 10.0f, .tracking_window_rad = 0.4f},
            .limit_enabled = i == GIMBAL_PITCH, .mechanical_min_rad = -1.0f,
            .mechanical_max_rad = 1.0f, .soft_margin_rad = 0.1f,
            .maximum_measured_rate_rad_s = 10.0f, .maximum_temperature_c = 70.0f,
            .maximum_tracking_error_rad = 3.0f
        };
    }
    return c;
}

static inline DualGimbalFeedback_s TestFeedback(uint32_t now)
{
    return (DualGimbalFeedback_s)
    {
        .temperature_c = {25.0f, 25.0f}, .attitude_ms = now, .motor_ms = {now, now},
        .reference_id = 7U, .drive_ready_mask = 3U,
        .attitude_valid = true, .installation_confirmed = true
    };
}
#endif
