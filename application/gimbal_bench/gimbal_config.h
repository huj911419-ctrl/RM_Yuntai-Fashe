#ifndef GIMBAL_BENCH_CONFIG_H
#define GIMBAL_BENCH_CONFIG_H

/* Proven reference: CtrBoard-H7_CAN/User/dm_motor.* and User/dbus.*.
 * CAN1 / UART5 are bound only in bsp/gimbal_port, not in portable modules. */
#define GIMBAL_YAW_ESC_ID 0x000U
#define GIMBAL_YAW_CHANNEL 0U
#define GIMBAL_CENTER_CHANNEL 1U
/* zimiao DT7 mapping: S1=left, S2=right; wire up=1, middle=3, down=2.
 * S2 HOLD is recognized but unavailable until a validated angle loop is composed. */
#define GIMBAL_REMOTE_OFF_S2 2U
#define GIMBAL_REMOTE_HOLD_S2 3U
#define GIMBAL_REMOTE_MANUAL_S2 1U
/* This sign maps the stick to DM motor speed, not zimiao's INS coordinate. */
#define GIMBAL_YAW_DIRECTION 1
#if GIMBAL_YAW_DIRECTION != 1 && GIMBAL_YAW_DIRECTION != -1
#error "GIMBAL_YAW_DIRECTION must be the integer +1 or -1"
#endif
#define GIMBAL_CONTROL_PERIOD_MS 2U
#define GIMBAL_REMOTE_TIMEOUT_MS 100U
#define GIMBAL_LOG_PERIOD_MS 200U
#define GIMBAL_MAX_RATE_RAD_S 1.0f
#define GIMBAL_STICK_DEADBAND (80.0f / DBUS_CHANNEL_SPAN)

#define GIMBAL_REMOTE_CONFIG                            \
{                                                       \
    .timeout_ms = GIMBAL_REMOTE_TIMEOUT_MS,             \
    .max_rate_rad_s = GIMBAL_MAX_RATE_RAD_S,            \
    .deadband = GIMBAL_STICK_DEADBAND,                  \
    .yaw_channel = GIMBAL_YAW_CHANNEL,                  \
    .center_channel = GIMBAL_CENTER_CHANNEL,            \
    .off_s2_value = GIMBAL_REMOTE_OFF_S2,               \
    .hold_s2_value = GIMBAL_REMOTE_HOLD_S2,             \
    .manual_s2_value = GIMBAL_REMOTE_MANUAL_S2,         \
    .axis_mask_s1 = {GIMBAL_REMOTE_AXIS_YAW,            \
                     GIMBAL_REMOTE_AXIS_BOTH,           \
                     GIMBAL_REMOTE_AXIS_PITCH},         \
    .yaw_direction = GIMBAL_YAW_DIRECTION               \
}

/* Initial commissioning values, not tuned performance claims. Rates here are
 * MOTOR-side rad/s; adjust mapping if a transmission is added. */
#define GIMBAL_YAW_RATE_CONFIG                          \
{                                                       \
    .max_rate_rad_s = GIMBAL_MAX_RATE_RAD_S,            \
    .acceleration_rad_s2 = 2.0f,                        \
    .max_step_ms = 10U                                  \
}

#define GIMBAL_DM_CONFIG                                \
{                                                       \
    .esc_id = GIMBAL_YAW_ESC_ID,                        \
    .max_rate_rad_s = GIMBAL_MAX_RATE_RAD_S,            \
    .position_range_rad = 12.5f,                        \
    .velocity_range_rad_s = 30.0f,                      \
    .torque_range_nm = 10.0f,                           \
    .max_temperature_c = 70U,                           \
    .power_up_ms = 2000U,                               \
    .setup_timeout_ms = 3000U,                          \
    .feedback_timeout_ms = 100U,                        \
    .command_period_ms = 10U                            \
}

#endif
