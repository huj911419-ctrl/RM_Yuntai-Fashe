#ifndef FRICTION_REMOTE_CONFIG_H
#define FRICTION_REMOTE_CONFIG_H

/* 3x3 DT7 switch matrix for MOTOR ROTOR RPM, shared by the enabled wheels.
 * DBUS values: 1=up, 3=middle, 2=down; verify S1/S2 in USB [remote_input].
 * S1 down (2):  S2 down=STOP/unlock, middle=5000, up=5500 (manual).
 * S1 middle (3): S2 down=6000, middle=6500, up=7000 (manual).
 * S1 up (1):    S2 down=5000, middle=5500, up=6000 (auto-aim mode).
 * Startup/recovery: receive (S1=down, S2=down) STOP, then select a running cell.
 * Sticks are observation only. These are bench speeds, not calibrated projectile speeds. */
#define FRICTION_REMOTE_TIMEOUT_MS 100U
#define FRICTION_REMOTE_MAX_RPM 7000.0f
#define FRICTION_REMOTE_STOP_S1 2U
#define FRICTION_REMOTE_STOP_S2 2U
#define FRICTION_REMOTE_LOW_S1 3U
#define FRICTION_REMOTE_HIGH_S1 1U
#define FRICTION_REMOTE_AUTO_AIM_S1 1U
#define FRICTION_REMOTE_GEAR_S2 {2U, 3U, 1U}
#define FRICTION_REMOTE_STOP_GROUP_RPM {0.0f, 5000.0f, 5500.0f}
#define FRICTION_REMOTE_GEAR_RPM { \
    {6000.0f, 6500.0f, 7000.0f}, \
    {5000.0f, 5500.0f, 6000.0f} }
/* Retain CH1 in the legacy FRRC log for observation, never as a control input. */
#define FRICTION_REMOTE_CHANNEL 1U
#define FRICTION_REMOTE_STICK_DIRECTION 1

#define FRICTION_REMOTE_CONFIG { \
    .timeout_ms = FRICTION_REMOTE_TIMEOUT_MS, .max_rpm = FRICTION_REMOTE_MAX_RPM, \
    .gear_rpm = FRICTION_REMOTE_GEAR_RPM, .gear_s2 = FRICTION_REMOTE_GEAR_S2, \
    .stop_s1 = FRICTION_REMOTE_STOP_S1, .low_s1 = FRICTION_REMOTE_LOW_S1, \
    .high_s1 = FRICTION_REMOTE_HIGH_S1, .channel = FRICTION_REMOTE_CHANNEL, \
    .direction = FRICTION_REMOTE_STICK_DIRECTION, \
    .stop_s2 = FRICTION_REMOTE_STOP_S2, \
    .stop_group_rpm = FRICTION_REMOTE_STOP_GROUP_RPM }

#endif
