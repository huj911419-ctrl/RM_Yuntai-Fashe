/** @file pitch_aim_core.h
 * @brief Portable single-owner Pitch barrel-pointing core for friction_bench.
 *        Zero HAL/RTOS/BSP dependencies; uses encoder-domain feedback with
 *        gimbal_trajectory and gimbal_controller (LQR + gravity + optional ESO). */
#ifndef PITCH_AIM_CORE_H
#define PITCH_AIM_CORE_H

#include "gimbal_controller.h"
#include "gimbal_trajectory.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    PITCH_AIM_FAULT_CONFIG   = 1U << 0,
    PITCH_AIM_FAULT_REMOTE   = 1U << 1,
    PITCH_AIM_FAULT_MOTOR    = 1U << 2,
    PITCH_AIM_FAULT_TIMING   = 1U << 3,
    PITCH_AIM_FAULT_LIMIT    = 1U << 4,
    PITCH_AIM_FAULT_TRACKING = 1U << 5,
    PITCH_AIM_FAULT_TEMP     = 1U << 6,
    PITCH_AIM_FAULT_DATA     = 1U << 7,
    PITCH_AIM_FAULT_USB_OFF  = 1U << 8
} PitchAimFault_e;

typedef enum
{
    PITCH_AIM_DISARMED = 0,
    PITCH_AIM_STARTING,
    PITCH_AIM_ACTIVE,
    PITCH_AIM_FAULT
} PitchAimState_e;

typedef struct
{
    GimbalConfig controller;
    GimbalTrajectoryConfig_s trajectory;
    float stick_deadband;
    float stick_expo;
    int8_t stick_direction;
    float max_measured_rate_rad_s;
    float max_temperature_c;
    float max_tracking_error_rad;
    uint32_t arm_dwell_ms;
    uint32_t max_step_ms;
    uint32_t feedback_timeout_ms;
    bool output_enabled;
} PitchAimCoreConfig_s;

typedef struct
{
    float joint_rad;
    float joint_rate_rad_s;
    float temperature_c;
    uint32_t motor_ms;
    bool feedback_valid;
    bool drive_available;
    bool drive_running;
    float stick_raw;
    bool remote_online;
    bool s1_is_stop;
    float usb_target_rad;
    bool usb_target_active;
} PitchAimInput_s;

typedef struct
{
    float torque_nm;
    float target_rad;
    float target_rate_rad_s;
    float gravity_nm;
    float feedback_nm;
    float integral_nm;
    uint32_t fault;
    uint32_t active_fault;
    uint32_t arm_dwell_ms;
    PitchAimState_e state;
    bool enable;
    bool saturated;
    bool stick_centered;
    bool usb_inhibited;
    bool usb_mode;
} PitchAimOutput_s;

typedef struct
{
    float k_position;
    float k_velocity;
    float k_integral;
    float gravity_cos_nm;
    float gravity_sin_nm;
} PitchAimGains_s;

typedef struct
{
    PitchAimCoreConfig_s config;
    GimbalController controller;
    GimbalTrajectory_s trajectory;
    PitchAimOutput_s output;
    uint32_t last_ms;
    uint32_t arm_dwell_ms;
    float last_torque_nm;
    bool have_step;
    bool configured;
    bool armed;
    bool usb_armed;
    bool usb_inhibited;
} PitchAimCore_s;

bool PitchAimCoreInit(PitchAimCore_s *core, const PitchAimCoreConfig_s *config);
void PitchAimCoreStep(PitchAimCore_s *core, const PitchAimInput_s *in,
                      uint32_t now_ms, PitchAimOutput_s *out);
void PitchAimCoreInhibit(PitchAimCore_s *core, uint32_t fault, bool usb_inhibit);
void PitchAimCoreClearUsbInhibit(PitchAimCore_s *core);
bool PitchAimCoreSetGains(PitchAimCore_s *core, const PitchAimGains_s *gains);

#endif
