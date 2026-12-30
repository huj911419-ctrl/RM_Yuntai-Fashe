/** @file yaw_trial.h
 * @brief Pure-C11, strictly fenced (+/-30 deg) autonomous Yaw pulse/center engine. */
#ifndef YAW_TRIAL_H
#define YAW_TRIAL_H

#include <stdbool.h>
#include <stdint.h>

#define YAW_TRIAL_SOFT_FENCE_RAD 0.48f  /* 27.5 deg soft stop for pulse end */
#define YAW_TRIAL_HARD_FENCE_RAD 0.52f  /* 29.8 deg hard abort (< 30 deg) */
#define YAW_TRIAL_MIN_CH0        150    /* milli [-1000..1000] */
#define YAW_TRIAL_MAX_CH0        650
#define YAW_TRIAL_MIN_MOVE_MS    60U
#define YAW_TRIAL_MAX_MOVE_MS    600U
#define YAW_TRIAL_CENTER_MAX_MS  2500U

typedef enum
{
    YAW_TRIAL_IDLE = 0,
    YAW_TRIAL_PULSE_MOVE = 1,
    YAW_TRIAL_CENTERING = 2
} YawTrialState_e;

typedef enum
{
    YAW_TRIAL_ABORT_NONE = 0,
    YAW_TRIAL_ABORT_MANUAL_OVERRIDE = 1,
    YAW_TRIAL_ABORT_REMOTE_LOST = 2,
    YAW_TRIAL_ABORT_NOT_ARMED = 3,
    YAW_TRIAL_ABORT_FAULT = 4,
    YAW_TRIAL_ABORT_FENCE = 5,
    YAW_TRIAL_ABORT_TIMEOUT = 6,
    YAW_TRIAL_ABORT_STOP_CMD = 7
} YawTrialAbort_e;

typedef struct
{
    YawTrialState_e state;
    YawTrialAbort_e last_abort;
    bool anchor_valid;
    double anchor_yaw_rad;
    uint32_t start_ms;
    uint32_t move_ms;
    int16_t pulse_ch0_milli;
    uint32_t completed_count;
} YawTrial_s;

void YawTrialInit(YawTrial_s *t);
void YawTrialSetAnchor(YawTrial_s *t, double yaw_imu_rad);
bool YawTrialStartPulse(YawTrial_s *t, double yaw_imu_rad, int16_t ch0_milli,
                        uint32_t move_ms, uint32_t now_ms);
bool YawTrialStartCenter(YawTrial_s *t, double yaw_imu_rad, uint32_t now_ms);
void YawTrialStop(YawTrial_s *t);
/** Returns true when autonomous virtual ch0 should override physical centered ch0. */
bool YawTrialStep(YawTrial_s *t, uint32_t now_ms, double yaw_imu_rad,
                  bool rc_valid, bool phys_centered, bool yaw_armed,
                  bool any_fault, float *virtual_ch0_out);

#endif
