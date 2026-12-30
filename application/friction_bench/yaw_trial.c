/** @file yaw_trial.c
 * @brief Pure-C11, strictly fenced (+/-30 deg) autonomous Yaw pulse/center engine. */
#include "yaw_trial.h"

#include <math.h>
#include <string.h>

void YawTrialInit(YawTrial_s *t)
{
    if (t == NULL)
    {
        return;
    }
    memset(t, 0, sizeof(*t));
}

void YawTrialSetAnchor(YawTrial_s *t, double yaw_imu_rad)
{
    if (t == NULL || !isfinite(yaw_imu_rad))
    {
        return;
    }
    t->anchor_yaw_rad = yaw_imu_rad;
    t->anchor_valid = true;
    t->state = YAW_TRIAL_IDLE;
    t->last_abort = YAW_TRIAL_ABORT_NONE;
}

bool YawTrialStartPulse(YawTrial_s *t, double yaw_imu_rad, int16_t ch0_milli,
                        uint32_t move_ms, uint32_t now_ms)
{
    if (t == NULL || !isfinite(yaw_imu_rad))
    {
        return false;
    }
    int32_t abs_ch0 = ch0_milli < 0 ? -(int32_t)ch0_milli : (int32_t)ch0_milli;
    if (abs_ch0 < YAW_TRIAL_MIN_CH0 || abs_ch0 > YAW_TRIAL_MAX_CH0 ||
        move_ms < YAW_TRIAL_MIN_MOVE_MS || move_ms > YAW_TRIAL_MAX_MOVE_MS)
    {
        return false;
    }
    if (!t->anchor_valid)
    {
        t->anchor_yaw_rad = yaw_imu_rad;
        t->anchor_valid = true;
    }
    double offset = yaw_imu_rad - t->anchor_yaw_rad;
    /* In friction_bench, direction[YAW] == -1, so ch0 > 0 commands -yaw. */
    double yaw_dir = (ch0_milli > 0) ? -1.0 : 1.0;
    if (fabs(offset) >= (double)YAW_TRIAL_HARD_FENCE_RAD)
    {
        t->last_abort = YAW_TRIAL_ABORT_FENCE;
        return false;
    }
    if (offset * yaw_dir > 0.0 && fabs(offset) >= (double)YAW_TRIAL_SOFT_FENCE_RAD)
    {
        t->last_abort = YAW_TRIAL_ABORT_FENCE;
        return false;
    }
    t->pulse_ch0_milli = ch0_milli;
    t->move_ms = move_ms;
    t->start_ms = now_ms;
    t->last_abort = YAW_TRIAL_ABORT_NONE;
    t->state = YAW_TRIAL_PULSE_MOVE;
    return true;
}

bool YawTrialStartCenter(YawTrial_s *t, double yaw_imu_rad, uint32_t now_ms)
{
    if (t == NULL || !t->anchor_valid || !isfinite(yaw_imu_rad))
    {
        return false;
    }
    double offset = yaw_imu_rad - t->anchor_yaw_rad;
    if (fabs(offset) >= (double)YAW_TRIAL_HARD_FENCE_RAD)
    {
        t->last_abort = YAW_TRIAL_ABORT_FENCE;
        return false;
    }
    t->start_ms = now_ms;
    t->last_abort = YAW_TRIAL_ABORT_NONE;
    t->state = YAW_TRIAL_CENTERING;
    return true;
}

void YawTrialStop(YawTrial_s *t)
{
    if (t == NULL)
    {
        return;
    }
    if (t->state != YAW_TRIAL_IDLE)
    {
        t->last_abort = YAW_TRIAL_ABORT_STOP_CMD;
    }
    t->state = YAW_TRIAL_IDLE;
    t->pulse_ch0_milli = 0;
    t->move_ms = 0U;
}

static bool Abort(YawTrial_s *t, YawTrialAbort_e reason, float *out)
{
    t->state = YAW_TRIAL_IDLE;
    t->pulse_ch0_milli = 0;
    t->move_ms = 0U;
    t->last_abort = reason;
    *out = 0.0f;
    return false;
}

bool YawTrialStep(YawTrial_s *t, uint32_t now_ms, double yaw_imu_rad,
                  bool rc_valid, bool phys_centered, bool yaw_armed,
                  bool any_fault, float *virtual_ch0_out)
{
    if (virtual_ch0_out == NULL)
    {
        return false;
    }
    *virtual_ch0_out = 0.0f;
    if (t == NULL || t->state == YAW_TRIAL_IDLE)
    {
        return false;
    }
    if (!rc_valid)
    {
        return Abort(t, YAW_TRIAL_ABORT_REMOTE_LOST, virtual_ch0_out);
    }
    if (!phys_centered)
    {
        return Abort(t, YAW_TRIAL_ABORT_MANUAL_OVERRIDE, virtual_ch0_out);
    }
    if (any_fault)
    {
        return Abort(t, YAW_TRIAL_ABORT_FAULT, virtual_ch0_out);
    }
    if (!yaw_armed)
    {
        return Abort(t, YAW_TRIAL_ABORT_NOT_ARMED, virtual_ch0_out);
    }
    if (!t->anchor_valid || !isfinite(yaw_imu_rad))
    {
        return Abort(t, YAW_TRIAL_ABORT_FAULT, virtual_ch0_out);
    }
    double offset = yaw_imu_rad - t->anchor_yaw_rad;
    if (fabs(offset) >= (double)YAW_TRIAL_HARD_FENCE_RAD)
    {
        return Abort(t, YAW_TRIAL_ABORT_FENCE, virtual_ch0_out);
    }

    uint32_t elapsed = now_ms - t->start_ms;
    if (t->state == YAW_TRIAL_PULSE_MOVE)
    {
        double yaw_dir = (t->pulse_ch0_milli > 0) ? -1.0 : 1.0;
        if (elapsed >= t->move_ms ||
            (offset * yaw_dir > 0.0 && fabs(offset) >= (double)YAW_TRIAL_SOFT_FENCE_RAD))
        {
            t->state = YAW_TRIAL_IDLE;
            t->pulse_ch0_milli = 0;
            t->move_ms = 0U;
            ++t->completed_count;
            *virtual_ch0_out = 0.0f;
            return false;
        }
        *virtual_ch0_out = (float)t->pulse_ch0_milli / 1000.0f;
        return true;
    }

    /* YAW_TRIAL_CENTERING: direction[YAW] == -1, so ch0 = -k * (anchor - yaw). */
    double err = t->anchor_yaw_rad - yaw_imu_rad;
    if (fabs(err) <= 0.020)
    {
        t->state = YAW_TRIAL_IDLE;
        ++t->completed_count;
        *virtual_ch0_out = 0.0f;
        return false;
    }
    if (elapsed > YAW_TRIAL_CENTER_MAX_MS)
    {
        return Abort(t, YAW_TRIAL_ABORT_TIMEOUT, virtual_ch0_out);
    }
    double ch0 = -err * 0.8;
    if (fabs(ch0) < 0.14)
    {
        ch0 = (ch0 < 0.0) ? -0.14 : 0.14;
    }
    if (ch0 > 0.32) ch0 = 0.32;
    if (ch0 < -0.32) ch0 = -0.32;
    *virtual_ch0_out = (float)ch0;
    return true;
}
