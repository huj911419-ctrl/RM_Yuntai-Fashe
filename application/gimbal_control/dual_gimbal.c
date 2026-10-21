#include "dual_gimbal.h"
#include <math.h>
#include <string.h>

static void Stop(DualGimbal_s *g, uint32_t fault)
{
    g->status.fault |= fault;
    g->status.enabled_mask = 0U;
    g->status.needs_off = true;
    g->off_seen = false;
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        GimbalServoReset(&g->servo[i]);
        memset(&g->status.axis[i], 0, sizeof(g->status.axis[i]));
        g->status.reference[i].rate_rad_s = 0.0f;
        g->status.reference[i].acceleration_rad_s2 = 0.0f;
    }
}

void DualGimbalInhibit(DualGimbal_s *g, uint32_t fault)
{
    if (g != NULL)
    {
        Stop(g, fault);
    }
}

void DualGimbalAwaitDrives(DualGimbal_s *g, const DualGimbalFeedback_s *f)
{
    if (g == NULL || f == NULL)
    {
        return;
    }
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        GimbalTrajectoryCapture(&g->status.reference[i], f->angle_rad[i]);
        GimbalServoReset(&g->servo[i]);
        g->status.axis[i] = g->servo[i].output;
    }
}

bool DualGimbalInit(DualGimbal_s *g, const DualGimbalConfig_s *c)
{
    if (g == NULL)
    {
        return false;
    }
    memset(g, 0, sizeof(*g));
    g->status.needs_off = true;
    if (c == NULL)
    {
        Stop(g, DUAL_FAULT_CONFIG);
        return false;
    }
    g->config = *c;
    bool valid = c->hardware_confirmed && c->max_step_ms >= 1U && c->max_step_ms <= 100U &&
        c->remote_timeout_ms >= c->max_step_ms && c->remote_timeout_ms <= 1000U &&
        c->imu_timeout_ms >= c->max_step_ms && c->imu_timeout_ms <= 1000U &&
        c->motor_timeout_ms >= c->max_step_ms && c->motor_timeout_ms <= 1000U &&
        c->vision_timeout_ms >= c->max_step_ms && c->vision_timeout_ms <= 1000U &&
        c->axis[GIMBAL_PITCH].limit_enabled;
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        const DualGimbalAxisConfig_s *a = &c->axis[i];
        valid = GimbalServoInit(&g->servo[i], &a->servo) && valid;
        valid = valid && GimbalTrajectoryConfigValid(&a->trajectory) &&
            a->trajectory.max_rate_rad_s <= a->servo.rate_limit_rad_s &&
            isfinite(a->maximum_measured_rate_rad_s) && a->maximum_measured_rate_rad_s > 0.0f &&
            isfinite(a->maximum_temperature_c) && a->maximum_temperature_c > 0.0f &&
            isfinite(a->maximum_tracking_error_rad) && a->maximum_tracking_error_rad > 0.0f &&
            a->trajectory.tracking_window_rad < a->maximum_tracking_error_rad;
        if (a->limit_enabled)
        {
            valid = valid && isfinite(a->mechanical_min_rad) && isfinite(a->mechanical_max_rad) &&
                isfinite(a->soft_margin_rad) && a->soft_margin_rad > 0.0f &&
                (double)a->mechanical_max_rad - a->mechanical_min_rad > 2.0 * a->soft_margin_rad;
        }
    }
    g->configured = valid;
    if (!valid)
    {
        Stop(g, DUAL_FAULT_CONFIG);
    }
    return valid;
}

bool DualGimbalSetAttitude(DualGimbalFeedback_s *f, const AttitudeOutput_s *a,
                           uint32_t reference_id, float minimum_cos_pitch)
{
    if (f == NULL)
    {
        return false;
    }
    f->attitude_valid = false;
    if (a == NULL || !a->valid || !a->heading_valid || !a->yaw_continuous || a->fault != 0U ||
        a->state != ATTITUDE_TRACKING || !isfinite(a->roll_rad) || !isfinite(a->pitch_rad) ||
        !isfinite(a->yaw_unwrapped_rad) || !isfinite(a->gyro_rad_s[0]) ||
        !isfinite(a->gyro_rad_s[1]) || !isfinite(a->gyro_rad_s[2]) ||
        fabsf(a->pitch_rad) >= 1.5707963267948966f ||
        !isfinite(minimum_cos_pitch) || minimum_cos_pitch < 0.1f || minimum_cos_pitch > 1.0f)
    {
        return false;
    }
    double cp = cos(a->pitch_rad);
    if (cp < minimum_cos_pitch)
    {
        return false;
    }
    double sr = sin(a->roll_rad);
    double cr = cos(a->roll_rad);
    f->angle_rad[GIMBAL_YAW] = a->yaw_unwrapped_rad;
    f->angle_rad[GIMBAL_PITCH] = a->pitch_rad;
    f->rate_rad_s[GIMBAL_YAW] = (float)((sr * a->gyro_rad_s[1] + cr * a->gyro_rad_s[2]) / cp);
    f->rate_rad_s[GIMBAL_PITCH] = (float)(cr * a->gyro_rad_s[1] - sr * a->gyro_rad_s[2]);
    f->attitude_ms = a->sample_ms;
    f->reference_id = reference_id;
    f->attitude_valid = isfinite(f->rate_rad_s[0]) && isfinite(f->rate_rad_s[1]);
    return f->attitude_valid;
}

static uint32_t FeedbackFault(const DualGimbal_s *g, const DualGimbalFeedback_s *f, uint32_t now)
{
    if (f == NULL)
    {
        return DUAL_FAULT_IMU | DUAL_FAULT_MOTOR;
    }
    uint32_t fault = !f->attitude_valid || !f->installation_confirmed ||
        now - f->attitude_ms > g->config.imu_timeout_ms ? DUAL_FAULT_IMU : 0U;
    if (f->drive_ready_mask != GIMBAL_BOTH_AXES)
    {
        fault |= DUAL_FAULT_MOTOR;
    }
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        const DualGimbalAxisConfig_s *a = &g->config.axis[i];
        if (!isfinite(f->angle_rad[i]) || !isfinite(f->rate_rad_s[i]) ||
            !isfinite(f->mechanical_rad[i]) || !isfinite(f->temperature_c[i]))
        {
            fault |= DUAL_FAULT_DATA;
        }
        if (now - f->motor_ms[i] > g->config.motor_timeout_ms ||
            f->temperature_c[i] >= a->maximum_temperature_c ||
            fabsf(f->rate_rad_s[i]) > a->maximum_measured_rate_rad_s)
        {
            fault |= DUAL_FAULT_MOTOR;
        }
        if (a->limit_enabled && (f->mechanical_rad[i] <= a->mechanical_min_rad ||
                                f->mechanical_rad[i] >= a->mechanical_max_rad))
        {
            fault |= DUAL_FAULT_LIMIT;
        }
    }
    return fault;
}

static bool VisionValid(const DualGimbal_s *g, const GimbalVisionTarget_s *v,
                        const DualGimbalFeedback_s *f, uint32_t now)
{
    if (v == NULL || !v->valid || v->frame != GIMBAL_FRAME_RELATIVE_INERTIAL ||
        v->reference_id != f->reference_id || v->valid_for_ms == 0U ||
        v->valid_for_ms > g->config.vision_timeout_ms || now - v->received_ms > v->valid_for_ms ||
        (v->sample_clock_synced && now - v->sample_ms > v->valid_for_ms) ||
        v->rate_valid_mask > GIMBAL_BOTH_AXES || v->acceleration_valid_mask > GIMBAL_BOTH_AXES)
    {
        return false;
    }
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        if (!isfinite(v->angle_rad[i]) ||
            ((v->rate_valid_mask & (1U << i)) && !isfinite(v->rate_rad_s[i])) ||
            ((v->acceleration_valid_mask & (1U << i)) && !isfinite(v->acceleration_rad_s2[i])))
        {
            return false;
        }
    }
    return true;
}

static bool AxisStep(DualGimbal_s *g, unsigned i, const DualGimbalRequest_s *r,
                      const GimbalVisionTarget_s *v, const DualGimbalFeedback_s *f, float dt)
{
    if (!(r->axes & (1U << i)))
    {
        GimbalTrajectoryCapture(&g->status.reference[i], f->angle_rad[i]);
        GimbalServoReset(&g->servo[i]);
        g->status.axis[i] = g->servo[i].output;
        return true;
    }
    const DualGimbalAxisConfig_s *a = &g->config.axis[i];
    GimbalTrajectory_s *t = &g->status.reference[i];
    bool is_auto = r->mode == DUAL_GIMBAL_AUTO;
    bool velocity = is_auto && g->config.velocity_feedforward && (v->rate_valid_mask & (1U << i));
    bool acceleration = is_auto && g->config.acceleration_feedforward && (v->acceleration_valid_mask & (1U << i));
    bool ok = is_auto ? GimbalTrajectoryTrack(t, &a->trajectory, v->angle_rad[i], velocity ? v->rate_rad_s[i] : 0.0f, dt) :
                       GimbalTrajectoryManual(t, &a->trajectory, r->rate_rad_s[i], f->angle_rad[i], dt);
    if (!ok)
    {
        return false;
    }
    float lower = -a->servo.torque_limit_nm;
    float upper = a->servo.torque_limit_nm;
    if (a->limit_enabled)
    {
        /* Convert joint-relative room to a local inertial target envelope;
         * never use IMU Pitch as the mechanical encoder limit. */
        double minimum = f->angle_rad[i] + a->mechanical_min_rad + a->soft_margin_rad - f->mechanical_rad[i];
        double maximum = f->angle_rad[i] + a->mechanical_max_rad - a->soft_margin_rad - f->mechanical_rad[i];
        if (t->angle_rad < minimum || t->angle_rad > maximum)
        {
            t->angle_rad = fmin(maximum, fmax(minimum, t->angle_rad));
            t->rate_rad_s = 0.0f;
            t->acceleration_rad_s2 = 0.0f;
        }
        if (f->mechanical_rad[i] <= a->mechanical_min_rad + a->soft_margin_rad)
        {
            lower = 0.0f;
        }
        if (f->mechanical_rad[i] >= a->mechanical_max_rad - a->soft_margin_rad)
        {
            upper = 0.0f;
        }
    }
    GimbalServoInput_s input =
    {
        .target_rad = t->angle_rad, .measured_rad = f->angle_rad[i],
        .measured_rate_rad_s = f->rate_rad_s[i], .reference_rate_rad_s = t->rate_rad_s,
        .reference_accel_rad_s2 = acceleration ? v->acceleration_rad_s2[i] : t->acceleration_rad_s2,
        .gravity_angle_rad = (float)f->angle_rad[i], .minimum_torque_nm = lower,
        .maximum_torque_nm = upper, .dt_s = dt,
        .velocity_feedforward = g->config.velocity_feedforward,
        /* The planner derivative is locally timed and bounded even when the
         * existing vision packet provides no acceleration field. */
        .acceleration_feedforward = g->config.acceleration_feedforward
    };
    if (!GimbalServoStep(&g->servo[i], &input))
    {
        return false;
    }
    g->status.axis[i] = g->servo[i].output;
    return true;
}

bool DualGimbalStep(DualGimbal_s *g, const DualGimbalRequest_s *r,
                    const GimbalVisionTarget_s *v, const DualGimbalFeedback_s *f, uint32_t now)
{
    if (g == NULL)
    {
        return false;
    }
    uint32_t elapsed = g->have_step ? now - g->last_ms : 0U;
    bool timing = !g->have_step || (elapsed > 0U && elapsed <= g->config.max_step_ms);
    g->have_step = true;
    g->last_ms = now;
    g->status.sample_ms = now;
    if (!g->configured)
    {
        Stop(g, DUAL_FAULT_CONFIG);
        return false;
    }
    uint32_t fault = FeedbackFault(g, f, now);
    if (r == NULL || !r->valid || r->axes == 0U || r->axes > GIMBAL_BOTH_AXES ||
        (unsigned)r->mode > DUAL_GIMBAL_AUTO || now - r->received_ms > g->config.remote_timeout_ms)
    {
        Stop(g, fault | DUAL_FAULT_REMOTE);
        return false;
    }
    bool centered = r->centered;
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        centered = centered && r->rate_rad_s[i] == 0.0f;
        if (!isfinite(r->rate_rad_s[i]) || fabsf(r->rate_rad_s[i]) > g->config.axis[i].trajectory.max_rate_rad_s)
        {
            fault |= DUAL_FAULT_DATA;
        }
    }
    if (!timing)
    {
        fault |= DUAL_FAULT_TIMING;
    }
    bool change_axes = g->previous_axes != 0U && g->previous_axes != r->axes;
    bool change_mode = g->previous_mode != r->mode;
    g->previous_axes = r->axes;
    g->previous_mode = r->mode;
    g->status.mode = r->mode;
    if (r->stop_requested || change_axes)
    {
        Stop(g, 0U);
    }
    if (r->mode == DUAL_GIMBAL_OFF)
    {
        Stop(g, fault);
        if (fault == 0U && centered)
        {
            g->status.fault = 0U;
            g->off_seen = true;
            g->status.needs_off = false;
        }
        return false;
    }
    if (fault != 0U)
    {
        Stop(g, fault);
        return false;
    }
    if (g->status.fault != 0U || g->status.needs_off)
    {
        return false;
    }
    if (g->status.enabled_mask && f->reference_id != g->reference_id)
    {
        Stop(g, DUAL_FAULT_REFERENCE);
        return false;
    }
    if (r->mode == DUAL_GIMBAL_AUTO && !VisionValid(g, v, f, now))
    {
        Stop(g, DUAL_FAULT_VISION);
        return false;
    }
    if (!g->status.enabled_mask || change_mode)
    {
        if ((!g->status.enabled_mask && !g->off_seen) || !centered)
        {
            Stop(g, 0U);
            return false;
        }
        g->off_seen = false;
        g->reference_id = f->reference_id;
        for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
        {
            GimbalTrajectoryCapture(&g->status.reference[i], f->angle_rad[i]);
            GimbalServoReset(&g->servo[i]);
            g->status.axis[i] = g->servo[i].output;
        }
        g->status.enabled_mask = r->axes;
        /* Entry cycle has no historical integral/target; capture before moving. */
        return true;
    }
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        double error = g->status.reference[i].angle_rad - f->angle_rad[i];
        if ((r->axes & (1U << i)) && (!isfinite(error) || fabs(error) > g->config.axis[i].maximum_tracking_error_rad))
        {
            Stop(g, DUAL_FAULT_TRACKING);
            return false;
        }
        if (!AxisStep(g, i, r, v, f, (float)elapsed * 0.001f))
        {
            Stop(g, DUAL_FAULT_DATA);
            return false;
        }
    }
    return true;
}
