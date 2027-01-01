#include "dual_gimbal.h"
#include "gimbal_coordinates.h"
#include <float.h>
#include <math.h>
#include <string.h>

static void ResetAxis(DualGimbal_s *g, unsigned axis)
{
    if (axis == GIMBAL_PITCH)
        gimbal_controller_reset(&g->pitch);
    else if (g->config.yaw_control_mode == GIMBAL_YAW_CTRL_VELOCITY_CASCADE)
        YawVelCascadeReset(&g->yaw_cascade);
    else
        yaw_controller_reset(&g->yaw);
    memset(&g->status.axis[axis], 0, sizeof(g->status.axis[axis]));
}

static void Stop(DualGimbal_s *g, uint32_t fault)
{
    g->status.fault |= fault;
    g->status.enabled_mask = 0U;
    g->status.needs_off = true;
    g->off_seen = false;
    g->arm_dwell_ms = 0U;
    g->prev_track_active = false;
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        ResetAxis(g, i);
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
    g->prev_track_active = false;
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        if (g->config.installed_axes & (1U << i))
            GimbalTrajectoryCapture(&g->status.reference[i], f->angle_rad[i]);
        ResetAxis(g, i);
    }
}

void DualGimbalSetTrackTarget(DualGimbal_s *g, const DualGimbalTrackTarget_s *target)
{
    if (g == NULL)
    {
        return;
    }
    if (target == NULL || !target->active)
    {
        g->track_target.active = false;
        return;
    }
    g->track_target = *target;
}

void DualGimbalSetYawSoftSpan(DualGimbal_s *g, bool enable,
                              double center_mech_rad, double half_span_rad)
{
    if (g == NULL)
    {
        return;
    }
    if (enable && isfinite(center_mech_rad) && isfinite(half_span_rad) && half_span_rad > 0.0)
    {
        g->yaw_soft_span = (DualGimbalYawSoftSpan_s){
            .enabled = true,
            .center_mech_rad = center_mech_rad,
            .half_span_rad = half_span_rad
        };
    }
    else
    {
        memset(&g->yaw_soft_span, 0, sizeof(g->yaw_soft_span));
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
        c->installed_axes != 0U && c->installed_axes <= GIMBAL_BOTH_AXES &&
        (unsigned)c->yaw_control_mode <= GIMBAL_YAW_CTRL_VELOCITY_CASCADE;
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        if (!(c->installed_axes & (1U << i)))
            continue;
        const DualGimbalAxisConfig_s *a = &c->axis[i];
        bool yaw_velocity_mode = (i == GIMBAL_YAW) &&
            (c->yaw_control_mode == GIMBAL_YAW_CTRL_VELOCITY_CASCADE);
        if (i == GIMBAL_PITCH)
        {
            GimbalConfig pitch = {.control = a->lqr, .pitch_enabled = true,
                .gravity_cos_nm = a->gravity_cos_nm, .gravity_sin_nm = a->gravity_sin_nm,
                .joint_min_rad = a->mechanical_min_rad, .joint_max_rad = a->mechanical_max_rad,
                .joint_margin_rad = a->soft_margin_rad};
            valid = gimbal_controller_init(&g->pitch, &pitch) && a->limit_enabled && valid;
        }
        else if (yaw_velocity_mode)
        {
            valid = YawVelCascadeInit(&g->yaw_cascade, &c->yaw_velocity) && valid;
            valid = valid && c->yaw_velocity.limit_enabled == a->limit_enabled;
            if (a->limit_enabled)
            {
                valid = valid &&
                    c->yaw_velocity.mechanical_min_rad == a->mechanical_min_rad &&
                    c->yaw_velocity.mechanical_max_rad == a->mechanical_max_rad &&
                    c->yaw_velocity.soft_margin_rad == a->soft_margin_rad;
            }
        }
        else
        {
            valid = yaw_controller_init(&g->yaw, &a->lqr) && valid;
        }
        float speed_cap = yaw_velocity_mode ? c->yaw_velocity.velocity_limit_rad_s : a->lqr.velocity_limit_rad_s;
        valid = valid && GimbalTrajectoryConfigValid(&a->trajectory) &&
            a->trajectory.max_rate_rad_s <= speed_cap &&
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
    f->world_yaw_rate_valid = false;
    f->world_yaw_rate_rad_s = 0.0f;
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
    f->world_yaw_rate_valid = YawVelCascadeEstimateWorldRate3D(
        a->roll_rad, a->pitch_rad, a->gyro_rad_s, &f->world_yaw_rate_rad_s);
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
    if ((f->drive_ready_mask & g->config.installed_axes) != g->config.installed_axes)
    {
        fault |= DUAL_FAULT_MOTOR;
    }
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        if (!(g->config.installed_axes & (1U << i)))
            continue;
        const DualGimbalAxisConfig_s *a = &g->config.axis[i];
        if (!isfinite(f->angle_rad[i]) || !isfinite(f->rate_rad_s[i]) ||
            !isfinite(f->mechanical_rad[i]) || !isfinite(f->joint_velocity_rad_s[i]) || !isfinite(f->temperature_c[i]))
        {
            fault |= DUAL_FAULT_DATA;
        }
        if (now - f->motor_ms[i] > g->config.motor_timeout_ms ||
            f->temperature_c[i] >= a->maximum_temperature_c ||
            fabsf(f->rate_rad_s[i]) > a->maximum_measured_rate_rad_s ||
            fabsf(f->joint_velocity_rad_s[i]) > a->maximum_measured_rate_rad_s)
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

static uint32_t AxisStep(DualGimbal_s *g, unsigned i, const DualGimbalRequest_s *r,
                         const GimbalVisionTarget_s *v, const DualGimbalFeedback_s *f, float dt)
{
    const DualGimbalAxisConfig_s *a = &g->config.axis[i];
    GimbalTrajectory_s *t = &g->status.reference[i];
    bool is_auto = r->mode == DUAL_GIMBAL_AUTO;
    bool yaw_cascade = i == GIMBAL_YAW && g->config.yaw_control_mode == GIMBAL_YAW_CTRL_VELOCITY_CASCADE;
    bool velocity = is_auto && g->config.velocity_feedforward && (v->rate_valid_mask & (1U << i));
    bool acceleration = is_auto && g->config.acceleration_feedforward && (v->acceleration_valid_mask & (1U << i));
    bool yaw_soft_active = (i == GIMBAL_YAW) && g->yaw_soft_span.enabled;
    double yaw_min = 0.0;
    double yaw_max = 0.0;
    if (yaw_soft_active)
    {
        double yaw_offset = f->angle_rad[GIMBAL_YAW] - (double)f->mechanical_rad[GIMBAL_YAW];
        yaw_min = yaw_offset + (g->yaw_soft_span.center_mech_rad - g->yaw_soft_span.half_span_rad);
        yaw_max = yaw_offset + (g->yaw_soft_span.center_mech_rad + g->yaw_soft_span.half_span_rad);
    }
    bool ok;
    if (is_auto)
    {
        double target = v->angle_rad[i];
        if (i == GIMBAL_YAW)
        {
            float near;
            if (fabs(target) > FLT_MAX || fabs(f->angle_rad[i]) > FLT_MAX ||
                !gimbal_angle_near((float)target, (float)f->angle_rad[i], &near))
                return DUAL_FAULT_DATA;
            target = near;
        }
        ok = GimbalTrajectoryTrack(t, &a->trajectory, target, velocity ? v->rate_rad_s[i] : 0.0f, dt);
    }
    else if (g->track_target.active)
    {
        double target = g->track_target.angle_rad[i];
        float rate = (g->config.velocity_feedforward &&
                      (g->track_target.rate_valid_mask & (1U << i)))
                         ? g->track_target.rate_rad_s[i]
                         : 0.0f;
        if (yaw_soft_active)
        {
            target = fmin(yaw_max, fmax(yaw_min, target));
            if ((target <= yaw_min && rate < 0.0f) || (target >= yaw_max && rate > 0.0f))
            {
                rate = 0.0f;
            }
        }
        ok = GimbalTrajectoryTrack(t, &a->trajectory, target, rate, dt);
    }
    else if (yaw_cascade && g->config.yaw_window_braking)
    {
        float req_rate = r->rate_rad_s[i];
        if (yaw_soft_active &&
            ((t->angle_rad <= yaw_min && req_rate < 0.0f) ||
             (t->angle_rad >= yaw_max && req_rate > 0.0f)))
        {
            req_rate = 0.0f;
        }
        /* Use the derivative of the unwrapped heading in the trajectory frame. */
        ok = GimbalTrajectoryManualBraked(t, &a->trajectory, req_rate,
                                          f->angle_rad[i], f->rate_rad_s[i], dt);
    }
    else
    {
        float req_rate = r->rate_rad_s[i];
        if (yaw_soft_active &&
            ((t->angle_rad <= yaw_min && req_rate < 0.0f) ||
             (t->angle_rad >= yaw_max && req_rate > 0.0f)))
        {
            req_rate = 0.0f;
        }
        ok = GimbalTrajectoryManual(t, &a->trajectory, req_rate, f->angle_rad[i], dt);
    }
    if (!ok)
    {
        return DUAL_FAULT_DATA;
    }
    if (yaw_soft_active && (t->angle_rad < yaw_min || t->angle_rad > yaw_max))
    {
        t->angle_rad = fmin(yaw_max, fmax(yaw_min, t->angle_rad));
        if ((t->angle_rad <= yaw_min && t->rate_rad_s < 0.0f) ||
            (t->angle_rad >= yaw_max && t->rate_rad_s > 0.0f))
        {
            t->rate_rad_s = 0.0f;
            t->acceleration_rad_s2 = 0.0f;
        }
    }
    float lower = -a->lqr.torque_limit_nm;
    float upper = a->lqr.torque_limit_nm;
    YawFeedback feedback = {
        .position_rad = (float)f->angle_rad[i], .velocity_rad_s = f->rate_rad_s[i],
        .age_s = (g->last_ms - f->attitude_ms) / 1000.0f, .valid = true,
        .applied_torque_nm = g->status.axis[i].torque_nm, .applied_torque_valid = true
    };
    float reference_rate = g->config.velocity_feedforward ? t->rate_rad_s : 0.0f;
    if (a->limit_enabled)
    {
        float low = a->mechanical_min_rad + a->soft_margin_rad;
        float high = a->mechanical_max_rad - a->soft_margin_rad;
        if (i == GIMBAL_PITCH && !gimbal_joint_reference_bounds(&g->pitch.config, &low, &high))
            return DUAL_FAULT_DATA;

        /* Project the encoder inset into the IMU frame. Round the endpoints
         * inward in the same float coordinates consumed by the controller. */
        double offset = (double)feedback.position_rad - f->mechanical_rad[i];
        double min_angle = offset + low;
        double max_angle = offset + high;
        float minimum = (float)min_angle;
        float maximum = (float)max_angle;
        if (minimum < min_angle) minimum = nextafterf(minimum, INFINITY);
        if (maximum > max_angle) maximum = nextafterf(maximum, -INFINITY);
        if (minimum > maximum)
            return DUAL_FAULT_DATA;
        if (t->angle_rad < minimum || t->angle_rad > maximum)
        {
            t->angle_rad = fmin(maximum, fmax(minimum, t->angle_rad));
            t->rate_rad_s = 0.0f;
            t->acceleration_rad_s2 = 0.0f;
            reference_rate = 0.0f;
        }
        /* A fixed joint boundary moves in the inertial frame with the base.
         * Limit the projected reference velocity in that same joint frame. */
        double base_rate = (double)feedback.velocity_rad_s - f->joint_velocity_rad_s[i];
        if (t->angle_rad <= minimum && reference_rate < base_rate)
        {
            reference_rate = (float)base_rate;
            if (reference_rate < base_rate) reference_rate = nextafterf(reference_rate, INFINITY);
        }
        if (t->angle_rad >= maximum && reference_rate > base_rate)
        {
            reference_rate = (float)base_rate;
            if (reference_rate > base_rate) reference_rate = nextafterf(reference_rate, -INFINITY);
        }
        if (f->mechanical_rad[i] <= low) lower = 0.0f;
        if (f->mechanical_rad[i] >= high) upper = 0.0f;
    }
    if (yaw_cascade)
    {
        float world_rate = f->world_yaw_rate_valid ? f->world_yaw_rate_rad_s : f->rate_rad_s[GIMBAL_YAW];
        YawVelCascadeFeedback_s vc_fb = {
            .world_angle_rad = f->angle_rad[GIMBAL_YAW],
            .world_rate_rad_s = world_rate,
            .mechanical_rad = f->mechanical_rad[GIMBAL_YAW],
            .joint_velocity_rad_s = f->joint_velocity_rad_s[GIMBAL_YAW],
            .age_s = (g->last_ms - f->attitude_ms) / 1000.0f,
            .valid = true
        };
        bool suppress_track_accel = !is_auto && g->track_target.active &&
                                    ((g->track_target.rate_valid_mask & (1U << GIMBAL_YAW)) == 0U);
        YawVelCascadeReference_s vc_ref = {
            .position_rad = t->angle_rad,
            .velocity_rad_s = reference_rate,
            .acceleration_rad_s2 = suppress_track_accel ? 0.0f : t->acceleration_rad_s2,
            .age_s = 0.0f,
            .valid = true
        };
        YawVelCascadeOutput_s vc_out;
        YawVelCascadeStatus_e vc_status = YawVelCascadeStep(&g->yaw_cascade, &vc_fb, &vc_ref, dt, &vc_out);
        switch (vc_status)
        {
            case YAW_VC_OK: break;
            case YAW_VC_BAD_TIMING: return DUAL_FAULT_TIMING;
            case YAW_VC_POSITION_LIMIT: return DUAL_FAULT_LIMIT;
            case YAW_VC_VELOCITY_LIMIT: return DUAL_FAULT_MOTOR;
            case YAW_VC_TRACKING_LIMIT: return DUAL_FAULT_TRACKING;
            default: return DUAL_FAULT_DATA;
        }
        g->status.axis[GIMBAL_YAW] = (GimbalServoOutput_s){
            .error_rad = vc_out.position_error_rad,
            .target_rate_rad_s = vc_ref.velocity_rad_s,
            .filtered_rate_rad_s = vc_fb.world_rate_rad_s,
            .integral_nm = 0.0f,
            .feedback_nm = 0.0f,
            .gravity_nm = 0.0f,
            .inertia_nm = 0.0f,
            .torque_nm = 0.0f,
            .velocity_cmd_rad_s = vc_out.velocity_cmd_rad_s,
            .base_rate_est_rad_s = vc_out.base_rate_est_rad_s,
            .saturated = vc_out.flags != 0U
        };
        return 0U;
    }
    YawReference reference = {
        .position_rad = (float)t->angle_rad,
        .velocity_rad_s = reference_rate,
        .acceleration_rad_s2 = g->config.acceleration_feedforward ?
            (acceleration ? v->acceleration_rad_s2[i] : t->acceleration_rad_s2) : 0.0f,
        .valid = true /* The trajectory reference was generated this cycle. */
    };
    YawStatus status;
    YawOutput output;
    float gravity = 0.0f;
    if (i == GIMBAL_YAW)
        status = yaw_controller_step(&g->yaw, &feedback, &reference, dt, &output);
    else
    {
        GimbalPose pose = {.joint_position_rad = f->mechanical_rad[i],
            .joint_velocity_rad_s = f->joint_velocity_rad_s[i], .gravity_angle_rad = feedback.position_rad,
            .age_s = fmaxf(feedback.age_s, (g->last_ms - f->motor_ms[i]) / 1000.0f), .valid = true};
        GimbalOutput pitch;
        status = gimbal_controller_step(&g->pitch, &feedback, &reference, &pose, dt, &pitch);
        output = pitch.control;
        gravity = pitch.gravity_feedforward_nm;
    }
    switch (status)
    {
        case YAW_WARMUP: /* Valid first sample; the core returns exact zero torque. */
        case YAW_OK: break;
        case YAW_BAD_TIMING: return DUAL_FAULT_TIMING;
        case YAW_POSITION_LIMIT: return DUAL_FAULT_LIMIT;
        case YAW_VELOCITY_LIMIT: return DUAL_FAULT_MOTOR;
        case YAW_TRACKING_LIMIT: return DUAL_FAULT_TRACKING;
        default: return DUAL_FAULT_DATA;
    }

    float torque = fminf(upper, fmaxf(lower, output.torque_nm));
    /* A directional limit replaces the core's command with zero. Reset its
     * integral, observer and slew history so release starts from that zero. */
    if (torque != output.torque_nm)
        ResetAxis(g, i);
    g->status.axis[i] = (GimbalServoOutput_s){
        .error_rad = output.position_error_rad, .target_rate_rad_s = reference.velocity_rad_s,
        .filtered_rate_rad_s = reference.velocity_rad_s - output.velocity_error_rad_s,
        .integral_nm = output.integral_nm, .feedback_nm = output.feedback_nm,
        .gravity_nm = gravity, .inertia_nm = status == YAW_OK ? a->lqr.inertia_kg_m2 * reference.acceleration_rad_s2 : 0.0f,
        .torque_nm = torque, .saturated = torque != output.torque_nm ||
            (output.flags & (YAW_TORQUE_LIMITED | YAW_SLEW_LIMITED)) != 0U
    };
    return 0U;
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
    g->status.boot_armed_once = g->boot_armed_once;
    if (!g->configured)
    {
        Stop(g, DUAL_FAULT_CONFIG);
        return false;
    }
    uint32_t fault = FeedbackFault(g, f, now);
    if (r == NULL || !r->valid || r->axes == 0U || (r->axes & ~g->config.installed_axes) != 0U ||
        (unsigned)r->mode > DUAL_GIMBAL_AUTO || now - r->received_ms > g->config.remote_timeout_ms)
    {
        Stop(g, fault | DUAL_FAULT_REMOTE);
        return false;
    }
    bool centered = r->centered;
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        if (!(g->config.installed_axes & (1U << i)))
            continue;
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
        g->arm_dwell_ms = 0U;
        Stop(g, fault);
        return false;
    }
    bool auto_arm_allowed =
        (g->config.auto_arm_centered_manual && !g->boot_armed_once) ||
        (g->config.auto_rearm_centered_manual && g->boot_armed_once &&
         (g->status.fault & DUAL_FAULT_CONFIG) == 0U);
    if (auto_arm_allowed &&
        r->mode == DUAL_GIMBAL_MANUAL && g->status.enabled_mask == 0U &&
        (g->status.needs_off || g->status.fault != 0U))
    {
        if (centered && !r->stop_requested)
        {
            uint32_t required_dwell_ms = g->boot_armed_once ? 500U : 300U;
            uint32_t step = elapsed > 0U ? elapsed : 1U;
            if (g->arm_dwell_ms < required_dwell_ms)
            {
                g->arm_dwell_ms += step;
            }
            if (g->arm_dwell_ms >= required_dwell_ms)
            {
                g->status.fault = 0U;
                g->status.needs_off = false;
                g->off_seen = true;
                g->boot_armed_once = true;
                g->status.boot_armed_once = true;
                g->arm_dwell_ms = 0U;
            }
            else
            {
                return false;
            }
        }
        else
        {
            g->arm_dwell_ms = 0U;
            return false;
        }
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
        DualGimbalAwaitDrives(g, f);
        g->status.enabled_mask = r->axes;
        /* Entry cycle has no historical integral/target; capture before moving. */
        return true;
    }
    if (r->mode == DUAL_GIMBAL_MANUAL && g->status.enabled_mask != 0U)
    {
        if (g->prev_track_active && !g->track_target.active)
        {
            for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
            {
                if (r->axes & (1U << i))
                {
                    GimbalTrajectoryCapture(&g->status.reference[i], f->angle_rad[i]);
                }
            }
        }
        g->prev_track_active = g->track_target.active;
    }
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        if (!(r->axes & (1U << i)))
            continue;
        double error = g->status.reference[i].angle_rad - f->angle_rad[i];
        if (!isfinite(error) || fabs(error) > g->config.axis[i].maximum_tracking_error_rad)
        {
            Stop(g, DUAL_FAULT_TRACKING);
            return false;
        }
        uint32_t axis_fault = AxisStep(g, i, r, v, f, (float)elapsed / 1000.0f);
        if (axis_fault != 0U)
        {
            Stop(g, axis_fault);
            return false;
        }
    }
    return true;
}
