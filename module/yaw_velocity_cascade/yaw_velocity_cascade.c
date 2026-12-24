/** @file yaw_velocity_cascade.c
 * @brief Pure C11 implementation of the Yaw C2 (0x1C) velocity-cascade outer loop. */
#include "yaw_velocity_cascade.h"
#include <math.h>
#include <string.h>

static YawVelCascadeStatus_e LatchFault(YawVelCascade_s *ctrl,
                                        YawVelCascadeStatus_e status,
                                        YawVelCascadeOutput_s *out)
{
    if (ctrl != NULL)
    {
        ctrl->fault = status;
        ctrl->last_cmd_rad_s = 0.0f;
        ctrl->base_rate_seeded = false;
        ctrl->base_rate_filtered_rad_s = 0.0f;
    }
    if (out != NULL)
    {
        memset(out, 0, sizeof(*out));
        out->status = status;
    }
    return status;
}

YawVelCascadeConfig_s YawVelCascadeDefaultBenchConfig(void)
{
    return (YawVelCascadeConfig_s){
        .kp_out_s = YAW_VC_DEFAULT_KP_OUT_S,
        .velocity_limit_rad_s = YAW_VC_RATED_SPEED_RAD_S,
        .velocity_slew_rad_s2 = 15.0f,
        .base_rate_lpf_tau_s = 0.0f,
        .tracking_error_limit_rad = 0.5f,
        .maximum_measured_rate_rad_s = 6.0f,
        .dt_min_s = 0.001f,
        .dt_max_s = 0.010f,
        .feedback_timeout_s = 0.020f,
        .reference_timeout_s = 0.100f,
        .limit_enabled = false,
        .mechanical_min_rad = 0.0f,
        .mechanical_max_rad = 0.0f,
        .soft_margin_rad = 0.0f,
        .velocity_feedforward = true,
        .base_rate_feedforward = true
    };
}

bool YawVelCascadeConfigValid(const YawVelCascadeConfig_s *cfg)
{
    if (cfg == NULL)
    {
        return false;
    }
    bool ok = isfinite(cfg->kp_out_s) && cfg->kp_out_s > 0.0f && cfg->kp_out_s <= YAW_VC_MAX_KP_OUT_S &&
              isfinite(cfg->velocity_limit_rad_s) && cfg->velocity_limit_rad_s > 0.0f &&
              cfg->velocity_limit_rad_s <= YAW_VC_MAX_ALLOWED_SPEED_RAD_S &&
              isfinite(cfg->velocity_slew_rad_s2) && cfg->velocity_slew_rad_s2 >= 0.0f &&
              isfinite(cfg->base_rate_lpf_tau_s) && cfg->base_rate_lpf_tau_s >= 0.0f &&
              isfinite(cfg->tracking_error_limit_rad) && cfg->tracking_error_limit_rad > 0.0f &&
              isfinite(cfg->maximum_measured_rate_rad_s) && cfg->maximum_measured_rate_rad_s > 0.0f &&
              isfinite(cfg->dt_min_s) && cfg->dt_min_s > 0.0f &&
              isfinite(cfg->dt_max_s) && cfg->dt_max_s >= cfg->dt_min_s &&
              isfinite(cfg->feedback_timeout_s) && cfg->feedback_timeout_s > 0.0f &&
              isfinite(cfg->reference_timeout_s) && cfg->reference_timeout_s > 0.0f;
    if (!ok)
    {
        return false;
    }
    if (cfg->limit_enabled)
    {
        if (!isfinite(cfg->mechanical_min_rad) || !isfinite(cfg->mechanical_max_rad) ||
            !isfinite(cfg->soft_margin_rad) || cfg->soft_margin_rad < 0.0f)
        {
            return false;
        }
        if ((double)cfg->mechanical_max_rad - (double)cfg->mechanical_min_rad <= 2.0 * (double)cfg->soft_margin_rad)
        {
            return false;
        }
    }
    return true;
}

bool YawVelCascadeInit(YawVelCascade_s *ctrl, const YawVelCascadeConfig_s *cfg)
{
    if (ctrl == NULL)
    {
        return false;
    }
    memset(ctrl, 0, sizeof(*ctrl));
    if (!YawVelCascadeConfigValid(cfg))
    {
        ctrl->fault = YAW_VC_BAD_CONFIG;
        return false;
    }
    ctrl->config = *cfg;
    ctrl->initialized = true;
    ctrl->fault = YAW_VC_OK;
    return true;
}

void YawVelCascadeReset(YawVelCascade_s *ctrl)
{
    if (ctrl == NULL || !ctrl->initialized)
    {
        return;
    }
    ctrl->base_rate_filtered_rad_s = 0.0f;
    ctrl->last_cmd_rad_s = 0.0f;
    ctrl->base_rate_seeded = false;
    ctrl->fault = YAW_VC_OK;
}

bool YawVelCascadeEstimateWorldRate3D(float roll_rad, float pitch_rad,
                                      const float body_gyro_rad_s[3],
                                      float *world_yaw_rate_rad_s)
{
    if (body_gyro_rad_s == NULL || world_yaw_rate_rad_s == NULL)
    {
        return false;
    }
    if (!isfinite(roll_rad) || !isfinite(pitch_rad) ||
        !isfinite(body_gyro_rad_s[0]) || !isfinite(body_gyro_rad_s[1]) ||
        !isfinite(body_gyro_rad_s[2]))
    {
        return false;
    }
    const double sp = sin((double)pitch_rad);
    const double cp = cos((double)pitch_rad);
    const double sr = sin((double)roll_rad);
    const double cr = cos((double)roll_rad);
    const double wz = -sp * (double)body_gyro_rad_s[0] +
                      cp * sr * (double)body_gyro_rad_s[1] +
                      cp * cr * (double)body_gyro_rad_s[2];
    if (!isfinite(wz))
    {
        return false;
    }
    const float result = (float)wz;
    if (!isfinite(result))
    {
        return false;
    }
    *world_yaw_rate_rad_s = result;
    return true;
}

bool YawVelCascadeEstimateBaseRate3D(float roll_rad, float pitch_rad,
                                     const float body_gyro_rad_s[3],
                                     float joint_yaw_rate_rad_s,
                                     float joint_pitch_rate_rad_s,
                                     float *base_yaw_rate_rad_s)
{
    if (base_yaw_rate_rad_s == NULL ||
        !isfinite(joint_yaw_rate_rad_s) || !isfinite(joint_pitch_rate_rad_s))
    {
        return false;
    }
    float world_z = 0.0f;
    if (!YawVelCascadeEstimateWorldRate3D(roll_rad, pitch_rad, body_gyro_rad_s, &world_z))
    {
        return false;
    }
    /* Standard gimbal geometry: Yaw axis aligns with world Z, Pitch axis lies
     * in the horizontal plane orthogonal to Yaw, so qdot_pitch contributes zero
     * to world Z angular velocity. */
    const double base_z = (double)world_z - (double)joint_yaw_rate_rad_s;
    const float result = (float)base_z;
    if (!isfinite(result))
    {
        return false;
    }
    *base_yaw_rate_rad_s = result;
    return true;
}

YawVelCascadeStatus_e YawVelCascadeStep(YawVelCascade_s *ctrl,
                                        const YawVelCascadeFeedback_s *fb,
                                        const YawVelCascadeReference_s *ref,
                                        float dt_s,
                                        YawVelCascadeOutput_s *out)
{
    if (ctrl == NULL || out == NULL)
    {
        if (out != NULL)
        {
            memset(out, 0, sizeof(*out));
            out->status = YAW_VC_BAD_ARGUMENT;
        }
        return YAW_VC_BAD_ARGUMENT;
    }
    memset(out, 0, sizeof(*out));

    if (!ctrl->initialized || !YawVelCascadeConfigValid(&ctrl->config))
    {
        return LatchFault(ctrl, YAW_VC_BAD_CONFIG, out);
    }
    if (ctrl->fault != YAW_VC_OK)
    {
        out->status = ctrl->fault;
        return ctrl->fault;
    }

    const YawVelCascadeConfig_s *cfg = &ctrl->config;
    if (fb == NULL || !fb->valid ||
        !isfinite(fb->world_angle_rad) || !isfinite(fb->world_rate_rad_s) ||
        !isfinite(fb->mechanical_rad) || !isfinite(fb->joint_velocity_rad_s) ||
        !isfinite(fb->age_s) || fb->age_s < 0.0f)
    {
        return LatchFault(ctrl, YAW_VC_BAD_FEEDBACK, out);
    }
    if (ref == NULL || !ref->valid ||
        !isfinite(ref->position_rad) || !isfinite(ref->velocity_rad_s) ||
        !isfinite(ref->age_s) || ref->age_s < 0.0f)
    {
        return LatchFault(ctrl, YAW_VC_BAD_REFERENCE, out);
    }
    if (!isfinite(dt_s) || dt_s < cfg->dt_min_s || dt_s > cfg->dt_max_s)
    {
        return LatchFault(ctrl, YAW_VC_BAD_TIMING, out);
    }
    if (fb->age_s > cfg->feedback_timeout_s)
    {
        return LatchFault(ctrl, YAW_VC_STALE_FEEDBACK, out);
    }
    if (ref->age_s > cfg->reference_timeout_s)
    {
        return LatchFault(ctrl, YAW_VC_STALE_REFERENCE, out);
    }
    if (cfg->limit_enabled &&
        (fb->mechanical_rad <= cfg->mechanical_min_rad || fb->mechanical_rad >= cfg->mechanical_max_rad))
    {
        return LatchFault(ctrl, YAW_VC_POSITION_LIMIT, out);
    }
    if (fabsf(fb->world_rate_rad_s) > cfg->maximum_measured_rate_rad_s ||
        fabsf(fb->joint_velocity_rad_s) > cfg->maximum_measured_rate_rad_s)
    {
        return LatchFault(ctrl, YAW_VC_VELOCITY_LIMIT, out);
    }

    const double pos_err = ref->position_rad - fb->world_angle_rad;
    if (!isfinite(pos_err))
    {
        return LatchFault(ctrl, YAW_VC_NUMERIC_FAULT, out);
    }
    if (fabs(pos_err) > (double)cfg->tracking_error_limit_rad)
    {
        return LatchFault(ctrl, YAW_VC_TRACKING_LIMIT, out);
    }

    const double base_raw = (double)fb->world_rate_rad_s - (double)fb->joint_velocity_rad_s;
    if (!isfinite(base_raw))
    {
        return LatchFault(ctrl, YAW_VC_NUMERIC_FAULT, out);
    }
    if (cfg->base_rate_lpf_tau_s > 0.0f)
    {
        if (!ctrl->base_rate_seeded)
        {
            ctrl->base_rate_filtered_rad_s = (float)base_raw;
            ctrl->base_rate_seeded = true;
        }
        else
        {
            const double alpha = (double)dt_s / ((double)cfg->base_rate_lpf_tau_s + (double)dt_s);
            const double filt = (double)ctrl->base_rate_filtered_rad_s +
                                alpha * (base_raw - (double)ctrl->base_rate_filtered_rad_s);
            if (!isfinite(filt))
            {
                return LatchFault(ctrl, YAW_VC_NUMERIC_FAULT, out);
            }
            ctrl->base_rate_filtered_rad_s = (float)filt;
        }
    }
    else
    {
        ctrl->base_rate_filtered_rad_s = (float)base_raw;
        ctrl->base_rate_seeded = true;
    }

    const double ff = cfg->velocity_feedforward ? (double)ref->velocity_rad_s : 0.0;
    const double base_ff = cfg->base_rate_feedforward ? (double)ctrl->base_rate_filtered_rad_s : 0.0;
    const double pos_term = (double)cfg->kp_out_s * pos_err;
    const double unconstrained = ff - base_ff + pos_term;
    if (!isfinite(unconstrained))
    {
        return LatchFault(ctrl, YAW_VC_NUMERIC_FAULT, out);
    }

    float cmd = (float)unconstrained;
    if (!isfinite(cmd))
    {
        return LatchFault(ctrl, YAW_VC_NUMERIC_FAULT, out);
    }

    uint32_t flags = 0U;
    bool soft_stop = false;
    if (cfg->limit_enabled)
    {
        const float low = cfg->mechanical_min_rad + cfg->soft_margin_rad;
        const float high = cfg->mechanical_max_rad - cfg->soft_margin_rad;
        if (fb->mechanical_rad <= low && cmd < 0.0f)
        {
            cmd = 0.0f;
            flags |= YAW_VC_SOFT_LIMIT_ACTIVE;
            soft_stop = true;
        }
        else if (fb->mechanical_rad >= high && cmd > 0.0f)
        {
            cmd = 0.0f;
            flags |= YAW_VC_SOFT_LIMIT_ACTIVE;
            soft_stop = true;
        }
    }

    if (cmd > cfg->velocity_limit_rad_s)
    {
        cmd = cfg->velocity_limit_rad_s;
        flags |= YAW_VC_VEL_LIMITED;
    }
    else if (cmd < -cfg->velocity_limit_rad_s)
    {
        cmd = -cfg->velocity_limit_rad_s;
        flags |= YAW_VC_VEL_LIMITED;
    }

    if (!soft_stop && cfg->velocity_slew_rad_s2 > 0.0f)
    {
        const float max_delta = cfg->velocity_slew_rad_s2 * dt_s;
        const float delta = cmd - ctrl->last_cmd_rad_s;
        if (delta > max_delta)
        {
            cmd = ctrl->last_cmd_rad_s + max_delta;
            flags |= YAW_VC_SLEW_LIMITED;
        }
        else if (delta < -max_delta)
        {
            cmd = ctrl->last_cmd_rad_s - max_delta;
            flags |= YAW_VC_SLEW_LIMITED;
        }
    }

    if (cmd == 0.0f)
    {
        cmd = 0.0f;
    }
    ctrl->last_cmd_rad_s = cmd;

    out->velocity_cmd_rad_s = cmd;
    out->unconstrained_velocity_rad_s = (float)unconstrained;
    out->position_error_rad = pos_err;
    out->position_term_rad_s = (float)pos_term;
    out->feedforward_rad_s = (float)ff;
    out->base_rate_est_rad_s = cfg->base_rate_feedforward ? ctrl->base_rate_filtered_rad_s : 0.0f;
    out->flags = flags;
    out->status = YAW_VC_OK;
    return YAW_VC_OK;
}
