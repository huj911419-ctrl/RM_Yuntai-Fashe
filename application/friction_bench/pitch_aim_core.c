#include "pitch_aim_core.h"
#include "pitch_aim_config.h"
#include <float.h>
#include <math.h>
#include <string.h>

static void Disarm(PitchAimCore_s *core, uint32_t fault, PitchAimState_e state)
{
    core->armed = false;
    core->usb_armed = false;
    core->arm_dwell_ms = 0U;
    core->last_torque_nm = 0.0f;
    core->output.fault |= fault;
    core->output.enable = false;
    core->output.usb_mode = false;
    core->output.torque_nm = 0.0f;
    core->output.target_rate_rad_s = 0.0f;
    core->output.gravity_nm = 0.0f;
    core->output.feedback_nm = 0.0f;
    core->output.integral_nm = 0.0f;
    core->output.saturated = false;
    core->output.arm_dwell_ms = 0U;
    core->output.state = state;
    core->trajectory.rate_rad_s = 0.0f;
    core->trajectory.acceleration_rad_s2 = 0.0f;
    gimbal_controller_reset(&core->controller);
}

static bool CoreConfigValid(const PitchAimCoreConfig_s *c)
{
    float unused = 0.0f;
    if (c == NULL || !c->controller.pitch_enabled || !gimbal_config_valid(&c->controller) ||
        !GimbalTrajectoryConfigValid(&c->trajectory) ||
        !GimbalStickCurve(0.0f, c->stick_deadband, c->stick_expo, &unused) ||
        (c->stick_direction != 1 && c->stick_direction != -1))
    {
        return false;
    }
    return isfinite(c->max_measured_rate_rad_s) && c->max_measured_rate_rad_s > 0.0f &&
           isfinite(c->max_temperature_c) && c->max_temperature_c > 0.0f &&
           isfinite(c->max_tracking_error_rad) && c->max_tracking_error_rad > 0.0f &&
           c->trajectory.max_rate_rad_s <= c->controller.control.velocity_limit_rad_s &&
           c->trajectory.tracking_window_rad < c->max_tracking_error_rad &&
           c->arm_dwell_ms > 0U && c->arm_dwell_ms <= 5000U &&
           c->max_step_ms >= 1U && c->max_step_ms <= 100U &&
           c->feedback_timeout_ms >= c->max_step_ms && c->feedback_timeout_ms <= 1000U;
}

bool PitchAimCoreInit(PitchAimCore_s *core, const PitchAimCoreConfig_s *config)
{
    if (core == NULL)
    {
        return false;
    }
    memset(core, 0, sizeof(*core));
    if (config == NULL)
    {
        core->output.fault = PITCH_AIM_FAULT_CONFIG;
        core->output.state = PITCH_AIM_FAULT;
        return false;
    }
    core->config = *config;
    if (!CoreConfigValid(config) || !gimbal_controller_init(&core->controller, &config->controller))
    {
        core->configured = false;
        core->output.fault = PITCH_AIM_FAULT_CONFIG;
        core->output.state = PITCH_AIM_FAULT;
        return false;
    }
    core->configured = true;
    core->output.state = PITCH_AIM_DISARMED;
    return true;
}

static uint32_t EvaluateInputFaults(const PitchAimCore_s *core, const PitchAimInput_s *in,
                                    uint32_t now_ms, bool timing_ok, bool require_remote)
{
    uint32_t fault = 0U;
    if (require_remote && !in->remote_online)
    {
        fault |= PITCH_AIM_FAULT_REMOTE;
    }
    if (!in->feedback_valid || !in->drive_available ||
        now_ms - in->motor_ms > core->config.feedback_timeout_ms)
    {
        fault |= PITCH_AIM_FAULT_MOTOR;
    }
    if (!isfinite(in->joint_rad) || !isfinite(in->joint_rate_rad_s) ||
        !isfinite(in->temperature_c) || (in->remote_online && !isfinite(in->stick_raw)))
    {
        fault |= PITCH_AIM_FAULT_DATA;
        return fault;
    }
    if (in->temperature_c >= core->config.max_temperature_c)
    {
        fault |= PITCH_AIM_FAULT_TEMP;
    }
    if (fabsf(in->joint_rate_rad_s) > core->config.max_measured_rate_rad_s)
    {
        fault |= PITCH_AIM_FAULT_MOTOR;
    }
    if (in->joint_rad <= core->config.controller.joint_min_rad ||
        in->joint_rad >= core->config.controller.joint_max_rad)
    {
        fault |= PITCH_AIM_FAULT_LIMIT;
    }
    if (!timing_ok)
    {
        fault |= PITCH_AIM_FAULT_TIMING;
    }
    return fault;
}

static uint32_t MapControllerStatus(YawStatus status)
{
    switch (status)
    {
        case YAW_BAD_TIMING: return PITCH_AIM_FAULT_TIMING;
        case YAW_POSITION_LIMIT: return PITCH_AIM_FAULT_LIMIT;
        case YAW_VELOCITY_LIMIT: return PITCH_AIM_FAULT_MOTOR;
        case YAW_TRACKING_LIMIT: return PITCH_AIM_FAULT_TRACKING;
        default: return PITCH_AIM_FAULT_DATA;
    }
}

static double CaptureWithinSoftBounds(const GimbalConfig *cfg, float joint_rad, float low, float high)
{
    (void)cfg;
    double target = fmin((double)high, fmax((double)low, (double)joint_rad));
    return target;
}

void PitchAimCoreStep(PitchAimCore_s *core, const PitchAimInput_s *in,
                      uint32_t now_ms, PitchAimOutput_s *out)
{
    if (core == NULL)
    {
        if (out != NULL)
        {
            memset(out, 0, sizeof(*out));
        }
        return;
    }
    uint32_t elapsed = core->have_step ? (now_ms - core->last_ms) : 0U;
    bool timing_ok = !core->have_step || (elapsed > 0U && elapsed <= core->config.max_step_ms);
    core->have_step = true;
    core->last_ms = now_ms;

    if (in == NULL)
    {
        Disarm(core, PITCH_AIM_FAULT_DATA, PITCH_AIM_FAULT);
        core->output.active_fault = PITCH_AIM_FAULT_DATA;
        core->output.stick_centered = false;
        core->output.usb_inhibited = core->usb_inhibited;
        if (out != NULL)
        {
            *out = core->output;
        }
        return;
    }

    bool stick_centered = in->remote_online && isfinite(in->stick_raw) &&
                          fabsf(in->stick_raw) <= core->config.stick_deadband;
    core->output.stick_centered = stick_centered;
    core->output.usb_inhibited = core->usb_inhibited;

    if (!core->configured || !core->config.output_enabled)
    {
        uint32_t cfg_fault = core->configured ? 0U : PITCH_AIM_FAULT_CONFIG;
        Disarm(core, cfg_fault, core->configured ? PITCH_AIM_DISARMED : PITCH_AIM_FAULT);
        core->output.active_fault = cfg_fault;
        if (in->feedback_valid && isfinite(in->joint_rad))
        {
            core->output.target_rad = in->joint_rad;
        }
        if (out != NULL)
        {
            *out = core->output;
        }
        return;
    }

    if (core->usb_inhibited)
    {
        Disarm(core, PITCH_AIM_FAULT_USB_OFF, PITCH_AIM_FAULT);
        core->output.active_fault = PITCH_AIM_FAULT_USB_OFF;
        if (out != NULL)
        {
            *out = core->output;
        }
        return;
    }

    float low = 0.0f;
    float high = 0.0f;
    if (!gimbal_joint_reference_bounds(&core->controller.config, &low, &high))
    {
        Disarm(core, PITCH_AIM_FAULT_CONFIG, PITCH_AIM_FAULT);
        core->output.active_fault |= PITCH_AIM_FAULT_CONFIG;
        if (out != NULL)
        {
            *out = core->output;
        }
        return;
    }

    bool usb_eligible = (!core->armed || core->usb_armed) && in->usb_target_active &&
                        (!in->remote_online || (in->s1_is_stop && stick_centered));
    bool require_remote = !usb_eligible && !(core->armed && core->usb_armed);
    uint32_t active_fault = EvaluateInputFaults(core, in, now_ms, timing_ok, require_remote);
    if (usb_eligible)
    {
        if (!isfinite(in->usb_target_rad))
        {
            active_fault |= PITCH_AIM_FAULT_DATA;
        }
        else if (in->usb_target_rad < low || in->usb_target_rad > high)
        {
            active_fault |= PITCH_AIM_FAULT_LIMIT;
        }
    }
    core->output.active_fault = active_fault;

    if (!core->armed)
    {
        if (usb_eligible && active_fault == 0U)
        {
            core->output.fault = 0U;
            core->armed = true;
            core->usb_armed = true;
            core->arm_dwell_ms = 0U;
            core->output.arm_dwell_ms = 0U;
            double init_target = CaptureWithinSoftBounds(&core->controller.config,
                                                         in->joint_rad, low, high);
            GimbalTrajectoryCapture(&core->trajectory, init_target);
            gimbal_controller_reset(&core->controller);
            core->last_torque_nm = 0.0f;
            core->output.enable = true;
            core->output.usb_mode = true;
            core->output.torque_nm = 0.0f;
            core->output.target_rad = (float)init_target;
            core->output.target_rate_rad_s = 0.0f;
            core->output.gravity_nm = 0.0f;
            core->output.feedback_nm = 0.0f;
            core->output.integral_nm = 0.0f;
            core->output.saturated = false;
            core->output.state = PITCH_AIM_STARTING;
            if (out != NULL)
            {
                *out = core->output;
            }
            return;
        }
        if (active_fault == 0U && in->s1_is_stop && stick_centered)
        {
            if (core->arm_dwell_ms < core->config.arm_dwell_ms)
            {
                uint32_t remaining = core->config.arm_dwell_ms - core->arm_dwell_ms;
                core->arm_dwell_ms += (elapsed < remaining) ? elapsed : remaining;
            }
            core->output.arm_dwell_ms = core->arm_dwell_ms;
            if (core->arm_dwell_ms >= core->config.arm_dwell_ms)
            {
                core->output.fault = 0U;
                core->armed = true;
                core->usb_armed = false;
                core->arm_dwell_ms = 0U;
                core->output.arm_dwell_ms = 0U;
                double init_target = CaptureWithinSoftBounds(&core->controller.config,
                                                             in->joint_rad, low, high);
                GimbalTrajectoryCapture(&core->trajectory, init_target);
                gimbal_controller_reset(&core->controller);
                core->last_torque_nm = 0.0f;
                core->output.enable = true;
                core->output.usb_mode = false;
                core->output.torque_nm = 0.0f;
                core->output.target_rad = (float)init_target;
                core->output.target_rate_rad_s = 0.0f;
                core->output.gravity_nm = 0.0f;
                core->output.feedback_nm = 0.0f;
                core->output.integral_nm = 0.0f;
                core->output.saturated = false;
                core->output.state = PITCH_AIM_STARTING;
                if (out != NULL)
                {
                    *out = core->output;
                }
                return;
            }
        }
        else
        {
            core->arm_dwell_ms = 0U;
        }
        uint32_t pending_dwell = core->arm_dwell_ms;
        Disarm(core, 0U, core->output.fault != 0U ? PITCH_AIM_FAULT : PITCH_AIM_DISARMED);
        core->arm_dwell_ms = pending_dwell;
        core->output.arm_dwell_ms = pending_dwell;
        if (in->feedback_valid && isfinite(in->joint_rad))
        {
            core->output.target_rad = in->joint_rad;
        }
        if (out != NULL)
        {
            *out = core->output;
        }
        return;
    }

    /* Armed path */
    if (core->usb_armed && !usb_eligible)
    {
        Disarm(core, 0U, PITCH_AIM_DISARMED);
        if (in->feedback_valid && isfinite(in->joint_rad))
        {
            core->output.target_rad = in->joint_rad;
        }
        if (out != NULL)
        {
            *out = core->output;
        }
        return;
    }
    if (active_fault != 0U)
    {
        Disarm(core, active_fault, PITCH_AIM_FAULT);
        if (out != NULL)
        {
            *out = core->output;
        }
        return;
    }

    if (!in->drive_running)
    {
        double init_target = CaptureWithinSoftBounds(&core->controller.config,
                                                     in->joint_rad, low, high);
        GimbalTrajectoryCapture(&core->trajectory, init_target);
        gimbal_controller_reset(&core->controller);
        core->last_torque_nm = 0.0f;
        core->output.enable = true;
        core->output.usb_mode = core->usb_armed;
        core->output.torque_nm = 0.0f;
        core->output.target_rad = (float)init_target;
        core->output.target_rate_rad_s = 0.0f;
        core->output.gravity_nm = 0.0f;
        core->output.feedback_nm = 0.0f;
        core->output.integral_nm = 0.0f;
        core->output.saturated = false;
        core->output.state = PITCH_AIM_STARTING;
        if (out != NULL)
        {
            *out = core->output;
        }
        return;
    }

    float dt = (float)elapsed / 1000.0f;
    bool traj_ok = false;
    if (core->usb_armed)
    {
        traj_ok = GimbalTrajectoryTrack(&core->trajectory, &core->config.trajectory,
                                        (double)in->usb_target_rad, 0.0f, dt);
    }
    else
    {
        float normalized = 0.0f;
        if (!GimbalStickCurve(in->stick_raw, core->config.stick_deadband,
                              core->config.stick_expo, &normalized))
        {
            Disarm(core, PITCH_AIM_FAULT_DATA, PITCH_AIM_FAULT);
            core->output.active_fault |= PITCH_AIM_FAULT_DATA;
            if (out != NULL)
            {
                *out = core->output;
            }
            return;
        }
        float req_rate = normalized * (float)core->config.stick_direction *
                         core->config.trajectory.max_rate_rad_s;
        traj_ok = GimbalTrajectoryManual(&core->trajectory, &core->config.trajectory,
                                         req_rate, (double)in->joint_rad, dt);
    }
    if (!traj_ok)
    {
        Disarm(core, PITCH_AIM_FAULT_DATA, PITCH_AIM_FAULT);
        core->output.active_fault |= PITCH_AIM_FAULT_DATA;
        if (out != NULL)
        {
            *out = core->output;
        }
        return;
    }

    float ref_rate = core->trajectory.rate_rad_s;
    if (core->trajectory.angle_rad < (double)low || core->trajectory.angle_rad > (double)high)
    {
        core->trajectory.angle_rad = fmin((double)high, fmax((double)low, core->trajectory.angle_rad));
        core->trajectory.rate_rad_s = 0.0f;
        core->trajectory.acceleration_rad_s2 = 0.0f;
        ref_rate = 0.0f;
    }
    float ref_pos = (float)core->trajectory.angle_rad;
    if (ref_pos <= low && ref_rate < 0.0f)
    {
        ref_rate = 0.0f;
    }
    if (ref_pos >= high && ref_rate > 0.0f)
    {
        ref_rate = 0.0f;
    }

    double tracking_err = core->trajectory.angle_rad - (double)in->joint_rad;
    if (!isfinite(tracking_err) || fabs(tracking_err) > core->config.max_tracking_error_rad)
    {
        Disarm(core, PITCH_AIM_FAULT_TRACKING, PITCH_AIM_FAULT);
        core->output.active_fault |= PITCH_AIM_FAULT_TRACKING;
        if (out != NULL)
        {
            *out = core->output;
        }
        return;
    }

    /* Prevent IEEE-754 double roundoff in gimbal_controller_step's
     * (joint + ref - feedback) transform from slipping 1 ULP past [low, high]. */
    double joint_ref_check = (double)in->joint_rad + (double)ref_pos - (double)in->joint_rad;
    if (joint_ref_check < (double)low)
    {
        ref_pos = nextafterf(low, high);
    }
    else if (joint_ref_check > (double)high)
    {
        ref_pos = nextafterf(high, low);
    }

    float fb_age_s = (float)(now_ms - in->motor_ms) / 1000.0f;
    YawFeedback fb = {
        .position_rad = in->joint_rad,
        .velocity_rad_s = in->joint_rate_rad_s,
        .age_s = fb_age_s,
        .applied_torque_nm = core->last_torque_nm,
        .valid = true,
        .applied_torque_valid = true
    };
    YawReference ref = {
        .position_rad = ref_pos,
        .velocity_rad_s = ref_rate,
        .acceleration_rad_s2 = 0.0f,
        .age_s = 0.0f,
        .valid = true
    };
    GimbalPose pose = {
        .joint_position_rad = in->joint_rad,
        .joint_velocity_rad_s = in->joint_rate_rad_s,
        .gravity_angle_rad = in->joint_rad,
        .age_s = fb_age_s,
        .valid = true
    };
    GimbalOutput gout;
    YawStatus status = gimbal_controller_step(&core->controller, &fb, &ref, &pose, dt, &gout);
    if (status != YAW_OK && status != YAW_WARMUP)
    {
        uint32_t mapped = MapControllerStatus(status);
        Disarm(core, mapped, PITCH_AIM_FAULT);
        core->output.active_fault |= mapped;
        if (out != NULL)
        {
            *out = core->output;
        }
        return;
    }

    float torque_limit = core->controller.config.control.torque_limit_nm;
    float lower = (in->joint_rad <= low) ? 0.0f : -torque_limit;
    float upper = (in->joint_rad >= high) ? 0.0f : torque_limit;
    float torque = fminf(upper, fmaxf(lower, gout.control.torque_nm));

    core->last_torque_nm = torque;
    core->output.enable = true;
    core->output.usb_mode = core->usb_armed;
    core->output.torque_nm = torque;
    core->output.target_rad = ref_pos;
    core->output.target_rate_rad_s = ref_rate;
    core->output.gravity_nm = gout.gravity_feedforward_nm;
    core->output.feedback_nm = gout.control.feedback_nm;
    core->output.integral_nm = gout.control.integral_nm;
    core->output.saturated = (torque != gout.control.torque_nm) ||
                             ((gout.control.flags & (YAW_TORQUE_LIMITED | YAW_SLEW_LIMITED)) != 0U);
    core->output.state = PITCH_AIM_ACTIVE;
    if (out != NULL)
    {
        *out = core->output;
    }
}

void PitchAimCoreInhibit(PitchAimCore_s *core, uint32_t fault, bool usb_inhibit)
{
    if (core == NULL)
    {
        return;
    }
    if (usb_inhibit)
    {
        core->usb_inhibited = true;
        fault |= PITCH_AIM_FAULT_USB_OFF;
    }
    core->output.usb_inhibited = core->usb_inhibited;
    Disarm(core, fault, PITCH_AIM_FAULT);
}

void PitchAimCoreClearUsbInhibit(PitchAimCore_s *core)
{
    if (core == NULL)
    {
        return;
    }
    core->usb_inhibited = false;
    core->output.usb_inhibited = false;
    core->output.fault &= ~PITCH_AIM_FAULT_USB_OFF;
    core->output.active_fault &= ~PITCH_AIM_FAULT_USB_OFF;
    if (!core->armed && core->output.fault == 0U && core->configured)
    {
        core->output.state = PITCH_AIM_DISARMED;
    }
}

bool PitchAimCoreSetGains(PitchAimCore_s *core, const PitchAimGains_s *gains)
{
    if (core == NULL || gains == NULL || core->armed)
    {
        return false;
    }
    if (!isfinite(gains->k_position) || !isfinite(gains->k_velocity) ||
        !isfinite(gains->k_integral) || !isfinite(gains->gravity_cos_nm) ||
        !isfinite(gains->gravity_sin_nm))
    {
        return false;
    }
    if (gains->k_position <= 0.0f || gains->k_position > PITCH_AIM_GAIN_KP_MAX ||
        gains->k_velocity < 0.0f || gains->k_velocity > PITCH_AIM_GAIN_KV_MAX ||
        gains->k_integral < 0.0f || gains->k_integral > PITCH_AIM_GAIN_KI_MAX ||
        fabsf(gains->gravity_cos_nm) > PITCH_AIM_GAIN_GRAVITY_MAX ||
        fabsf(gains->gravity_sin_nm) > PITCH_AIM_GAIN_GRAVITY_MAX)
    {
        return false;
    }

    GimbalConfig cand = core->config.controller;
    cand.control.k_position = gains->k_position;
    cand.control.k_velocity = gains->k_velocity;
    cand.control.k_integral = gains->k_integral;
    cand.gravity_cos_nm = gains->gravity_cos_nm;
    cand.gravity_sin_nm = gains->gravity_sin_nm;

    if (core->configured)
    {
        if (!gimbal_config_valid(&cand))
        {
            return false;
        }
        core->config.controller = cand;
        return gimbal_controller_init(&core->controller, &cand);
    }

    if (!yaw_config_valid(&cand.control))
    {
        return false;
    }
    core->config.controller = cand;
    return true;
}
