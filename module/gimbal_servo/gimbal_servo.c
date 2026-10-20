#include "gimbal_servo.h"
#include <math.h>
#include <float.h>
#include <string.h>

static double Clamp(double x, double low, double high)
{
    return fmin(high, fmax(low, x));
}

void GimbalServoReset(GimbalServo_s *servo)
{
    if (servo != NULL)
    {
        memset(&servo->output, 0, sizeof(servo->output));
        servo->have_rate = false;
    }
}

bool GimbalServoInit(GimbalServo_s *servo, const GimbalServoConfig_s *c)
{
    if (servo == NULL)
    {
        return false;
    }
    memset(servo, 0, sizeof(*servo));
    if (c == NULL || !isfinite(c->angle_kp_s) || c->angle_kp_s <= 0.0f ||
        !isfinite(c->rate_kp_nm_s) || c->rate_kp_nm_s <= 0.0f ||
        !isfinite(c->rate_ki_nm) || c->rate_ki_nm < 0.0f ||
        !isfinite(c->torque_limit_nm) || c->torque_limit_nm <= 0.0f ||
        !isfinite(c->integral_limit_nm) || c->integral_limit_nm < 0.0f ||
        c->integral_limit_nm > c->torque_limit_nm ||
        !isfinite(c->rate_limit_rad_s) || c->rate_limit_rad_s <= 0.0f ||
        !isfinite(c->feedback_cutoff_hz) || c->feedback_cutoff_hz < 0.0f ||
        !isfinite(c->inertia_kg_m2) || c->inertia_kg_m2 < 0.0f ||
        (c->inertia_enabled && c->inertia_kg_m2 == 0.0f) ||
        !isfinite(c->gravity.gain_nm) || !isfinite(c->gravity.offset_rad) ||
        !isfinite(c->gravity.limit_nm) || c->gravity.limit_nm < 0.0f ||
        c->gravity.limit_nm > c->torque_limit_nm)
    {
        return false;
    }
    servo->config = *c;
    servo->configured = true;
    return true;
}

bool GimbalServoStep(GimbalServo_s *servo, const GimbalServoInput_s *in)
{
    if (servo == NULL)
    {
        return false;
    }
    if (!servo->configured || in == NULL || !isfinite(in->target_rad) || !isfinite(in->measured_rad) ||
        !isfinite(in->measured_rate_rad_s) || !isfinite(in->reference_rate_rad_s) ||
        !isfinite(in->reference_accel_rad_s2) || !isfinite(in->gravity_angle_rad) ||
        !isfinite(in->minimum_torque_nm) || !isfinite(in->maximum_torque_nm) ||
        in->minimum_torque_nm > 0.0f || in->maximum_torque_nm < 0.0f ||
        !isfinite(in->dt_s) || in->dt_s <= 0.0f || in->dt_s > 0.1f)
    {
        GimbalServoReset(servo);
        return false;
    }
    const GimbalServoConfig_s *c = &servo->config;
    double error = in->target_rad - in->measured_rad;
    double target_rate = c->angle_kp_s * error + (in->velocity_feedforward ? in->reference_rate_rad_s : 0.0);
    if (!isfinite(error) || !isfinite(target_rate))
    {
        GimbalServoReset(servo);
        return false;
    }
    target_rate = Clamp(target_rate, -c->rate_limit_rad_s, c->rate_limit_rad_s);
    double rate = in->measured_rate_rad_s;
    if (servo->have_rate && c->feedback_cutoff_hz > 0.0f)
    {
        double alpha = -expm1(-6.283185307179586 * c->feedback_cutoff_hz * in->dt_s);
        rate = servo->output.filtered_rate_rad_s + alpha * (rate - servo->output.filtered_rate_rad_s);
    }
    double rate_error = target_rate - rate;
    double p = c->rate_kp_nm_s * rate_error;
    double candidate_i = c->rate_ki_nm == 0.0f ? 0.0 :
                         Clamp(servo->output.integral_nm + (double)c->rate_ki_nm * rate_error * in->dt_s,
                               -c->integral_limit_nm, c->integral_limit_nm);
    double gravity = c->gravity.enabled ? Clamp(c->gravity.gain_nm * sin((double)in->gravity_angle_rad + c->gravity.offset_rad),
                                                -c->gravity.limit_nm, c->gravity.limit_nm) : 0.0;
    double inertia = c->inertia_enabled && in->acceleration_feedforward ?
                     (double)c->inertia_kg_m2 * in->reference_accel_rad_s2 : 0.0;
    double lower = fmax(-c->torque_limit_nm, in->minimum_torque_nm);
    double upper = fmin(c->torque_limit_nm, in->maximum_torque_nm);
    double requested = p + candidate_i + gravity + inertia;
    double limited = Clamp(requested, lower, upper);
    if ((requested > limited && rate_error > 0.0) || (requested < limited && rate_error < 0.0))
    {
        candidate_i = servo->output.integral_nm;
        requested = p + candidate_i + gravity + inertia;
        limited = Clamp(requested, lower, upper);
    }
    /* No NaN-hiding clamp is allowed to convert invalid arithmetic into output. */
    if (!isfinite(requested) || !isfinite(rate) || !isfinite(candidate_i) || fabs(p + candidate_i) > FLT_MAX || fabs(inertia) > FLT_MAX)
    {
        GimbalServoReset(servo);
        return false;
    }
    servo->output = (GimbalServoOutput_s)
    {
        .error_rad = error, .target_rate_rad_s = (float)target_rate,
        .filtered_rate_rad_s = (float)rate, .integral_nm = (float)candidate_i,
        .feedback_nm = (float)(p + candidate_i), .gravity_nm = (float)gravity,
        .inertia_nm = (float)inertia, .torque_nm = (float)limited,
        .saturated = limited != requested
    };
    servo->have_rate = true;
    return true;
}
