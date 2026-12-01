/* Host-only experiment with two uncoupled, noiseless shafts. The synthetic
 * pitch gravity frame and joint zero have different fixed offsets. */
#include "dm4310/simulation_config.h"
#include "gm6020/pitch_simulation_config.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static const float period_s = 0.002f;

typedef struct
{
    double angle_rad;
    double speed_rad_s;
    float applied_nm;
} Shaft_s;

static YawFeedback Feedback(const Shaft_s *shaft)
{
    return (YawFeedback){.position_rad = (float)shaft->angle_rad,
        .velocity_rad_s = (float)shaft->speed_rad_s, .applied_torque_nm = shaft->applied_nm,
        .valid = true, .applied_torque_valid = true};
}

static void Advance(Shaft_s *shaft, const YawConfig *model, float torque_nm, double load_nm)
{
    assert(isfinite(torque_nm) && fabsf(torque_nm) <= model->torque_limit_nm);
    const double acceleration = (torque_nm - load_nm - model->damping_nm_s_rad * shaft->speed_rad_s)
                               / model->inertia_kg_m2;
    shaft->angle_rad += (shaft->speed_rad_s + 0.5 * period_s * acceleration) * period_s;
    shaft->speed_rad_s += acceleration * period_s;
    shaft->applied_nm = torque_nm;
}

static GimbalPose Pose(const Shaft_s *pitch)
{
    return (GimbalPose){.joint_position_rad = (float)(pitch->angle_rad - 0.10),
        .joint_velocity_rad_s = (float)pitch->speed_rad_s,
        .gravity_angle_rad = (float)(pitch->angle_rad + 0.25), .valid = true};
}

typedef struct
{
    double mean_loaded_error_rad;
    double final_pitch_rad;
} TrialResult_s;

static TrialResult_s Trial(bool use_yaw, bool compensate)
{
    const YawConfig yaw_config = dm4310_simulation_config();
    GimbalConfig pitch_config = gm6020_pitch_simulation_config();
    if (!compensate)
    {
        pitch_config.control.eso_gain = 0.0f; /* Only the ESO compensation path changes. */
    }
    Shaft_s yaw = {0}, pitch = {0};
    YawController yaw_controller;
    GimbalController pitch_controller;
    assert(gimbal_controller_init(&pitch_controller, &pitch_config));
    if (use_yaw)
    {
        assert(yaw_controller_init(&yaw_controller, &yaw_config));
    }
    double loaded_error_sum = 0.0;
    unsigned loaded_samples = 0U;
    for (unsigned tick = 0U; tick < 3000U; ++tick)
    {
        const YawStatus expected = tick == 0U ? YAW_WARMUP : YAW_OK;
        if (use_yaw)
        {
            const YawFeedback feedback = Feedback(&yaw);
            const YawReference target = {.position_rad = tick >= 125U ? -0.08f : 0.0f, .valid = true};
            YawOutput out;
            assert(yaw_controller_step(&yaw_controller, &feedback, &target, period_s, &out) == expected);
            if (tick == 0U)
            {
                assert(out.torque_nm == 0.0f);
            }
            Advance(&yaw, &yaw_config, out.torque_nm, 0.0);
            if (tick >= 1000U)
            {
                assert(fabs(yaw.angle_rad - target.position_rad) < 0.001);
            }
        }
        const YawFeedback feedback = Feedback(&pitch);
        const YawReference target = {.position_rad = tick >= 125U ? 0.06f : 0.0f, .valid = true};
        const GimbalPose pose = Pose(&pitch);
        GimbalOutput out;
        assert(gimbal_controller_step(&pitch_controller, &feedback, &target, &pose, period_s, &out) == expected);
        if (tick == 0U)
        {
            assert(out.control.torque_nm == 0.0f);
        }
        const double gravity_nm = pitch_config.gravity_cos_nm * cos(pitch.angle_rad + 0.25) +
                                  pitch_config.gravity_sin_nm * sin(pitch.angle_rad + 0.25);
        const double load_nm = tick >= 1000U ? 0.30 : 0.0;
        Advance(&pitch, &pitch_config.control, out.control.torque_nm, gravity_nm + load_nm);
        if (tick == 999U)
        {
            assert(fabs(pitch.angle_rad - target.position_rad) < 0.001);
        }
        if (tick >= 2500U)
        {
            loaded_error_sum += fabs(pitch.angle_rad - target.position_rad);
            ++loaded_samples;
        }
    }
    assert(loaded_samples == 500U);
    return (TrialResult_s){loaded_error_sum / loaded_samples, pitch.angle_rad};
}

static void TestFaultRecovery(void)
{
    GimbalConfig config = gm6020_pitch_simulation_config();
    GimbalController controller;
    const Shaft_s stationary = {0};
    const YawFeedback feedback = Feedback(&stationary);
    const GimbalPose pose = Pose(&stationary);
    const YawReference hold = {.valid = true};
    GimbalOutput out;
    assert(gimbal_controller_init(&controller, &config));
    for (unsigned trial = 0U; trial < 2U; ++trial)
    {
        assert(gimbal_controller_step(&controller, &feedback, &hold, &pose, period_s, &out) == YAW_WARMUP);
        assert(out.control.torque_nm == 0.0f && out.control.compensation_nm == 0.0f);
        assert(gimbal_controller_step(&controller, &feedback, &hold, &pose, period_s, &out) == YAW_OK);
        assert(out.control.torque_nm > 0.0f);
        GimbalPose sample = pose;
        YawReference target = hold;
        YawStatus fault;
        if (trial == 0U)
        {
            target.position_rad = config.joint_max_rad - 0.5f * config.joint_margin_rad - pose.joint_position_rad;
            fault = YAW_POSITION_LIMIT; /* Joint reference inside the physical stop, outside its margin. */
        }
        else
        {
            sample.age_s = config.control.feedback_timeout_s + period_s;
            fault = YAW_STALE_FEEDBACK;
        }
        assert(gimbal_controller_step(&controller, &feedback, &target, &sample, period_s, &out) == fault);
        assert(out.control.torque_nm == 0.0f);
        assert(gimbal_controller_step(&controller, &feedback, &hold, &pose, period_s, &out) == fault);
        assert(out.control.torque_nm == 0.0f);
        gimbal_controller_reset(&controller);
    }
    assert(gimbal_controller_step(&controller, &feedback, &hold, &pose, period_s, &out) == YAW_WARMUP);
    assert(out.control.torque_nm == 0.0f);
}

int main(void)
{
    TrialResult_s pitch_only = Trial(false, true);
    TrialResult_s dual = Trial(true, true);
    TrialResult_s uncompensated = Trial(false, false);
    assert(dual.mean_loaded_error_rad == pitch_only.mean_loaded_error_rad);
    assert(dual.final_pitch_rad == pitch_only.final_pitch_rad);
    assert(uncompensated.mean_loaded_error_rad > 0.0005);
    assert(pitch_only.mean_loaded_error_rad < 0.5 * uncompensated.mean_loaded_error_rad);
    TestFaultRecovery();
    printf("Virtual pitch mean absolute error under fixed load: %.8f rad (ESO off), %.8f rad (ESO on)\n",
           uncompensated.mean_loaded_error_rad, pitch_only.mean_loaded_error_rad);
    return 0;
}
