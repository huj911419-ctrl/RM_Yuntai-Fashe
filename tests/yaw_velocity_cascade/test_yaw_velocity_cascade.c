#include "yaw_velocity_cascade.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void TestConfigValidation(void)
{
    YawVelCascade_s ctrl;
    YawVelCascadeConfig_s zero = {0};
    assert(!YawVelCascadeConfigValid(NULL));
    assert(!YawVelCascadeConfigValid(&zero));
    assert(!YawVelCascadeInit(&ctrl, &zero));
    assert(ctrl.fault == YAW_VC_BAD_CONFIG);

    YawVelCascadeConfig_s c = YawVelCascadeDefaultBenchConfig();
    assert(YawVelCascadeConfigValid(&c));
    assert(fabsf(c.kp_out_s - 4.5f) < 1e-6f);
    assert(fabsf(c.velocity_limit_rad_s - YAW_VC_RATED_SPEED_RAD_S) < 1e-6f);

    /* Reject >65 rpm, >30 s^-1, NaN/Inf, invalid dt, bad soft margin. */
    YawVelCascadeConfig_s bad = c;
    bad.velocity_limit_rad_s = YAW_VC_MAX_ALLOWED_SPEED_RAD_S + 0.01f;
    assert(!YawVelCascadeConfigValid(&bad));

    bad = c;
    bad.kp_out_s = YAW_VC_MAX_KP_OUT_S + 0.1f;
    assert(!YawVelCascadeConfigValid(&bad));

    bad = c;
    bad.kp_out_s = NAN;
    assert(!YawVelCascadeConfigValid(&bad));

    bad = c;
    bad.base_rate_lpf_tau_s = -0.001f;
    assert(!YawVelCascadeConfigValid(&bad));

    bad = c;
    bad.dt_min_s = 0.010f;
    bad.dt_max_s = 0.005f;
    assert(!YawVelCascadeConfigValid(&bad));

    bad = c;
    bad.limit_enabled = true;
    bad.mechanical_min_rad = -0.5f;
    bad.mechanical_max_rad = 0.5f;
    bad.soft_margin_rad = 0.5f;
    assert(!YawVelCascadeConfigValid(&bad));

    bad.soft_margin_rad = 0.05f;
    assert(YawVelCascadeConfigValid(&bad));
}

static void TestBaseRate3D(void)
{
    /* Pure world-Z rotation with Pitch tilted 40 deg and Roll = 0. */
    const double pitch = 40.0 * 3.14159265358979323846 / 180.0;
    const double omega_z = 3.14159265358979323846; /* 180 deg/s */
    const float gyro_40[3] = {
        (float)(-sin(pitch) * omega_z),
        0.0f,
        (float)(cos(pitch) * omega_z)
    };
    float wz = 0.0f;
    assert(YawVelCascadeEstimateWorldRate3D(0.0f, (float)pitch, gyro_40, &wz));
    assert(fabs((double)wz - omega_z) < 1.0e-5);

    /* Combined Roll = 18 deg, Pitch = -35 deg with known world-Z rate. */
    const double r = 18.0 * 3.14159265358979323846 / 180.0;
    const double p = -35.0 * 3.14159265358979323846 / 180.0;
    const double wx_w = 0.4, wy_w = -0.3, wz_w = 2.5;
    /* Inverse of R_WS = R_y(p) R_x(r) (psi=0) applied to [wx_w, wy_w, wz_w]. */
    const double tx = cos(p) * wx_w - sin(p) * wz_w;
    const double ty = wy_w;
    const double tz = sin(p) * wx_w + cos(p) * wz_w;
    const float gyro_3d[3] = {
        (float)tx,
        (float)(cos(r) * ty + sin(r) * tz),
        (float)(-sin(r) * ty + cos(r) * tz)
    };
    assert(YawVelCascadeEstimateWorldRate3D((float)r, (float)p, gyro_3d, &wz));
    assert(fabs((double)wz - wz_w) < 1.0e-5);

    /* Base rate subtracts encoder joint yaw rate cleanly. */
    float base_z = 0.0f;
    assert(YawVelCascadeEstimateBaseRate3D((float)r, (float)p, gyro_3d, -1.7f, 0.5f, &base_z));
    assert(fabs((double)base_z - (wz_w + 1.7)) < 1.0e-5);

    /* Non-finite rejected. */
    const float bad_gyro[3] = {0.0f, NAN, 0.0f};
    assert(!YawVelCascadeEstimateWorldRate3D(0.0f, 0.0f, bad_gyro, &wz));
    assert(!YawVelCascadeEstimateBaseRate3D(0.0f, 0.0f, gyro_40, INFINITY, 0.0f, &base_z));
}

static void TestControlLawAndLimits(void)
{
    YawVelCascadeConfig_s c = YawVelCascadeDefaultBenchConfig();
    c.velocity_slew_rad_s2 = 0.0f; /* Verify exact algebraic law first. */
    YawVelCascade_s ctrl;
    assert(YawVelCascadeInit(&ctrl, &c));

    YawVelCascadeFeedback_s fb = {
        .world_angle_rad = 0.10,
        .world_rate_rad_s = 2.0f,
        .mechanical_rad = 0.0f,
        .joint_velocity_rad_s = -1.0f, /* => base_rate = 3.0 rad/s */
        .age_s = 0.002f,
        .valid = true
    };
    YawVelCascadeReference_s ref = {
        .position_rad = 0.20, /* err = +0.10 rad => P term = +0.45 rad/s */
        .velocity_rad_s = 0.80f,
        .age_s = 0.0f,
        .valid = true
    };
    YawVelCascadeOutput_s out;
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);
    assert(fabsf(out.base_rate_est_rad_s - 3.0f) < 1e-6f);
    assert(fabsf(out.position_term_rad_s - 0.45f) < 1e-6f);
    assert(fabsf(out.feedforward_rad_s - 0.80f) < 1e-6f);
    assert(fabsf(out.velocity_cmd_rad_s - (0.80f - 3.0f + 0.45f)) < 1e-5f);
    assert(out.flags == 0U);

    /* Feedforward toggles. */
    c.velocity_feedforward = false;
    c.base_rate_feedforward = false;
    assert(YawVelCascadeInit(&ctrl, &c));
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);
    assert(fabsf(out.velocity_cmd_rad_s - 0.45f) < 1e-6f);

    /* Base-rate LPF smooths step in base velocity. */
    c = YawVelCascadeDefaultBenchConfig();
    c.velocity_slew_rad_s2 = 0.0f;
    c.base_rate_lpf_tau_s = 0.018f; /* alpha = 0.002 / 0.020 = 0.1 */
    assert(YawVelCascadeInit(&ctrl, &c));
    fb.world_rate_rad_s = 1.0f;
    fb.joint_velocity_rad_s = 0.0f;
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);
    assert(fabsf(out.base_rate_est_rad_s - 1.0f) < 1e-6f); /* seeded */
    fb.world_rate_rad_s = 3.0f;
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);
    assert(fabsf(out.base_rate_est_rad_s - 1.2f) < 1e-5f);

    /* Velocity clamp at 50 rpm and slew rate limit. */
    c = YawVelCascadeDefaultBenchConfig();
    c.kp_out_s = 20.0f;
    c.velocity_slew_rad_s2 = 50.0f; /* 0.1 rad/s per 2 ms */
    assert(YawVelCascadeInit(&ctrl, &c));
    ref.position_rad = 0.40;
    fb.world_angle_rad = 0.0;
    fb.world_rate_rad_s = 0.0f;
    fb.joint_velocity_rad_s = 0.0f;
    ref.velocity_rad_s = 0.0f;
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);
    assert((out.flags & (YAW_VC_VEL_LIMITED | YAW_VC_SLEW_LIMITED)) == (YAW_VC_VEL_LIMITED | YAW_VC_SLEW_LIMITED));
    assert(fabsf(out.velocity_cmd_rad_s - 0.1f) < 1e-6f);

    /* Directional soft limit bypasses slew and stops immediately. */
    c = YawVelCascadeDefaultBenchConfig();
    c.limit_enabled = true;
    c.mechanical_min_rad = -1.0f;
    c.mechanical_max_rad = 1.0f;
    c.soft_margin_rad = 0.1f;
    c.velocity_slew_rad_s2 = 10.0f;
    c.accel_ff_s = 0.045f;
    c.shape_accel_ff = true;
    assert(YawVelCascadeInit(&ctrl, &c));
    fb.mechanical_rad = 0.5f;
    ref.position_rad = 0.30;
    ref.acceleration_rad_s2 = 22.0f;
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);
    assert(out.velocity_cmd_rad_s > 0.0f && ctrl.accel_ff_rad_s > 0.0f);
    fb.mechanical_rad = 0.92f; /* inside upper soft margin */
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);
    assert(out.velocity_cmd_rad_s == 0.0f && ctrl.accel_ff_rad_s == 0.0f);
    assert((out.flags & YAW_VC_SOFT_LIMIT_ACTIVE) != 0U);
}

static void TestFaultLatchAndReset(void)
{
    YawVelCascadeConfig_s c = YawVelCascadeDefaultBenchConfig();
    c.limit_enabled = true;
    c.mechanical_min_rad = -1.0f;
    c.mechanical_max_rad = 1.0f;
    c.soft_margin_rad = 0.05f;
    YawVelCascade_s ctrl;
    YawVelCascadeFeedback_s fb = {.world_angle_rad = 0.0, .world_rate_rad_s = 0.0f,
        .mechanical_rad = 0.0f, .joint_velocity_rad_s = 0.0f, .age_s = 0.002f, .valid = true};
    YawVelCascadeReference_s ref = {.position_rad = 0.0, .velocity_rad_s = 0.0f,
        .age_s = 0.0f, .valid = true};
    YawVelCascadeOutput_s out;

    /* Hard limit fault latches until explicit Reset. */
    assert(YawVelCascadeInit(&ctrl, &c));
    fb.mechanical_rad = 1.0f;
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_POSITION_LIMIT);
    assert(out.velocity_cmd_rad_s == 0.0f);
    fb.mechanical_rad = 0.0f;
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_POSITION_LIMIT);
    YawVelCascadeReset(&ctrl);
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);

    /* Tracking error limit. */
    ref.position_rad = 0.6;
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_TRACKING_LIMIT);
    YawVelCascadeReset(&ctrl);
    ref.position_rad = 0.0;

    /* Stale feedback. */
    fb.age_s = 0.025f;
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_STALE_FEEDBACK);
    YawVelCascadeReset(&ctrl);
    fb.age_s = 0.002f;

    /* Bad timing. */
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.020f, &out) == YAW_VC_BAD_TIMING);
    YawVelCascadeReset(&ctrl);

    /* Excessive measured rate. */
    fb.world_rate_rad_s = 7.0f;
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_VELOCITY_LIMIT);
}

static void TestNotchDamperAndAccelFF(void)
{
    YawVelCascadeConfig_s c = YawVelCascadeDefaultBenchConfig();
    c.velocity_slew_rad_s2 = 0.0f;
    c.base_rate_feedforward = false;
    c.notch_freq_hz = 2.55f;
    c.notch_z_num = 0.25f;
    c.notch_z_den = 1.0f;
    c.accel_ff_s = 0.07f;
    assert(YawVelCascadeConfigValid(&c));

    /* Invalid bounds rejected. */
    YawVelCascadeConfig_s bad = c;
    bad.notch_freq_hz = 0.2f;
    assert(!YawVelCascadeConfigValid(&bad));
    bad = c;
    bad.notch_z_num = 0.01f;
    assert(!YawVelCascadeConfigValid(&bad));
    bad = c;
    bad.notch_z_den = 3.0f;
    assert(!YawVelCascadeConfigValid(&bad));
    bad = c;
    bad.accel_ff_s = 0.30f;
    assert(!YawVelCascadeConfigValid(&bad));

    /* Bumpless DC seed: steady input produces exact steady output (DC gain == 1). */
    YawVelCascade_s ctrl;
    assert(YawVelCascadeInit(&ctrl, &c));
    YawVelCascadeFeedback_s fb = {.world_angle_rad = 0.0, .world_rate_rad_s = 0.0f,
        .mechanical_rad = 0.0f, .joint_velocity_rad_s = 0.0f, .age_s = 0.002f, .valid = true};
    YawVelCascadeReference_s ref = {.position_rad = 0.20, .velocity_rad_s = 0.5f,
        .acceleration_rad_s2 = 10.0f, .age_s = 0.0f, .valid = true};
    /* expected unconstrained = 0.5 + 0.07*10 + 4.5*0.20 = 2.10 rad/s */
    YawVelCascadeOutput_s out;
    for (int i = 0; i < 5; ++i)
    {
        assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);
        assert(fabsf(out.velocity_cmd_rad_s - 2.10f) < 1e-4f);
    }

    /* Reset clears notch seed state. */
    YawVelCascadeReset(&ctrl);
    assert(!ctrl.notch_seeded && ctrl.notch_x1 == 0.0f && ctrl.notch_y1 == 0.0f);

    /* Non-finite acceleration rejected. */
    ref.acceleration_rad_s2 = NAN;
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_BAD_REFERENCE);
}

static void TestAccelFFReversal(void)
{
    YawVelCascadeConfig_s c = YawVelCascadeDefaultBenchConfig();
    c.accel_ff_s = 0.045f;
    c.velocity_slew_rad_s2 = 85.0f;
    c.notch_freq_hz = 2.45f;
    c.notch_z_num = 0.26f;
    c.notch_z_den = 0.95f;
    c.shape_accel_ff = true;
    YawVelCascade_s pos, neg;
    assert(YawVelCascadeInit(&pos, &c) && YawVelCascadeInit(&neg, &c));
    YawVelCascadeFeedback_s fb = {.valid = true};
    YawVelCascadeReference_s ref = {.valid = true};
    YawVelCascadeOutput_s forward, reverse;

    /* 60 ms pickup followed by braking. Split the first two brake ticks
     * into 1 + 3 ms to check that the step budget follows actual dt. */
    for (int i = 0; i < 250; ++i)
    {
        const float dt = (i == 30) ? 0.001f : (i == 31) ? 0.003f : 0.002f;
        const float max_step = c.velocity_slew_rad_s2 * dt;
        const float prev_ff = pos.accel_ff_rad_s;
        const float prev_cmd = pos.last_cmd_rad_s;
        ref.acceleration_rad_s2 = (i < 30) ? 22.0f : (i < 50) ? -32.0f : (i == 50) ? -20.0f : 0.0f;
        ref.velocity_rad_s = (i < 50) ? ref.velocity_rad_s + dt * ref.acceleration_rad_s2 : 0.0f;
        YawVelCascadeReference_s mirrored = ref;
        mirrored.velocity_rad_s = -ref.velocity_rad_s;
        mirrored.acceleration_rad_s2 = -ref.acceleration_rad_s2;
        assert(YawVelCascadeStep(&pos, &fb, &ref, dt, &forward) == YAW_VC_OK);
        assert(YawVelCascadeStep(&neg, &fb, &mirrored, dt, &reverse) == YAW_VC_OK);
        assert(fabsf(pos.accel_ff_rad_s - prev_ff) <= 0.6f * max_step + 1e-6f);
        assert(fabsf(forward.feedforward_rad_s - ref.velocity_rad_s - pos.accel_ff_rad_s) < 1e-6f);
        assert(fabsf(forward.velocity_cmd_rad_s - prev_cmd) <= max_step + 1e-6f);
        assert(fabsf(pos.accel_ff_rad_s + neg.accel_ff_rad_s) < 1e-6f);
        assert(fabsf(forward.velocity_cmd_rad_s + reverse.velocity_cmd_rad_s) < 1e-6f);
        if (i == 29) assert(pos.accel_ff_rad_s > 0.0f);
        if (i == 49) assert(pos.accel_ff_rad_s < 0.0f);
        if (i > 50) assert(fabsf(pos.accel_ff_rad_s) <= fabsf(prev_ff));
    }
    assert(forward.feedforward_rad_s == 0.0f && reverse.feedforward_rad_s == 0.0f);
}

static void TestAccelFFBypassAndReset(void)
{
    YawVelCascadeConfig_s c = YawVelCascadeDefaultBenchConfig();
    c.accel_ff_s = 0.045f;
    c.velocity_slew_rad_s2 = 85.0f;
    YawVelCascade_s ctrl;
    YawVelCascadeFeedback_s fb = {.valid = true};
    YawVelCascadeReference_s ref = {.acceleration_rad_s2 = 22.0f, .valid = true};
    YawVelCascadeOutput_s out;

    /* Default behavior retains the raw feedforward and final slew clamp. */
    assert(!c.shape_accel_ff && YawVelCascadeInit(&ctrl, &c));
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);
    assert(fabsf(out.feedforward_rad_s - 0.99f) < 1e-6f);
    assert(fabsf(out.velocity_cmd_rad_s - 0.17f) < 1e-6f);

    c.shape_accel_ff = true;
    assert(YawVelCascadeInit(&ctrl, &c));
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);
    assert(ctrl.accel_ff_rad_s > 0.0f);
    YawVelCascadeReset(&ctrl);
    assert(ctrl.accel_ff_rad_s == 0.0f);
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);
    assert(ctrl.accel_ff_rad_s > 0.0f);
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.020f, &out) == YAW_VC_BAD_TIMING);
    assert(ctrl.accel_ff_rad_s == 0.0f && out.velocity_cmd_rad_s == 0.0f);

    c.velocity_slew_rad_s2 = 0.0f;
    assert(YawVelCascadeInit(&ctrl, &c));
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);
    assert(fabsf(out.velocity_cmd_rad_s - 0.99f) < 1e-6f);
    c.velocity_slew_rad_s2 = 85.0f;
    c.accel_ff_s = 0.0f;
    assert(YawVelCascadeInit(&ctrl, &c));
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);
    assert(out.velocity_cmd_rad_s == 0.0f && ctrl.accel_ff_rad_s == 0.0f);
}

static void Test2DofRefAlignmentAndAntiStictionKi(void)
{
    YawVelCascadeConfig_s c = YawVelCascadeDefaultBenchConfig();
    c.velocity_slew_rad_s2 = 0.0f;
    c.base_rate_feedforward = false;
    c.kp_out_s = 6.0f;
    c.ref_lpf_tau_s = 0.060f;
    c.ki_out_s2 = 10.0f;
    assert(YawVelCascadeConfigValid(&c));

    YawVelCascadeConfig_s bad = c;
    bad.ref_lpf_tau_s = 0.25f;
    assert(!YawVelCascadeConfigValid(&bad));
    bad = c;
    bad.ki_out_s2 = 25.0f;
    assert(!YawVelCascadeConfigValid(&bad));

    YawVelCascade_s ctrl;
    assert(YawVelCascadeInit(&ctrl, &c));
    YawVelCascadeFeedback_s fb = {.world_angle_rad = 0.0, .world_rate_rad_s = 0.0f,
        .mechanical_rad = 0.0f, .joint_velocity_rad_s = 0.0f, .age_s = 0.002f, .valid = true};
    YawVelCascadeReference_s ref = {.position_rad = 0.05, .velocity_rad_s = 0.0f,
        .acceleration_rad_s2 = 0.0f, .age_s = 0.0f, .valid = true};
    YawVelCascadeOutput_s out;

    /* Bumpless seed at 0.05 rad -> first filtered ref equals 0.05 rad. */
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);
    assert(ctrl.ref_pos_seeded && fabs(ctrl.ref_pos_filtered_rad - 0.05) < 1e-6);
    assert(ctrl.integral_rad_s > 0.0f);

    /* Step ref to 0.25 rad -> filtered ref lags smoothly behind 0.25 rad. */
    ref.position_rad = 0.25;
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);
    assert(ctrl.ref_pos_filtered_rad > 0.05 && ctrl.ref_pos_filtered_rad < 0.07);
    assert(fabs(out.position_error_rad - 0.25) < 1e-6);

    /* Integral saturates safely at 0.20 rad/s during low-speed hold within 0.06 rad. */
    ctrl.ref_pos_filtered_rad = 0.04;
    ref.position_rad = 0.04;
    for (int i = 0; i < 600; ++i)
    {
        assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);
    }
    assert(fabsf(ctrl.integral_rad_s - 0.20f) < 1e-5f);

    /* Fast motion bleeds integral down safely. */
    ref.velocity_rad_s = 1.0f;
    float prev_i = ctrl.integral_rad_s;
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);
    assert(ctrl.integral_rad_s < prev_i);

    /* Reset clears 2-DOF ref filter seed and integral. */
    YawVelCascadeReset(&ctrl);
    assert(!ctrl.ref_pos_seeded && ctrl.ref_pos_filtered_rad == 0.0 && ctrl.integral_rad_s == 0.0f);
}

int main(void)
{
    TestConfigValidation();
    TestBaseRate3D();
    TestControlLawAndLimits();
    TestFaultLatchAndReset();
    TestNotchDamperAndAccelFF();
    TestAccelFFReversal();
    TestAccelFFBypassAndReset();
    Test2DofRefAlignmentAndAntiStictionKi();
    printf("test_yaw_velocity_cascade: ALL PASSED\n");
    return 0;
}
