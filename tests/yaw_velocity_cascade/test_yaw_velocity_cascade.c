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
    assert(YawVelCascadeInit(&ctrl, &c));
    fb.mechanical_rad = 0.5f;
    ref.position_rad = 0.30;
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);
    assert(out.velocity_cmd_rad_s > 0.0f);
    fb.mechanical_rad = 0.92f; /* inside upper soft margin */
    assert(YawVelCascadeStep(&ctrl, &fb, &ref, 0.002f, &out) == YAW_VC_OK);
    assert(out.velocity_cmd_rad_s == 0.0f);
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

int main(void)
{
    TestConfigValidation();
    TestBaseRate3D();
    TestControlLawAndLimits();
    TestFaultLatchAndReset();
    printf("test_yaw_velocity_cascade: ALL PASSED\n");
    return 0;
}
