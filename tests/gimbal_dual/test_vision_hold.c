#include "dual_gimbal.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static DualGimbalConfig_s MakeConfig(void)
{
    DualGimbalConfig_s c = {0};
    c.installed_axes = GIMBAL_BOTH_AXES;
    c.hardware_confirmed = true;
    c.max_step_ms = 10U;
    c.remote_timeout_ms = 400U;
    c.imu_timeout_ms = 20U;
    c.motor_timeout_ms = 100U;
    c.vision_timeout_ms = 100U;
    c.velocity_feedforward = true;
    c.auto_arm_centered_manual = true;
    c.auto_rearm_centered_manual = true;
    c.yaw_control_mode = GIMBAL_YAW_CTRL_VELOCITY_CASCADE;
    c.yaw_velocity = (YawVelCascadeConfig_s){
        .kp_out_s = 7.5f,
        .velocity_limit_rad_s = 5.2f,
        .velocity_slew_rad_s2 = 95.0f,
        .base_rate_lpf_tau_s = 0.0f,
        .tracking_error_limit_rad = 0.5f,
        .maximum_measured_rate_rad_s = 6.0f,
        .dt_min_s = 0.001f,
        .dt_max_s = 0.010f,
        .feedback_timeout_s = 0.020f,
        .reference_timeout_s = 0.100f,
        .limit_enabled = false,
        .velocity_feedforward = true,
        .base_rate_feedforward = false,
        .notch_freq_hz = 2.1f,
        .notch_z_num = 0.24f,
        .notch_z_den = 1.05f,
        .accel_ff_s = 0.045f,
        .ref_lpf_tau_s = 0.085f,
        .ki_out_s2 = 0.0f
    };
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        c.axis[i].trajectory = (GimbalTrajectoryConfig_s){
            .max_rate_rad_s = 3.0f,
            .acceleration_rad_s2 = 18.0f,
            .deceleration_rad_s2 = 18.0f,
            .tracking_window_rad = 0.2f
        };
        c.axis[i].maximum_tracking_error_rad = 0.5f;
        c.axis[i].maximum_measured_rate_rad_s = 6.0f;
        c.axis[i].maximum_temperature_c = 60.0f;
        c.axis[i].lqr = (YawConfig){
            .inertia_kg_m2 = 0.023f,
            .damping_nm_s_rad = 0.06f,
            .coulomb_nm = 0.076f,
            .k_position = 45.0f,
            .k_velocity = 1.55f,
            .k_integral = 6.0f,
            .integral_limit_nm = 1.5f,
            .antiwindup_rate_s = 2.0f,
            .coulomb_velocity_rad_s = 0.04f,
            .eso_bandwidth_rad_s = 20.0f,
            .eso_gain = 0.0f,
            .disturbance_limit_nm = 2.0f,
            .compensation_limit_nm = 1.0f,
            .compensation_slew_nm_s = 3.0f,
            .torque_limit_nm = 4.0f,
            .torque_slew_nm_s = 180.0f,
            .dt_min_s = 0.001f,
            .dt_max_s = 0.010f,
            .feedback_timeout_s = 0.020f,
            .reference_timeout_s = 0.100f,
            .position_min_rad = -100.0f,
            .position_max_rad = 100.0f,
            .velocity_limit_rad_s = 6.0f,
            .tracking_error_limit_rad = 0.5f
        };
    }
    c.axis[GIMBAL_PITCH].limit_enabled = true;
    c.axis[GIMBAL_PITCH].mechanical_min_rad = -100.0f;
    c.axis[GIMBAL_PITCH].mechanical_max_rad = 100.0f;
    c.axis[GIMBAL_PITCH].soft_margin_rad = 0.09f;
    c.axis[GIMBAL_PITCH].gravity_cos_nm = 1.334f;
    c.axis[GIMBAL_PITCH].gravity_sin_nm = 0.091f;
    return c;
}

int main(void)
{
    DualGimbal_s g;
    DualGimbalConfig_s cfg = MakeConfig();
    assert(DualGimbalInit(&g, &cfg));

    uint32_t t = 10U;
    DualGimbalFeedback_s fb = {
        .angle_rad = {0.0, 0.0},
        .mechanical_rad = {0.0f, 0.0f},
        .rate_rad_s = {0.0f, 0.0f},
        .joint_velocity_rad_s = {0.0f, 0.0f},
        .temperature_c = {25.0f, 25.0f},
        .attitude_ms = t,
        .motor_ms = {t, t},
        .reference_id = 1U,
        .drive_ready_mask = GIMBAL_BOTH_AXES,
        .attitude_valid = true,
        .installation_confirmed = true
    };
    DualGimbalRequest_s req = {
        .mode = DUAL_GIMBAL_MANUAL,
        .axes = GIMBAL_BOTH_AXES,
        .centered = true,
        .valid = true,
        .received_ms = t
    };

    /* Auto-arm centered manual over 300 ms. */
    for (unsigned i = 0U; i < 160U; ++i)
    {
        t += 2U;
        fb.attitude_ms = fb.motor_ms[0] = fb.motor_ms[1] = t;
        req.received_ms = t;
        DualGimbalStep(&g, &req, NULL, &fb, t);
    }
    assert(g.status.enabled_mask == GIMBAL_BOTH_AXES && g.status.fault == 0U);

    /* Activate vision tracking toward yaw=+0.20, pitch=+0.15. */
    DualGimbalTrackTarget_s vt = {
        .active = true,
        .angle_rad = {0.20, 0.15},
        .rate_rad_s = {0.0f, 0.0f},
        .rate_valid_mask = 0U
    };
    DualGimbalSetTrackTarget(&g, &vt);
    for (unsigned i = 0U; i < 20U; ++i)
    {
        t += 2U;
        fb.attitude_ms = fb.motor_ms[0] = fb.motor_ms[1] = t;
        req.received_ms = t;
        assert(DualGimbalStep(&g, &req, NULL, &fb, t));
    }
    assert(g.status.reference[GIMBAL_YAW].angle_rad > 0.005);
    assert(g.status.reference[GIMBAL_PITCH].angle_rad > 0.005);
    assert(g.status.axis[GIMBAL_PITCH].torque_nm > 0.5f);

    /* Simulate target loss while gimbal is physically at (0.08, 0.05). */
    fb.angle_rad[GIMBAL_YAW] = 0.08;
    fb.angle_rad[GIMBAL_PITCH] = 0.05;
    fb.mechanical_rad[GIMBAL_PITCH] = 0.05f;
    DualGimbalSetTrackTarget(&g, NULL);
    t += 2U;
    fb.attitude_ms = fb.motor_ms[0] = fb.motor_ms[1] = t;
    req.received_ms = t;
    assert(DualGimbalStep(&g, &req, NULL, &fb, t));
    assert(g.status.enabled_mask == GIMBAL_BOTH_AXES);
    assert(g.status.fault == 0U);
    assert(fabs(g.status.reference[GIMBAL_YAW].angle_rad - 0.08) < 1e-6);
    assert(fabs(g.status.reference[GIMBAL_PITCH].angle_rad - 0.05) < 1e-6);
    /* Gravity compensation stays alive (no droop on target loss!). */
    assert(g.status.axis[GIMBAL_PITCH].gravity_nm > 1.0f);
    assert(g.status.axis[GIMBAL_PITCH].torque_nm > 1.0f);

    /* Automatic recovery when new target arrives. */
    vt.angle_rad[GIMBAL_YAW] = 0.12;
    vt.angle_rad[GIMBAL_PITCH] = 0.09;
    DualGimbalSetTrackTarget(&g, &vt);
    for (unsigned i = 0U; i < 10U; ++i)
    {
        t += 2U;
        fb.attitude_ms = fb.motor_ms[0] = fb.motor_ms[1] = t;
        req.received_ms = t;
        assert(DualGimbalStep(&g, &req, NULL, &fb, t));
    }
    assert(g.status.reference[GIMBAL_YAW].angle_rad > 0.082);
    assert(g.status.reference[GIMBAL_PITCH].angle_rad > 0.052);
    assert(g.status.fault == 0U);

    puts("PASS: hold-on-loss vision tracking preserves gravity compensation and auto-recovers");
    return 0;
}
