#include "dual_gimbal.h"
#include "dual_runtime.h"
#include "friction_guard.h"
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

static bool DummySendDm(void *ctx, const DmMitFrame_s frames[2], uint8_t mask, bool em)
{
    (void)ctx;
    (void)frames;
    (void)mask;
    (void)em;
    return true;
}

static bool DummySendHt(void *ctx, const HtFdcanFrame_s *frame, bool em)
{
    (void)ctx;
    (void)frame;
    (void)em;
    return true;
}

static void TestWorldVisionFullPitchSweepOrder(void)
{
    DualRuntimeConfig_s rcfg = {0};
    rcfg.control = MakeConfig();
    rcfg.remote = (DualRemoteConfig_s){
        .channel = {0U, 1U},
        .direction = {-1, 1},
        .max_rate_rad_s = {0.8f, 0.8f},
        .deadband = 0.05f,
        .expo = 0.0f,
        .timeout_ms = 400U,
        .manual_only = true,
        .direct_manual_control = true
    };
    rcfg.yaw_ht_drive = (HtFdcanDriveConfig_s){
        .control_mode = HT_CTRL_VELOCITY,
        .protocol = {
            .motor_id = 1U,
            .expected_model = "5036_02",
            .control_format = HT_FORMAT_TINT16,
            .classic_can = true,
            .motor_rad_per_joint_rad = 1.0f,
            .direction = 1,
            .velocity_limit_rad_s = 5.2f,
            .torque_ff_limit_nm = 2.0f,
            .command_timeout_ms = 10U,
            .transport_confirmed = true,
            .velocity_protocol_confirmed = true,
            .global_torque_limit_confirmed = true,
            .comm_timeout_confirmed = true
        },
        .power_up_delay_ms = 500U,
        .feedback_timeout_ms = 100U,
        .setup_timeout_ms = 3000U,
        .retry_ms = 20U,
        .stop_velocity_limit_rad_s = 0.5f,
        .stop_torque_limit_nm = 0.5f,
        .run_velocity_limit_rad_s = 5.2f,
        .run_torque_limit_nm = 2.0f,
        .max_position_error_rad = 0.5f,
        .encoder_confirmed = true
    };
    rcfg.drive[GIMBAL_PITCH] = (DmMitDriveConfig_s){
        .protocol = {
            .esc_id = 0x04U,
            .master_id = 0x54U,
            .pmax_rad = 12.5f,
            .vmax_rad_s = 30.0f,
            .tmax_nm = 10.0f,
            .motor_torque_limit_nm = 4.0f,
            .joint_torque_limit_nm = 4.0f,
            .direction = 1,
            .motor_rad_per_joint_rad = 1.0f,
            .command_timeout_ms = 10U,
            .protocol_confirmed = true
        },
        .position_zero_motor_rad = 0.0f,
        .position_wrap_rad = 25.0f,
        .temperature_limit_c = 60.0f,
        .feedback_timeout_ms = 100U,
        .setup_timeout_ms = 3000U,
        .retry_ms = 20U,
        .encoder_confirmed = true
    };
    rcfg.send_ht = DummySendHt;
    rcfg.minimum_cos_pitch = 0.2f;
    rcfg.installation_confirmed = true;
    rcfg.output_enabled = false;
    rcfg.full_pitch_sweep_mode = true;

    DualRuntime_s rt;
    uint32_t t = 100U;
    assert(DualRuntimeInit(&rt, &rcfg, DummySendDm, NULL, t));
    assert(rt.status.configuration_valid);

    t += 2U;

    /* Seed differing sweep/mechanical vs raw IMU attitude to catch overwrite bug. */
    rt.yaw_sweep_seeded = true;
    rt.yaw_sweep_imu_active = true;
    rt.yaw_sweep_angle_rad = 1.50;
    rt.yaw_sweep_prev_imu_rad = 0.20f;
    rt.yaw_sweep_prev_mech_rad = 0.0f;
    rt.feedback.mechanical_rad[GIMBAL_YAW] = 0.0f;
    rt.feedback.mechanical_rad[GIMBAL_PITCH] = 0.10f;
    rt.feedback.motor_ms[GIMBAL_YAW] = t;
    rt.feedback.motor_ms[GIMBAL_PITCH] = t;

    /* 1. DualRuntimeAttitude overwrites feedback.angle_rad with raw IMU angles. */
    AttitudeOutput_s att = {
        .yaw_rad = 0.20f,
        .yaw_unwrapped_rad = 0.20,
        .pitch_rad = 0.25f,
        .roll_rad = 0.0f,
        .gyro_rad_s = {0.0f, 0.0f, 0.0f},
        .sample_ms = t,
        .state = ATTITUDE_TRACKING,
        .valid = true,
        .heading_valid = true,
        .yaw_continuous = true,
        .fault = 0U
    };
    DualRuntimeAttitude(&rt, &att, 1U, true);
    assert(fabs(rt.feedback.angle_rad[GIMBAL_YAW] - 0.20) < 1e-6);
    assert(fabs(rt.feedback.angle_rad[GIMBAL_PITCH] - 0.25) < 1e-6);

    /* 2. Pass world-frame target; mapping must run AFTER ApplyFullPitchSweepFeedback. */
    DualGimbalTrackTarget_s world_vt = {
        .active = true,
        .angle_rad = {0.30, 0.35},
        .rate_rad_s = {0.5f, 0.2f},
        .rate_valid_mask = GIMBAL_BOTH_AXES
    };
    DualRuntimeSetWorldVisionTrack(&rt, &world_vt);

    /* Provide valid centered manual RC input. */
    DbusInput_s rc_in = {
        .channel = {0.0f, 0.0f, 0.0f, 0.0f},
        .received_ms = t,
        .sequence = 1U,
        .valid = true
    };
    DualRuntimeRemoteInput(&rt, &rc_in);

    /* Keep motor feedback fresh and healthy across step. */
    rt.drive[GIMBAL_PITCH].have_feedback = true;
    rt.drive[GIMBAL_PITCH].feedback.received_ms = t;
    rt.drive[GIMBAL_PITCH].feedback.mos_temperature_c = 25U;
    rt.drive[GIMBAL_PITCH].feedback.rotor_temperature_c = 25U;
    rt.drive[GIMBAL_PITCH].mechanical_rad = 0.10f;
    rt.drive[GIMBAL_PITCH].state = DM_MIT_READY;
    rt.drive[GIMBAL_PITCH].mode_confirmed = true;
    rt.yaw_ht.have_feedback = true;
    rt.yaw_ht.feedback.received_ms = t;
    rt.yaw_ht.feedback.mode = HT_MODE_STOP;
    rt.yaw_ht.feedback.fault_code = 0U;
    rt.yaw_ht.mechanical_rad = 0.0;
    rt.yaw_ht.state = HT_DRIVE_READY;
    rt.yaw_ht.model_confirmed = true;

    DualRuntimeStep(&rt, t);

    /* Verify ApplyFullPitchSweepFeedback ran and mapping used {1.50, 0.10}. */
    assert(fabs(rt.feedback.angle_rad[GIMBAL_YAW] - 1.50) < 1e-6);
    assert(fabs(rt.feedback.angle_rad[GIMBAL_PITCH] - 0.10) < 1e-6);
    assert(rt.control.track_target.active);
    assert(fabs(rt.control.track_target.angle_rad[GIMBAL_YAW] - 1.60) < 1e-5);
    assert(fabs(rt.control.track_target.angle_rad[GIMBAL_PITCH] - 0.20) < 1e-5);
    assert(rt.control.track_target.rate_valid_mask == GIMBAL_BOTH_AXES);
    assert(fabsf(rt.control.track_target.rate_rad_s[GIMBAL_YAW] - 0.5f) < 1e-6f);
    assert(fabsf(rt.control.track_target.rate_rad_s[GIMBAL_PITCH] - 0.2f) < 1e-6f);
    assert(rt.control.status.fault == 0U);

    /* 3. Armed tracking moves toward {1.60, 0.20}; target loss locks at {1.50, 0.10}. */
    rt.control.status.needs_off = false;
    rt.control.boot_armed_once = true;
    rt.control.status.boot_armed_once = true;
    rt.control.status.enabled_mask = GIMBAL_BOTH_AXES;
    rt.control.status.mode = DUAL_GIMBAL_MANUAL;
    rt.control.reference_id = 1U;
    rt.control.status.reference[GIMBAL_YAW].angle_rad = 1.50;
    rt.control.status.reference[GIMBAL_PITCH].angle_rad = 0.10;
    rt.drive[GIMBAL_PITCH].feedback.state = 1U;
    rt.drive[GIMBAL_PITCH].feedback.on = true;
    rt.drive[GIMBAL_PITCH].state = DM_MIT_RUNNING;
    rt.drive[GIMBAL_PITCH].mode_confirmed = true;
    rt.yaw_ht.state = HT_DRIVE_RUNNING;
    rt.yaw_ht.model_confirmed = true;
    rt.yaw_ht.feedback.mode = HT_MODE_VEL;
    rt.yaw_ht.feedback.fault_code = 0U;

    /* One armed tracking step so prev_track_active is latched true. */
    t += 2U;
    att.sample_ms = t;
    DualRuntimeAttitude(&rt, &att, 1U, true);
    rc_in.received_ms = t;
    rc_in.sequence = 2U;
    DualRuntimeRemoteInput(&rt, &rc_in);
    rt.drive[GIMBAL_PITCH].feedback.received_ms = t;
    rt.yaw_ht.feedback.received_ms = t;
    DualRuntimeStep(&rt, t);
    assert(rt.control.prev_track_active);
    assert(rt.control.status.fault == 0U);
    assert(rt.control.status.reference[GIMBAL_YAW].angle_rad > 1.50);
    assert(rt.control.status.reference[GIMBAL_PITCH].angle_rad > 0.10);

    /* Now lose the target while gimbal feedback is still {1.50, 0.10}. */
    DualRuntimeSetWorldVisionTrack(&rt, NULL);
    t += 2U;
    att.sample_ms = t;
    DualRuntimeAttitude(&rt, &att, 1U, true);
    rc_in.received_ms = t;
    rc_in.sequence = 3U;
    DualRuntimeRemoteInput(&rt, &rc_in);
    rt.drive[GIMBAL_PITCH].feedback.received_ms = t;
    rt.yaw_ht.feedback.received_ms = t;
    DualRuntimeStep(&rt, t);
    assert(!rt.control.track_target.active);
    assert(rt.control.status.fault == 0U);
    assert(fabs(rt.control.status.reference[GIMBAL_YAW].angle_rad - 1.50) < 1e-5);
    assert(fabs(rt.control.status.reference[GIMBAL_PITCH].angle_rad - 0.10) < 1e-5);
    assert(rt.control.status.axis[GIMBAL_PITCH].gravity_nm > 1.0f);
}

static DualRuntimeConfig_s MakeSweepRuntimeConfig(void)
{
    DualRuntimeConfig_s rcfg = {0};
    rcfg.control = MakeConfig();
    rcfg.remote = (DualRemoteConfig_s){
        .channel = {0U, 1U},
        .direction = {-1, 1},
        .max_rate_rad_s = {0.8f, 0.8f},
        .deadband = 0.05f,
        .expo = 0.0f,
        .timeout_ms = 400U,
        .manual_only = true,
        .direct_manual_control = true
    };
    rcfg.yaw_ht_drive = (HtFdcanDriveConfig_s){
        .control_mode = HT_CTRL_VELOCITY,
        .protocol = {
            .motor_id = 1U,
            .expected_model = "5036_02",
            .control_format = HT_FORMAT_TINT16,
            .classic_can = true,
            .motor_rad_per_joint_rad = 1.0f,
            .direction = 1,
            .velocity_limit_rad_s = 5.2f,
            .torque_ff_limit_nm = 2.0f,
            .command_timeout_ms = 10U,
            .transport_confirmed = true,
            .velocity_protocol_confirmed = true,
            .global_torque_limit_confirmed = true,
            .comm_timeout_confirmed = true
        },
        .power_up_delay_ms = 500U,
        .feedback_timeout_ms = 100U,
        .setup_timeout_ms = 3000U,
        .retry_ms = 20U,
        .stop_velocity_limit_rad_s = 0.5f,
        .stop_torque_limit_nm = 0.5f,
        .run_velocity_limit_rad_s = 5.2f,
        .run_torque_limit_nm = 2.0f,
        .max_position_error_rad = 0.5f,
        .encoder_confirmed = true
    };
    rcfg.drive[GIMBAL_PITCH] = (DmMitDriveConfig_s){
        .protocol = {
            .esc_id = 0x04U,
            .master_id = 0x54U,
            .pmax_rad = 12.5f,
            .vmax_rad_s = 30.0f,
            .tmax_nm = 10.0f,
            .motor_torque_limit_nm = 4.0f,
            .joint_torque_limit_nm = 4.0f,
            .direction = 1,
            .motor_rad_per_joint_rad = 1.0f,
            .command_timeout_ms = 10U,
            .protocol_confirmed = true
        },
        .position_zero_motor_rad = 0.0f,
        .position_wrap_rad = 25.0f,
        .temperature_limit_c = 60.0f,
        .feedback_timeout_ms = 100U,
        .setup_timeout_ms = 3000U,
        .retry_ms = 20U,
        .encoder_confirmed = true
    };
    rcfg.send_ht = DummySendHt;
    rcfg.minimum_cos_pitch = 0.2f;
    rcfg.installation_confirmed = true;
    rcfg.output_enabled = false;
    rcfg.full_pitch_sweep_mode = true;
    return rcfg;
}

static void ArmRuntimeForTest(DualRuntime_s *rt, uint32_t t, double yaw_angle, float pitch_angle)
{
    rt->yaw_sweep_seeded = true;
    rt->yaw_sweep_imu_active = true;
    rt->yaw_sweep_angle_rad = yaw_angle;
    rt->yaw_sweep_prev_imu_rad = (float)yaw_angle;
    rt->yaw_sweep_prev_mech_rad = (float)yaw_angle;
    rt->drive[GIMBAL_PITCH].have_feedback = true;
    rt->drive[GIMBAL_PITCH].feedback.received_ms = t;
    rt->drive[GIMBAL_PITCH].feedback.mos_temperature_c = 25U;
    rt->drive[GIMBAL_PITCH].feedback.rotor_temperature_c = 25U;
    rt->drive[GIMBAL_PITCH].feedback.state = 1U;
    rt->drive[GIMBAL_PITCH].feedback.on = true;
    rt->drive[GIMBAL_PITCH].mechanical_rad = pitch_angle;
    rt->drive[GIMBAL_PITCH].state = DM_MIT_RUNNING;
    rt->drive[GIMBAL_PITCH].mode_confirmed = true;
    rt->yaw_ht.have_feedback = true;
    rt->yaw_ht.feedback.received_ms = t;
    rt->yaw_ht.feedback.mode = HT_MODE_VEL;
    rt->yaw_ht.feedback.fault_code = 0U;
    rt->yaw_ht.mechanical_rad = yaw_angle;
    rt->yaw_ht.state = HT_DRIVE_RUNNING;
    rt->yaw_ht.model_confirmed = true;
    rt->control.status.needs_off = false;
    rt->control.boot_armed_once = true;
    rt->control.status.boot_armed_once = true;
    rt->control.status.enabled_mask = GIMBAL_BOTH_AXES;
    rt->control.status.mode = DUAL_GIMBAL_MANUAL;
    rt->control.previous_mode = DUAL_GIMBAL_MANUAL;
    rt->control.previous_axes = GIMBAL_BOTH_AXES;
    rt->control.have_step = true;
    rt->control.last_ms = t;
    rt->control.reference_id = 1U;
    rt->control.status.reference[GIMBAL_YAW].angle_rad = yaw_angle;
    rt->control.status.reference[GIMBAL_YAW].rate_rad_s = 0.0f;
    rt->control.status.reference[GIMBAL_YAW].acceleration_rad_s2 = 0.0f;
    rt->control.status.reference[GIMBAL_PITCH].angle_rad = (double)pitch_angle;
    rt->control.status.reference[GIMBAL_PITCH].rate_rad_s = 0.0f;
    rt->control.status.reference[GIMBAL_PITCH].acceleration_rad_s2 = 0.0f;
}

static void TestYawSoftSpanClampAndUnwrap(void)
{
    static const double kPiOver3 = 1.04719755119659774615;
    const double center = 0.20;
    const double yaw_max = center + kPiOver3;
    const double yaw_min = center - kPiOver3;

    DualRuntimeConfig_s rcfg = MakeSweepRuntimeConfig();
    DualRuntime_s rt;
    uint32_t t = 100U;
    uint32_t seq = 1U;
    assert(DualRuntimeInit(&rt, &rcfg, DummySendDm, NULL, t));
    DualRuntimeSetYawSoftSpan(&rt, true, center, kPiOver3);
    ArmRuntimeForTest(&rt, t, yaw_max - 0.005, 0.0f);

    /* (a) Manual push past +60 deg clamps at yaw_max without DUAL_FAULT_LIMIT. */
    AttitudeOutput_s att = {
        .yaw_rad = (float)(yaw_max - 0.005),
        .yaw_unwrapped_rad = yaw_max - 0.005,
        .pitch_rad = 0.0f,
        .sample_ms = t,
        .state = ATTITUDE_TRACKING,
        .valid = true,
        .heading_valid = true,
        .yaw_continuous = true,
        .fault = 0U
    };
    DbusInput_s rc_in = {.channel = {-1.0f, 0.0f, 0.0f, 0.0f}, .received_ms = t, .sequence = seq++, .valid = true};
    for (unsigned k = 0U; k < 80U; ++k)
    {
        t += 2U;
        att.sample_ms = t;
        DualRuntimeAttitude(&rt, &att, 1U, true);
        rc_in.received_ms = t;
        rc_in.sequence = seq++;
        DualRuntimeRemoteInput(&rt, &rc_in);
        rt.drive[GIMBAL_PITCH].feedback.received_ms = t;
        rt.yaw_ht.feedback.received_ms = t;
        DualRuntimeStep(&rt, t);
        assert(rt.control.status.fault == 0U);
        assert(rt.control.status.reference[GIMBAL_YAW].angle_rad <= yaw_max + 1e-6);
    }
    assert(fabs(rt.control.status.reference[GIMBAL_YAW].angle_rad - yaw_max) < 1e-5);
    assert(fabsf(rt.control.status.reference[GIMBAL_YAW].rate_rad_s) < 1e-6f);

    /* Reversing stick moves inward immediately. */
    rc_in.channel[0] = 1.0f;
    for (unsigned k = 0U; k < 10U; ++k)
    {
        t += 2U;
        att.sample_ms = t;
        DualRuntimeAttitude(&rt, &att, 1U, true);
        rc_in.received_ms = t;
        rc_in.sequence = seq++;
        DualRuntimeRemoteInput(&rt, &rc_in);
        rt.drive[GIMBAL_PITCH].feedback.received_ms = t;
        rt.yaw_ht.feedback.received_ms = t;
        DualRuntimeStep(&rt, t);
        assert(rt.control.status.fault == 0U);
    }
    assert(rt.control.status.reference[GIMBAL_YAW].angle_rad < yaw_max - 1e-4);

    /* Manual push past -60 deg clamps cleanly at yaw_min. */
    ArmRuntimeForTest(&rt, t, yaw_min + 0.005, 0.0f);
    att.yaw_rad = (float)(yaw_min + 0.005);
    att.yaw_unwrapped_rad = yaw_min + 0.005;
    rc_in.channel[0] = 1.0f;
    for (unsigned k = 0U; k < 80U; ++k)
    {
        t += 2U;
        att.sample_ms = t;
        DualRuntimeAttitude(&rt, &att, 1U, true);
        rc_in.received_ms = t;
        rc_in.sequence = seq++;
        DualRuntimeRemoteInput(&rt, &rc_in);
        rt.drive[GIMBAL_PITCH].feedback.received_ms = t;
        rt.yaw_ht.feedback.received_ms = t;
        DualRuntimeStep(&rt, t);
        assert(rt.control.status.fault == 0U);
        assert(rt.control.status.reference[GIMBAL_YAW].angle_rad >= yaw_min - 1e-6);
    }
    assert(fabs(rt.control.status.reference[GIMBAL_YAW].angle_rad - yaw_min) < 1e-5);

    /* (b) World vision target at +120 deg clamps to +60 deg;
     *     sitting at +60.5 deg, target at -120 deg (180.5 deg away) unwraps
     *     relative to center and clamps to -60 deg (NOT +60 deg). */
    const double yaw_over = yaw_max + 0.0087266; /* +60.5 deg from center */
    ArmRuntimeForTest(&rt, t, yaw_over, 0.0f);
    att.yaw_rad = (float)yaw_over;
    att.yaw_unwrapped_rad = yaw_over;
    rc_in.channel[0] = 0.0f;
    DualGimbalTrackTarget_s wvt = {.active = true, .angle_rad = {center + 2.0943951, 0.0}};
    DualRuntimeSetWorldVisionTrack(&rt, &wvt);
    t += 2U;
    att.sample_ms = t;
    DualRuntimeAttitude(&rt, &att, 1U, true);
    rc_in.received_ms = t;
    rc_in.sequence = seq++;
    DualRuntimeRemoteInput(&rt, &rc_in);
    rt.drive[GIMBAL_PITCH].feedback.received_ms = t;
    rt.yaw_ht.feedback.received_ms = t;
    DualRuntimeStep(&rt, t);
    assert(rt.control.status.fault == 0U);
    assert(rt.control.track_target.active);
    assert(fabs(rt.control.track_target.angle_rad[GIMBAL_YAW] - yaw_max) < 1e-5);

    /* Target at -120 deg from center while Yaw sits at +60.5 deg. */
    wvt.angle_rad[GIMBAL_YAW] = center - 2.0943951;
    DualRuntimeSetWorldVisionTrack(&rt, &wvt);
    t += 2U;
    att.sample_ms = t;
    DualRuntimeAttitude(&rt, &att, 1U, true);
    rc_in.received_ms = t;
    rc_in.sequence = seq++;
    DualRuntimeRemoteInput(&rt, &rc_in);
    rt.drive[GIMBAL_PITCH].feedback.received_ms = t;
    rt.yaw_ht.feedback.received_ms = t;
    DualRuntimeStep(&rt, t);
    assert(rt.control.status.fault == 0U);
    assert(rt.control.track_target.active);
    assert(fabs(rt.control.track_target.angle_rad[GIMBAL_YAW] - yaw_min) < 1e-4);
}

static void TestBootPitchLevelingTrajectory(void)
{
    DualRuntimeConfig_s rcfg = MakeSweepRuntimeConfig();
    DualRuntime_s rt;
    uint32_t t = 100U;
    uint32_t seq = 1U;
    assert(DualRuntimeInit(&rt, &rcfg, DummySendDm, NULL, t));
    ArmRuntimeForTest(&rt, t, 0.0, -0.79f);

    double pitch = -0.79;
    AttitudeOutput_s att = {
        .yaw_rad = 0.0f,
        .yaw_unwrapped_rad = 0.0,
        .pitch_rad = (float)pitch,
        .sample_ms = t,
        .state = ATTITUDE_TRACKING,
        .valid = true,
        .heading_valid = true,
        .yaw_continuous = true,
        .fault = 0U
    };
    DbusInput_s rc_in = {.received_ms = t, .sequence = seq++, .valid = true};
    for (unsigned k = 0U; k < 450U; ++k)
    {
        t += 2U;
        double pitch_target = (double)rt.drive[GIMBAL_PITCH].mechanical_rad - pitch;
        DualGimbalTrackTarget_s lvl = {.active = true, .angle_rad = {0.0, pitch_target}};
        DualRuntimeSetVisionTrack(&rt, &lvl);
        att.pitch_rad = (float)pitch;
        att.sample_ms = t;
        DualRuntimeAttitude(&rt, &att, 1U, true);
        rc_in.received_ms = t;
        rc_in.sequence = seq++;
        DualRuntimeRemoteInput(&rt, &rc_in);
        rt.drive[GIMBAL_PITCH].mechanical_rad = (float)pitch;
        rt.drive[GIMBAL_PITCH].feedback.received_ms = t;
        rt.yaw_ht.feedback.received_ms = t;
        DualRuntimeStep(&rt, t);
        assert(rt.control.status.fault == 0U);
        /* Idealized plant follows reference smoothly. */
        pitch = rt.control.status.reference[GIMBAL_PITCH].angle_rad;
    }
    assert(fabs(pitch) < 0.01);
    assert(fabsf(rt.control.status.reference[GIMBAL_PITCH].rate_rad_s) < 0.02f);
    assert(fabsf(rt.control.status.reference[GIMBAL_PITCH].acceleration_rad_s2) < 1.0f);

    /* Switching to inactive world vision target holds at 0.0 rad with gravity comp. */
    DualRuntimeSetWorldVisionTrack(&rt, NULL);
    t += 2U;
    att.pitch_rad = (float)pitch;
    att.sample_ms = t;
    DualRuntimeAttitude(&rt, &att, 1U, true);
    rc_in.received_ms = t;
    rc_in.sequence = seq++;
    DualRuntimeRemoteInput(&rt, &rc_in);
    rt.drive[GIMBAL_PITCH].mechanical_rad = (float)pitch;
    rt.drive[GIMBAL_PITCH].feedback.received_ms = t;
    rt.yaw_ht.feedback.received_ms = t;
    DualRuntimeStep(&rt, t);
    assert(rt.control.status.fault == 0U);
    assert(!rt.control.track_target.active);
    assert(fabs(rt.control.status.reference[GIMBAL_PITCH].angle_rad) < 0.01);
    assert(rt.control.status.axis[GIMBAL_PITCH].gravity_nm > 1.0f);
}

static void TestDualRuntimeAxesHealthy(void)
{
    uint32_t now = 1000U;
    DualRuntimeStatus_s st = {0};
    st.configuration_valid = true;
    st.output_gate = true;
    st.attitude_valid_for_control = true;
    st.control.fault = 0U;
    st.control.enabled_mask = GIMBAL_BOTH_AXES;
    st.motor_running_mask = GIMBAL_BOTH_AXES;
    st.configuration.drive[GIMBAL_PITCH].feedback_timeout_ms = 100U;
    st.configuration.yaw_ht_drive.feedback_timeout_ms = 100U;

    st.drive_fault[GIMBAL_PITCH] = 0U;
    st.drive_state[GIMBAL_PITCH] = DM_MIT_RUNNING;
    st.motor_seen[GIMBAL_PITCH] = true;
    st.motor[GIMBAL_PITCH].received_ms = now;

    st.yaw_ht_fault = 0U;
    st.yaw_ht_state = HT_DRIVE_RUNNING;
    st.yaw_ht_seen = true;
    st.yaw_ht_motor.fault_code = 0U;
    st.yaw_ht_motor.received_ms = now;

    assert(DualRuntimeAxesHealthy(&st, now));
    assert(!DualRuntimeAxesHealthy(NULL, now));

    /* Pitch faults / dropout / non-running */
    DualRuntimeStatus_s bad = st;
    bad.drive_fault[GIMBAL_PITCH] = 1U;
    assert(!DualRuntimeAxesHealthy(&bad, now));

    bad = st;
    bad.drive_state[GIMBAL_PITCH] = DM_MIT_READY;
    assert(!DualRuntimeAxesHealthy(&bad, now));

    bad = st;
    bad.motor[GIMBAL_PITCH].received_ms = now - 101U;
    assert(!DualRuntimeAxesHealthy(&bad, now));

    /* Yaw faults / dropout / non-running / motor fault_code */
    bad = st;
    bad.yaw_ht_fault = 1U;
    assert(!DualRuntimeAxesHealthy(&bad, now));

    bad = st;
    bad.yaw_ht_state = HT_DRIVE_FAULT;
    assert(!DualRuntimeAxesHealthy(&bad, now));

    bad = st;
    bad.yaw_ht_motor.fault_code = 2U;
    assert(!DualRuntimeAxesHealthy(&bad, now));

    bad = st;
    bad.yaw_ht_motor.received_ms = now - 101U;
    assert(!DualRuntimeAxesHealthy(&bad, now));

    /* Control fault / IMU invalid */
    bad = st;
    bad.control.fault = DUAL_FAULT_MOTOR;
    assert(!DualRuntimeAxesHealthy(&bad, now));

    bad = st;
    bad.attitude_valid_for_control = false;
    assert(!DualRuntimeAxesHealthy(&bad, now));
}

static void TestYawEncoderFeedbackAndVision(void)
{
    static const double kPiOver3 = 1.04719755119659774615;
    DualRuntimeConfig_s rcfg = MakeSweepRuntimeConfig();
    rcfg.yaw_use_encoder_feedback = true;
    DualRuntime_s rt;
    uint32_t t = 100U;
    uint32_t seq = 1U;
    assert(DualRuntimeInit(&rt, &rcfg, DummySendDm, NULL, t));
    DualRuntimeSetYawSoftSpan(&rt, true, 0.0, kPiOver3);
    ArmRuntimeForTest(&rt, t, 0.10, 0.0f);
    rt.yaw_sweep_imu_active = false;

    /* Drifting IMU yaw by +0.30 rad while encoder stays at 0.10 must NOT move Yaw ref. */
    AttitudeOutput_s att = {
        .yaw_rad = 0.0f,
        .yaw_unwrapped_rad = 0.0,
        .pitch_rad = 0.0f,
        .sample_ms = t,
        .state = ATTITUDE_TRACKING,
        .valid = true,
        .heading_valid = true,
        .yaw_continuous = true,
        .fault = 0U
    };
    DbusInput_s rc_in = {.received_ms = t, .sequence = seq++, .valid = true};
    for (unsigned k = 0U; k < 20U; ++k)
    {
        t += 2U;
        att.yaw_rad = 0.30f;
        att.yaw_unwrapped_rad = 0.30;
        att.sample_ms = t;
        DualRuntimeAttitude(&rt, &att, 1U, true);
        rc_in.received_ms = t;
        rc_in.sequence = seq++;
        DualRuntimeRemoteInput(&rt, &rc_in);
        rt.drive[GIMBAL_PITCH].feedback.received_ms = t;
        rt.yaw_ht.feedback.received_ms = t;
        DualRuntimeStep(&rt, t);
        assert(rt.control.status.fault == 0U);
        assert(fabs(rt.feedback.angle_rad[GIMBAL_YAW] - 0.10) < 1e-6);
        assert(fabs(rt.control.status.reference[GIMBAL_YAW].angle_rad - 0.10) < 1e-6);
    }

    /* World vision target (att.yaw_rad + 0.15) maps onto encoder frame (0.10 + 0.15 = 0.25). */
    DualGimbalTrackTarget_s wvt = {.active = true, .angle_rad = {(double)att.yaw_rad + 0.15, 0.0}};
    DualRuntimeSetWorldVisionTrack(&rt, &wvt);
    t += 2U;
    att.sample_ms = t;
    DualRuntimeAttitude(&rt, &att, 1U, true);
    rc_in.received_ms = t;
    rc_in.sequence = seq++;
    DualRuntimeRemoteInput(&rt, &rc_in);
    rt.drive[GIMBAL_PITCH].feedback.received_ms = t;
    rt.yaw_ht.feedback.received_ms = t;
    DualRuntimeStep(&rt, t);
    assert(rt.control.status.fault == 0U);
    assert(rt.control.track_target.active);
    assert(fabs(rt.control.track_target.angle_rad[GIMBAL_YAW] - 0.25) < 1e-5);

    /* Large world target clamps cleanly at +60 deg around center=0.0. */
    wvt.angle_rad[GIMBAL_YAW] = (double)att.yaw_rad + 1.50;
    DualRuntimeSetWorldVisionTrack(&rt, &wvt);
    t += 2U;
    att.sample_ms = t;
    DualRuntimeAttitude(&rt, &att, 1U, true);
    rc_in.received_ms = t;
    rc_in.sequence = seq++;
    DualRuntimeRemoteInput(&rt, &rc_in);
    rt.drive[GIMBAL_PITCH].feedback.received_ms = t;
    rt.yaw_ht.feedback.received_ms = t;
    DualRuntimeStep(&rt, t);
    assert(rt.control.status.fault == 0U);
    assert(fabs(rt.control.track_target.angle_rad[GIMBAL_YAW] - kPiOver3) < 1e-5);
}

static void TestFrictionGuard(void)
{
    FrictionGuard_s g;
    Friction_Status_s st = {0};
    float out[FRICTION_MOTOR_COUNT] = {0};
    uint8_t wheel = 0U;
    uint32_t t = 1000U;

    /* Baseline: 6000 RPM steady + 3 consecutive real shots (-1050 RPM, 12000 raw for 60 ms / 700 ms). */
    FrictionGuardInit(&g, t);
    st.enabled_mask = FRICTION_ALL_MOTORS;
    st.online_mask = FRICTION_ALL_MOTORS;
    for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
    {
        st.reference_rpm[i] = 6000.0f;
        st.feedback[i] = (Friction_Feedback_s){.rpm = 6000.0f, .current_raw = 700, .temperature_c = 20U, .valid = 1U};
        out[i] = 700.0f;
    }
    for (unsigned ms = 0U; ms < 3000U; ++ms)
    {
        t += 1U;
        unsigned phase = ms % 700U;
        bool shot = (phase >= 100U && phase < 160U);
        for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
        {
            st.feedback[i].rpm = shot ? 4950.0f : 6000.0f;
            st.feedback[i].current_raw = shot ? 12000 : 700;
            out[i] = shot ? 12000.0f : 700.0f;
        }
        assert(FrictionGuardStep(&g, &st, out, t, &wheel) == FRICTION_GUARD_NONE);
    }

    /* 1. STALL on F1. */
    FrictionGuardInit(&g, t);
    st.feedback[0].rpm = 0.0f;
    st.feedback[0].current_raw = 4000;
    out[0] = 4000.0f;
    uint32_t f = 0U;
    for (unsigned ms = 0U; ms < 260U && f == 0U; ++ms)
    {
        t += 1U;
        f = FrictionGuardStep(&g, &st, out, t, &wheel);
    }
    assert((f & FRICTION_GUARD_STALL) != 0U && wheel == 1U);

    /* 2. OVERCURRENT (leaky I^2*t) on F2 (even at spinning speed). */
    FrictionGuardInit(&g, t);
    for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
    {
        st.feedback[i].rpm = 5500.0f;
        st.feedback[i].current_raw = 700;
        out[i] = 700.0f;
    }
    st.feedback[1].current_raw = 12000;
    out[1] = 12000.0f;
    f = 0U;
    for (unsigned ms = 0U; ms < 300U && f == 0U; ++ms)
    {
        t += 1U;
        f = FrictionGuardStep(&g, &st, out, t, &wheel);
    }
    assert((f & FRICTION_GUARD_OVERCURRENT) != 0U && wheel == 2U);

    /* 3. ASYM_LOAD on F3 (3800 vs peer mean 700 -> > 2500 excess, below I^2*t threshold). */
    FrictionGuardInit(&g, t);
    for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
    {
        st.feedback[i].rpm = 6000.0f;
        st.feedback[i].current_raw = 700;
        out[i] = 700.0f;
    }
    st.feedback[2].current_raw = 3800;
    out[2] = 3800.0f;
    f = 0U;
    for (unsigned ms = 0U; ms < 650U && f == 0U; ++ms)
    {
        t += 1U;
        f = FrictionGuardStep(&g, &st, out, t, &wheel);
    }
    assert((f & FRICTION_GUARD_ASYM_LOAD) != 0U && wheel == 3U);

    /* 4. TEMP_DELTA on F1 (48 C vs 20 C). */
    FrictionGuardInit(&g, t);
    for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
    {
        st.feedback[i].rpm = 6000.0f;
        st.feedback[i].current_raw = 700;
        st.feedback[i].temperature_c = 20U;
        out[i] = 700.0f;
    }
    st.feedback[0].temperature_c = 48U;
    f = 0U;
    for (unsigned ms = 0U; ms < 520U && f == 0U; ++ms)
    {
        t += 1U;
        f = FrictionGuardStep(&g, &st, out, t, &wheel);
    }
    assert((f & FRICTION_GUARD_TEMP_DELTA) != 0U && wheel == 1U);

    /* 5. TEMP_RISE on F2 (+14 C in 5 s -> trips). */
    FrictionGuardInit(&g, t);
    for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
    {
        st.feedback[i].temperature_c = 25U;
    }
    for (unsigned s = 0U; s < 5U; ++s)
    {
        t += 1000U;
        assert(FrictionGuardStep(&g, &st, out, t, &wheel) == FRICTION_GUARD_NONE);
    }
    t += 1000U;
    st.feedback[1].temperature_c = 39U;
    f = FrictionGuardStep(&g, &st, out, t, &wheel);
    assert((f & FRICTION_GUARD_TEMP_RISE) != 0U && wheel == 2U);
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
    TestWorldVisionFullPitchSweepOrder();
    puts("PASS: DualRuntime world vision target maps after full_pitch_sweep feedback update");
    TestYawSoftSpanClampAndUnwrap();
    puts("PASS: Yaw +/-60 deg soft span clamps manual/vision without fault and unwraps at center");
    TestBootPitchLevelingTrajectory();
    puts("PASS: Boot Pitch leveling slews -45 deg -> 0 deg cleanly and holds with gravity comp");
    TestDualRuntimeAxesHealthy();
    puts("PASS: DualRuntimeAxesHealthy rejects Pitch/Yaw/IMU/control faults and stale feedback");
    TestYawEncoderFeedbackAndVision();
    puts("PASS: Yaw encoder feedback blocks IMU drift while preserving world vision mapping");
    TestFrictionGuard();
    puts("PASS: FrictionGuard passes 6000 RPM shots and trips STALL/I2T/ASYM/TEMP_DELTA/TEMP_RISE");
    return 0;
}
