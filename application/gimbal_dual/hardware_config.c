#include "hardware_config.h"
#include "gimbal_dual_config.h"
#include "gimbal_imu_config.h"
#include <float.h>
#include <stddef.h>

DualRuntimeConfig_s GimbalHardwareConfig(void)
{
    const uint8_t axes = (BENCH_ENABLE_YAW << GIMBAL_YAW) | (BENCH_ENABLE_PITCH << GIMBAL_PITCH);
    const bool enabled = GIMBAL_ENABLE_MOTOR_OUTPUT && axes && BENCH_ENABLE_REMOTE && BENCH_ATTITUDE_ACTIVE;
    DualRuntimeConfig_s c = {
        .control = {.installed_axes = axes, .hardware_confirmed = enabled, .max_step_ms = 10U,
            .remote_timeout_ms = 100U, .imu_timeout_ms = 20U, .motor_timeout_ms = 100U,
            .vision_timeout_ms = 100U, .velocity_feedforward = true,
            .auto_arm_centered_manual = (GIMBAL_DIRECT_MANUAL_ARM != 0),
            .yaw_control_mode = GIMBAL_YAW_CONTROL_MODE,
            .yaw_window_braking = (GIMBAL_YAW_WINDOW_BRAKING != 0),
            .yaw_velocity = {.kp_out_s = GIMBAL_YAW_VEL_KP_OUT_S,
                .ki_out_s2 = GIMBAL_YAW_VEL_KI_OUT_S2,
                .velocity_limit_rad_s = GIMBAL_YAW_VEL_LIMIT_RAD_S,
                .velocity_slew_rad_s2 = GIMBAL_YAW_VEL_SLEW_RAD_S2,
                .base_rate_lpf_tau_s = GIMBAL_YAW_VEL_BASE_LPF_TAU_S,
                .notch_freq_hz = GIMBAL_YAW_VEL_NOTCH_FREQ_HZ,
                .notch_z_num = GIMBAL_YAW_VEL_NOTCH_Z_NUM,
                .notch_z_den = GIMBAL_YAW_VEL_NOTCH_Z_DEN,
                .accel_ff_s = GIMBAL_YAW_VEL_ACCEL_FF_S,
                .shape_accel_ff = (GIMBAL_YAW_SHAPE_ACCEL_FF != 0),
                .ref_lpf_tau_s = GIMBAL_YAW_VEL_REF_LPF_TAU_S,
                .tracking_error_limit_rad = 0.5f,
                .maximum_measured_rate_rad_s = 6.0f,
                .dt_min_s = 0.001f, .dt_max_s = 0.010f,
                .feedback_timeout_s = 0.020f, .reference_timeout_s = 0.100f,
                .limit_enabled = false,
                .velocity_feedforward = true, .base_rate_feedforward = false}},
        .remote = {.channel = {0U, 1U}, .direction = {-1, 1},
            .max_rate_rad_s = {[GIMBAL_YAW] = GIMBAL_YAW_RATE_RAD_S, [GIMBAL_PITCH] = GIMBAL_PITCH_RATE_RAD_S},
            .deadband = GIMBAL_REMOTE_DEADBAND, .expo = GIMBAL_REMOTE_EXPO, .timeout_ms = 100U,
            .manual_only = !BENCH_ENABLE_HOST_TRACK,
            .direct_manual_control = (GIMBAL_DIRECT_MANUAL_ARM != 0)},
        .yaw_ht_drive = {
            .control_mode = HT_CTRL_VELOCITY,
            .protocol = {
                .motor_id = GIMBAL_YAW_HT_MOTOR_ID,
                .expected_model = GIMBAL_YAW_HT_MODEL,
                .control_format = GIMBAL_YAW_HT_CLASSIC_CAN ? HT_FORMAT_TINT16 : HT_FORMAT_TINT32,
                .classic_can = (GIMBAL_YAW_HT_CLASSIC_CAN != 0),
                .use_brs = !GIMBAL_YAW_HT_CLASSIC_CAN,
                .motor_rad_per_joint_rad = GIMBAL_YAW_HT_TRANSMISSION,
                .direction = GIMBAL_YAW_HT_DIRECTION,
                .velocity_limit_rad_s = GIMBAL_YAW_VEL_LIMIT_RAD_S,
                .torque_ff_limit_nm = GIMBAL_YAW_HT_TORQUE_LIMIT_NM,
                .kp_limit = 0.0f, .kd_limit = 0.0f,
                .command_timeout_ms = 10U,
                .transport_confirmed = enabled && GIMBAL_YAW_HT_PROTOCOL_CONFIRMED,
                .velocity_protocol_confirmed = enabled && GIMBAL_YAW_HT_PROTOCOL_CONFIRMED,
                .mit_protocol_confirmed = false,
                .global_torque_limit_confirmed = enabled && GIMBAL_YAW_HT_PROTOCOL_CONFIRMED,
                .comm_timeout_confirmed = enabled && GIMBAL_YAW_HT_PROTOCOL_CONFIRMED},
            .power_up_delay_ms = 500U,
            .feedback_timeout_ms = GIMBAL_YAW_HT_TIMEOUT_MS,
            .setup_timeout_ms = 3000U,
            .retry_ms = 20U,
            .stop_velocity_limit_rad_s = 0.5f,
            .stop_torque_limit_nm = 0.5f,
            .run_velocity_limit_rad_s = GIMBAL_YAW_VEL_LIMIT_RAD_S,
            .run_torque_limit_nm = GIMBAL_YAW_HT_TORQUE_LIMIT_NM,
            .max_position_error_rad = 0.5f,
            .position_zero_rad = 0.0f,
            .encoder_confirmed = enabled && GIMBAL_YAW_HT_ENCODER_CONFIRMED},
        .send_ht = NULL, /* GimbalInit binds the CAN2 sender before runtime initialization. */
        .minimum_cos_pitch = 0.2f, .installation_confirmed = GIMBAL_IMU_MOUNTING_CONFIRMED,
        .output_enabled = enabled
    };

    c.drive[GIMBAL_PITCH] = (DmMitDriveConfig_s){
        .protocol = {.esc_id = GIMBAL_PITCH_ESC_ID, .master_id = GIMBAL_PITCH_MASTER_ID,
            .pmax_rad = GIMBAL_PITCH_MIT_PMAX_RAD, .vmax_rad_s = GIMBAL_PITCH_MIT_VMAX_RAD_S,
            .tmax_nm = GIMBAL_PITCH_MIT_TMAX_NM, .motor_torque_limit_nm = GIMBAL_PITCH_MOTOR_LIMIT_NM,
            .joint_torque_limit_nm = GIMBAL_PITCH_JOINT_LIMIT_NM, .direction = GIMBAL_PITCH_DIRECTION,
            .motor_rad_per_joint_rad = GIMBAL_PITCH_TRANSMISSION},
        .position_zero_motor_rad = GIMBAL_PITCH_ZERO_MOTOR_RAD, .position_wrap_rad = GIMBAL_PITCH_WRAP_MOTOR_RAD,
        .temperature_limit_c = GIMBAL_PITCH_TEMPERATURE_C};
    c.drive[GIMBAL_YAW] = (DmMitDriveConfig_s){
        .protocol = {.esc_id = GIMBAL_YAW_ESC_ID, .master_id = GIMBAL_YAW_MASTER_ID,
            .pmax_rad = GIMBAL_YAW_MIT_PMAX_RAD, .vmax_rad_s = GIMBAL_YAW_MIT_VMAX_RAD_S,
            .tmax_nm = GIMBAL_YAW_MIT_TMAX_NM, .motor_torque_limit_nm = GIMBAL_YAW_MOTOR_LIMIT_NM,
            .joint_torque_limit_nm = GIMBAL_YAW_JOINT_LIMIT_NM, .direction = GIMBAL_YAW_DIRECTION,
            .motor_rad_per_joint_rad = GIMBAL_YAW_TRANSMISSION},
        .position_zero_motor_rad = GIMBAL_YAW_ZERO_MOTOR_RAD, .position_wrap_rad = GIMBAL_YAW_WRAP_MOTOR_RAD,
        .temperature_limit_c = GIMBAL_YAW_TEMPERATURE_C};

    for (unsigned i = 0; i < GIMBAL_AXES; ++i)
    {
        DmMitDriveConfig_s *drive = &c.drive[i];
        drive->protocol.protocol_confirmed = enabled && (axes & (1U << i));
        drive->encoder_confirmed = drive->protocol.protocol_confirmed;
        drive->protocol.command_timeout_ms = 10U;
        drive->feedback_timeout_ms = c.control.motor_timeout_ms;
        drive->setup_timeout_ms = 3000U;
        drive->retry_ms = 20U;

        DualGimbalAxisConfig_s *axis = &c.control.axis[i];
        axis->trajectory = (GimbalTrajectoryConfig_s){.max_rate_rad_s = c.remote.max_rate_rad_s[i],
            .acceleration_rad_s2 = i == GIMBAL_YAW ? GIMBAL_YAW_ACCEL_RAD_S2 : GIMBAL_PITCH_ACCEL_RAD_S2,
            .deceleration_rad_s2 = i == GIMBAL_YAW ? GIMBAL_YAW_DECEL_RAD_S2 : GIMBAL_PITCH_DECEL_RAD_S2,
            .tracking_window_rad = 0.2f};
        axis->maximum_tracking_error_rad = 0.5f;
        axis->maximum_measured_rate_rad_s = 6.0f;
        axis->maximum_temperature_c = drive->temperature_limit_c;
        axis->limit_enabled = true;
        axis->lqr = (YawConfig){.integral_limit_nm = 0.05f, .antiwindup_rate_s = 2.0f,
            .coulomb_velocity_rad_s = 0.04f, .eso_bandwidth_rad_s = 20.0f, .eso_gain = 0.3f,
            .disturbance_limit_nm = 0.15f, .compensation_limit_nm = 0.08f, .compensation_slew_nm_s = 3.0f,
            .torque_limit_nm = drive->protocol.joint_torque_limit_nm, .torque_slew_nm_s = 8.0f,
            .dt_min_s = 0.001f, .dt_max_s = 0.010f, .feedback_timeout_s = 0.020f, .reference_timeout_s = 0.10f,
            .position_min_rad = -FLT_MAX, .position_max_rad = FLT_MAX,
            .velocity_limit_rad_s = axis->maximum_measured_rate_rad_s,
            .tracking_error_limit_rad = axis->maximum_tracking_error_rad};
    }

    DualGimbalAxisConfig_s *pitch = &c.control.axis[GIMBAL_PITCH];
    pitch->mechanical_min_rad = GIMBAL_PITCH_MIN_RAD;
    pitch->mechanical_max_rad = GIMBAL_PITCH_MAX_RAD;
    pitch->soft_margin_rad = GIMBAL_PITCH_MARGIN_RAD;
    pitch->gravity_cos_nm = GIMBAL_PITCH_GRAVITY_COS_NM;
    pitch->gravity_sin_nm = GIMBAL_PITCH_GRAVITY_SIN_NM;
    pitch->lqr.inertia_kg_m2 = GIMBAL_PITCH_INERTIA_KG_M2;
    pitch->lqr.damping_nm_s_rad = GIMBAL_PITCH_DAMPING_NM_S_RAD;
    pitch->lqr.coulomb_nm = GIMBAL_PITCH_COULOMB_NM;
    pitch->lqr.k_position = GIMBAL_PITCH_K_POSITION;
    pitch->lqr.k_velocity = GIMBAL_PITCH_K_VELOCITY;
    pitch->lqr.k_integral = GIMBAL_PITCH_K_INTEGRAL;
    pitch->lqr.velocity_error_filter_tau_s = GIMBAL_PITCH_VEL_ERROR_TAU_S;
    pitch->lqr.eso_gain = GIMBAL_PITCH_ESO_GAIN;
    pitch->lqr.torque_slew_nm_s = GIMBAL_PITCH_TORQUE_SLEW_NM_S;
    pitch->lqr.integral_limit_nm = 1.5f;
    pitch->lqr.disturbance_limit_nm = 2.0f;
    pitch->lqr.compensation_limit_nm = 1.0f;

    DualGimbalAxisConfig_s *yaw = &c.control.axis[GIMBAL_YAW];
    yaw->limit_enabled = (GIMBAL_YAW_CONTROL_MODE != GIMBAL_YAW_CTRL_VELOCITY_CASCADE);
    yaw->mechanical_min_rad = GIMBAL_YAW_MIN_RAD;
    yaw->mechanical_max_rad = GIMBAL_YAW_MAX_RAD;
    yaw->soft_margin_rad = GIMBAL_YAW_MARGIN_RAD;
    yaw->lqr.inertia_kg_m2 = GIMBAL_YAW_INERTIA_KG_M2;
    yaw->lqr.damping_nm_s_rad = GIMBAL_YAW_DAMPING_NM_S_RAD;
    yaw->lqr.k_position = GIMBAL_YAW_K_POSITION;
    yaw->lqr.k_velocity = GIMBAL_YAW_K_VELOCITY;
    yaw->lqr.k_integral = GIMBAL_YAW_K_INTEGRAL;
    return c;
}
