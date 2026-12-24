/* Full production-chain integration test for Yaw C2 (0x1C velocity cascade +
 * 3D base-rate feedforward) alongside Pitch DM4310 MIT pure torque LQR.
 * Uses synthetic host plant parameters only; never touches hardware. */
#include "dual_runtime.h"
#include "hardware_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define TEST_PI 3.14159265358979323846

static int32_t ReadI32LE(const uint8_t *src)
{
    uint32_t raw = (uint32_t)src[0] | ((uint32_t)src[1] << 8U) |
                   ((uint32_t)src[2] << 16U) | ((uint32_t)src[3] << 24U);
    int32_t v;
    memcpy(&v, &raw, sizeof(v));
    return v;
}

static void WriteI32LE(uint8_t *dst, int32_t v)
{
    uint32_t raw;
    memcpy(&raw, &v, sizeof(raw));
    dst[0] = (uint8_t)(raw & 0xFFU);
    dst[1] = (uint8_t)((raw >> 8U) & 0xFFU);
    dst[2] = (uint8_t)((raw >> 16U) & 0xFFU);
    dst[3] = (uint8_t)((raw >> 24U) & 0xFFU);
}

typedef struct
{
    /* HT5036 simulated Yaw motor */
    uint8_t ht_mode;
    uint8_t ht_fault;
    uint8_t ht_calib_ticks;
    bool ht_ever_enabled;
    uint8_t ht_lag_stop_replies;
    double ht_pos_rad;
    double ht_vel_rad_s;
    double ht_cmd_vel_rad_s;
    double ht_tqe_nm;
    uint32_t ht_vel_frames;
    uint32_t ht_stop_frames;
    uint32_t ht_emergency_frames;
    HtFdcanFrame_s ht_last_rx;
    bool ht_rx_pending;

    /* DM4310 simulated Pitch motor */
    bool dm_on;
    double dm_pos_rad;
    double dm_vel_rad_s;
    double dm_tqe_nm;
    uint32_t dm_disable_frames;
    uint32_t dm_torque_frames;
    DmMitFrame_s dm_last_rx;
    bool dm_rx_pending;
} TestPlant_s;

static bool ForbiddenDm(void *ctx, const DmMitFrame_s f[2], uint8_t mask, bool em)
{
    (void)ctx; (void)f; (void)mask; (void)em;
    assert(0 && "uncommissioned profile attempted DM TX");
    return false;
}

static bool ForbiddenHt(void *ctx, const HtFdcanFrame_s *f, bool em)
{
    (void)ctx; (void)f; (void)em;
    assert(0 && "uncommissioned profile attempted HT TX");
    return false;
}

static void TestUncommissionedFailClosed(void)
{
    DualRuntimeConfig_s c = GimbalHardwareConfig();
    assert(c.control.yaw_control_mode == GIMBAL_YAW_CTRL_VELOCITY_CASCADE);
    assert(fabsf(c.control.yaw_velocity.kp_out_s - 4.5f) < 1e-6f);
    assert(!c.output_enabled && !c.control.hardware_confirmed);
    assert(c.send_ht == NULL);
    assert(!c.yaw_ht_drive.protocol.velocity_protocol_confirmed);
    assert(!c.yaw_ht_drive.encoder_confirmed);
    assert(!c.drive[GIMBAL_PITCH].protocol.protocol_confirmed);

    DualRuntime_s rt;
    assert(!DualRuntimeInit(&rt, &c, ForbiddenDm, NULL, 0U));
    assert(!rt.status.output_gate && rt.status.control.enabled_mask == 0U);
    /* Verify even with ForbiddenHt injected it never transmits while uncommissioned. */
    c.send_ht = ForbiddenHt;
    assert(!DualRuntimeInit(&rt, &c, ForbiddenDm, NULL, 0U));
    for (uint32_t now = 0U; now < 1200U; now += 2U)
    {
        DualRuntimeStep(&rt, now);
        assert(!rt.status.output_gate && rt.status.control.enabled_mask == 0U);
    }
}

static bool PlantSendHt(void *ctx, const HtFdcanFrame_s *tx, bool emergency)
{
    TestPlant_s *p = ctx;
    if (emergency)
    {
        ++p->ht_emergency_frames;
    }
    HtFdcanFrame_s rx = {0};
    rx.fd_frame = true;
    rx.brs = tx->brs;

    if (tx->id == HtFdcanTxId(HT_FDCAN_TYPE_TINT16, 1U) &&
        tx->length == 2U && tx->data[0] == HT_MODE_QUERY && tx->data[1] == HT_QUERY_MODEL)
    {
        rx.id = HtFdcanRxId(HT_FDCAN_TYPE_TINT16, 1U);
        rx.length = 12U;
        rx.data[0] = HT_QUERY_MODEL;
        rx.data[1] = 7U;
        memcpy(&rx.data[2], "5036_02", 7U);
        p->ht_last_rx = rx;
        p->ht_rx_pending = true;
        return true;
    }
    if (tx->id == HtFdcanTxId(HT_FDCAN_TYPE_TINT32, 1U))
    {
        if (tx->length == 2U && tx->data[0] == HT_MODE_STOP && tx->data[1] == HT_QUERY_STATE)
        {
            ++p->ht_stop_frames;
            if (p->ht_lag_stop_replies > 0U)
            {
                /* Simulate S2 bench-proven 1-frame latency clearing fault 0x15. */
                --p->ht_lag_stop_replies;
                rx.id = HtFdcanRxId(HT_FDCAN_TYPE_TINT32, 1U);
                rx.length = 16U;
                rx.data[0] = HT_QUERY_STATE;
                rx.data[1] = HT_MODE_FAULT;
                rx.data[2] = HT_ERR_COMM_TIMEOUT;
                WriteI32LE(&rx.data[3], (int32_t)llround(p->ht_pos_rad / HT_FDCAN_TWO_PI * HT_FDCAN_TINT32_POS_SCALE));
                p->ht_last_rx = rx;
                p->ht_rx_pending = true;
                p->ht_mode = HT_MODE_STOP;
                p->ht_fault = HT_ERR_NONE;
                p->ht_cmd_vel_rad_s = 0.0;
                return true;
            }
            p->ht_mode = HT_MODE_STOP;
            p->ht_fault = HT_ERR_NONE;
            p->ht_calib_ticks = 0U;
            p->ht_cmd_vel_rad_s = 0.0;
            p->ht_vel_rad_s = 0.0;
            p->ht_tqe_nm = p->ht_ever_enabled ? 0.002 : -0.295;
        }
        else if (tx->length == 2U && tx->data[0] == HT_MODE_QUERY && tx->data[1] == HT_QUERY_STATE)
        {
            /* Read-only state query. */
        }
        else if (tx->length == 6U && tx->data[0] == HT_MODE_VEL && tx->data[1] == HT_QUERY_STATE)
        {
            ++p->ht_vel_frames;
            if (p->ht_fault == HT_ERR_NONE)
            {
                p->ht_cmd_vel_rad_s = ((double)ReadI32LE(&tx->data[2]) / HT_FDCAN_TINT32_VEL_SCALE) * HT_FDCAN_TWO_PI;
                if (!p->ht_ever_enabled)
                {
                    p->ht_ever_enabled = true;
                    p->ht_calib_ticks = 2U; /* ~4 ms CALIB_CUR_ZERO (mode=0x06) */
                }
                if (p->ht_calib_ticks > 0U)
                {
                    --p->ht_calib_ticks;
                    p->ht_mode = HT_MODE_CALIB_CUR_ZERO;
                }
                else
                {
                    p->ht_mode = HT_MODE_VEL;
                }
            }
        }
        else
        {
            return false;
        }
        rx.id = HtFdcanRxId(HT_FDCAN_TYPE_TINT32, 1U);
        rx.length = 16U;
        rx.data[0] = HT_QUERY_STATE;
        rx.data[1] = p->ht_mode;
        rx.data[2] = p->ht_fault;
        WriteI32LE(&rx.data[3], (int32_t)llround(p->ht_pos_rad / HT_FDCAN_TWO_PI * HT_FDCAN_TINT32_POS_SCALE));
        WriteI32LE(&rx.data[7], (int32_t)llround(p->ht_vel_rad_s / HT_FDCAN_TWO_PI * HT_FDCAN_TINT32_VEL_SCALE));
        WriteI32LE(&rx.data[11], (int32_t)llround(p->ht_tqe_nm * HT_FDCAN_TINT32_TQE_SCALE));
        p->ht_last_rx = rx;
        p->ht_rx_pending = true;
        return true;
    }
    return false;
}

static bool PlantSendDm(void *ctx, const DmMitFrame_s frames[2], uint8_t mask, bool emergency)
{
    TestPlant_s *p = ctx;
    assert((mask & 1U) == 0U); /* Yaw uses HT FDCAN, never DM MIT. */
    if (!(mask & 2U))
    {
        return true;
    }
    const DmMitFrame_s *tx = &frames[GIMBAL_PITCH];
    DmMitFrame_s rx = {.id = 0x54U, .length = 8U};
    if (tx->id == 0x7FFU && tx->length == 4U && tx->data[2] == 0x33U && tx->data[3] == 0x0AU)
    {
        rx.data[0] = 0x04U; rx.data[2] = 0x33U; rx.data[3] = 0x0AU; rx.data[4] = 1U; /* MIT mode */
        p->dm_last_rx = rx;
        p->dm_rx_pending = true;
        return true;
    }
    if (tx->length == 8U && tx->data[7] == 0xFDU)
    {
        ++p->dm_disable_frames;
        p->dm_on = false;
        p->dm_tqe_nm = 0.0;
    }
    else if (tx->length == 8U && tx->data[7] == 0xFCU)
    {
        assert(!emergency);
        p->dm_on = true;
    }
    else if (tx->length == 8U)
    {
        assert(!emergency);
        ++p->dm_torque_frames;
        unsigned t_raw = ((unsigned)(tx->data[6] & 0x0FU) << 8U) | tx->data[7];
        p->dm_tqe_nm = ((2.0 * t_raw) / 4095.0 - 1.0) * 10.0;
    }
    uint16_t p_raw = (uint16_t)llround(((p->dm_pos_rad / 12.5) + 1.0) * 32767.5);
    uint16_t v_raw = (uint16_t)llround(((p->dm_vel_rad_s / 30.0) + 1.0) * 2047.5);
    rx.data[0] = (uint8_t)(((p->dm_on ? 1U : 0U) << 4U) | 0x04U);
    rx.data[1] = (uint8_t)(p_raw >> 8U);
    rx.data[2] = (uint8_t)(p_raw & 0xFFU);
    rx.data[3] = (uint8_t)(v_raw >> 4U);
    rx.data[4] = (uint8_t)((v_raw & 0x0FU) << 4U);
    rx.data[6] = 25U;
    rx.data[7] = 25U;
    p->dm_last_rx = rx;
    p->dm_rx_pending = true;
    return true;
}

static void SendRemote(DualRuntime_s *rt, uint32_t stamp, uint8_t mode, uint8_t axes, float yaw_stick)
{
    uint16_t ch0 = (uint16_t)llround(1024.0 + (double)yaw_stick * 660.0);
    uint64_t bits = (uint64_t)ch0 | ((uint64_t)1024U << 11U) | ((uint64_t)1024U << 22U) |
                    ((uint64_t)1024U << 33U) | ((uint64_t)mode << 44U) | ((uint64_t)axes << 46U);
    uint8_t bytes[18] = {0};
    for (unsigned i = 0U; i < 6U; ++i)
    {
        bytes[i] = (uint8_t)(bits >> (8U * i));
    }
    for (unsigned i = 0U; i < 18U; ++i)
    {
        DualRuntimeRemoteByte(rt, bytes[i], stamp);
    }
}

static void FeedAttitude(DualRuntime_s *rt, uint32_t now, double base_yaw, double base_rate,
                         double joint_yaw, double joint_yaw_rate, double pitch_rad)
{
    const double world_yaw = base_yaw + joint_yaw;
    const double world_yaw_rate = base_rate + joint_yaw_rate;
    AttitudeOutput_s att = {
        .roll_rad = 0.0f,
        .pitch_rad = (float)pitch_rad,
        .yaw_unwrapped_rad = world_yaw,
        .gyro_rad_s = {
            (float)(-sin(pitch_rad) * world_yaw_rate),
            0.0f,
            (float)(cos(pitch_rad) * world_yaw_rate)
        },
        .sample_ms = now,
        .state = ATTITUDE_TRACKING,
        .valid = true,
        .heading_valid = true,
        .yaw_continuous = true
    };
    DualRuntimeAttitude(rt, &att, 1U, true);
}

static DualRuntimeConfig_s MakeTestC2Config(void)
{
    DualRuntimeConfig_s c = {0};
    c.control.installed_axes = GIMBAL_BOTH_AXES;
    c.control.hardware_confirmed = true;
    c.control.max_step_ms = 10U;
    c.control.remote_timeout_ms = 100U;
    c.control.imu_timeout_ms = 20U;
    c.control.motor_timeout_ms = 100U;
    c.control.vision_timeout_ms = 100U;
    c.control.velocity_feedforward = true;
    c.control.yaw_control_mode = GIMBAL_YAW_CTRL_VELOCITY_CASCADE;
    c.control.yaw_velocity = YawVelCascadeDefaultBenchConfig();

    c.control.axis[GIMBAL_YAW].trajectory = (GimbalTrajectoryConfig_s){
        .max_rate_rad_s = 2.0f, .acceleration_rad_s2 = 5.0f,
        .deceleration_rad_s2 = 10.0f, .tracking_window_rad = 0.25f};
    c.control.axis[GIMBAL_YAW].limit_enabled = false;
    c.control.axis[GIMBAL_YAW].maximum_measured_rate_rad_s = 6.0f;
    c.control.axis[GIMBAL_YAW].maximum_temperature_c = 60.0f;
    c.control.axis[GIMBAL_YAW].maximum_tracking_error_rad = 0.5f;

    c.control.axis[GIMBAL_PITCH].trajectory = (GimbalTrajectoryConfig_s){
        .max_rate_rad_s = 2.0f, .acceleration_rad_s2 = 5.0f,
        .deceleration_rad_s2 = 10.0f, .tracking_window_rad = 0.25f};
    c.control.axis[GIMBAL_PITCH].limit_enabled = true;
    c.control.axis[GIMBAL_PITCH].mechanical_min_rad = -0.8f;
    c.control.axis[GIMBAL_PITCH].mechanical_max_rad = 0.8f;
    c.control.axis[GIMBAL_PITCH].soft_margin_rad = 0.05f;
    c.control.axis[GIMBAL_PITCH].gravity_cos_nm = 1.18f;
    c.control.axis[GIMBAL_PITCH].maximum_measured_rate_rad_s = 6.0f;
    c.control.axis[GIMBAL_PITCH].maximum_temperature_c = 60.0f;
    c.control.axis[GIMBAL_PITCH].maximum_tracking_error_rad = 0.5f;
    c.control.axis[GIMBAL_PITCH].lqr = (YawConfig){
        .inertia_kg_m2 = 0.02f, .damping_nm_s_rad = 0.02f,
        .k_position = 18.0f, .k_velocity = 0.7f, .k_integral = 0.0f,
        .integral_limit_nm = 0.2f, .antiwindup_rate_s = 2.0f,
        .coulomb_velocity_rad_s = 0.04f, .eso_bandwidth_rad_s = 0.0f, .eso_gain = 0.0f,
        .disturbance_limit_nm = 0.5f, .compensation_limit_nm = 0.2f,
        .compensation_slew_nm_s = 3.0f, .torque_limit_nm = 4.0f, .torque_slew_nm_s = 80.0f,
        .dt_min_s = 0.001f, .dt_max_s = 0.010f,
        .feedback_timeout_s = 0.020f, .reference_timeout_s = 0.100f,
        .position_min_rad = -10.0f, .position_max_rad = 10.0f,
        .velocity_limit_rad_s = 6.0f, .tracking_error_limit_rad = 0.5f
    };

    c.remote = (DualRemoteConfig_s){
        .channel = {0U, 1U}, .direction = {1, 1}, .max_rate_rad_s = {1.0f, 1.0f},
        .deadband = 80.0f / 660.0f, .expo = 0.0f, .timeout_ms = 100U, .manual_only = true
    };
    c.drive[GIMBAL_PITCH] = (DmMitDriveConfig_s){
        .protocol = {.esc_id = 0x04U, .master_id = 0x54U,
            .pmax_rad = 12.5f, .vmax_rad_s = 30.0f, .tmax_nm = 10.0f,
            .motor_torque_limit_nm = 4.0f, .joint_torque_limit_nm = 4.0f,
            .direction = 1, .motor_rad_per_joint_rad = 1.0f,
            .command_timeout_ms = 10U, .protocol_confirmed = true},
        .feedback_timeout_ms = 100U, .setup_timeout_ms = 2000U, .retry_ms = 20U,
        .temperature_limit_c = 60.0f, .encoder_confirmed = true
    };
    c.yaw_ht_drive = (HtFdcanDriveConfig_s){
        .control_mode = HT_CTRL_VELOCITY,
        .protocol = {.motor_id = 1U, .expected_model = "5036_02",
            .control_format = HT_FORMAT_TINT32, .use_brs = true,
            .motor_rad_per_joint_rad = 1.0f, .direction = 1,
            .velocity_limit_rad_s = YAW_VC_RATED_SPEED_RAD_S,
            .torque_ff_limit_nm = 5.5f, .kp_limit = 0.0f, .kd_limit = 0.0f,
            .command_timeout_ms = 10U,
            .transport_confirmed = true, .velocity_protocol_confirmed = true,
            .mit_protocol_confirmed = false,
            .global_torque_limit_confirmed = true, .comm_timeout_confirmed = true},
        .power_up_delay_ms = 500U, .feedback_timeout_ms = 100U,
        .setup_timeout_ms = 2000U, .retry_ms = 20U,
        .stop_velocity_limit_rad_s = 0.5f, .stop_torque_limit_nm = 0.5f,
        .run_velocity_limit_rad_s = YAW_VC_RATED_SPEED_RAD_S,
        .run_torque_limit_nm = 5.5f, .max_position_error_rad = 0.5f,
        .position_zero_rad = 0.0f, .encoder_confirmed = true
    };
    c.send_ht = PlantSendHt;
    c.minimum_cos_pitch = 0.2f;
    c.installation_confirmed = true;
    c.output_enabled = true;
    return c;
}

static void StepPlantAndDeliver(DualRuntime_s *rt, TestPlant_s *p, uint32_t now, double dt_s)
{
    if (p->ht_mode == HT_MODE_VEL && p->ht_fault == HT_ERR_NONE)
    {
        /* Simple 1st-order internal 3 kHz velocity loop response (~15 ms tau). */
        p->ht_vel_rad_s += (p->ht_cmd_vel_rad_s - p->ht_vel_rad_s) * (dt_s / 0.015);
        p->ht_pos_rad += p->ht_vel_rad_s * dt_s;
        p->ht_tqe_nm = 0.22 + 0.02 * p->ht_vel_rad_s;
    }
    if (p->ht_rx_pending)
    {
        p->ht_rx_pending = false;
        DualRuntimeHtCan(rt, &p->ht_last_rx, now, now);
    }
    if (p->dm_rx_pending)
    {
        p->dm_rx_pending = false;
        DualRuntimeCan(rt, &p->dm_last_rx, now, now);
    }
}

static void TestDualC2EndToEnd(void)
{
    TestPlant_s plant = {0};
    plant.ht_mode = HT_MODE_STOP;
    plant.ht_tqe_nm = -0.295; /* Boot STOP offset. */

    DualRuntimeConfig_s cfg = MakeTestC2Config();
    DualRuntime_s rt;
    assert(DualRuntimeInit(&rt, &cfg, PlantSendDm, &plant, 0U));
    assert(rt.status.output_gate && rt.status.yaw_ht_configured);

    double base_yaw = 0.0, base_rate = 0.0;
    const double pitch_tilt = 35.0 * TEST_PI / 180.0;
    plant.dm_pos_rad = pitch_tilt;

    /* 1. Startup handshake in centered OFF (DT7 frame every 14 ms, >2 ms DBUS gap). */
    uint32_t now = 0U;
    for (; now <= 800U; now += 2U)
    {
        StepPlantAndDeliver(&rt, &plant, now, 0.002);
        if (now % 14U == 0U)
        {
            SendRemote(&rt, now, 2U /* OFF */, 2U /* BOTH */, 0.0f);
        }
        FeedAttitude(&rt, now, base_yaw, base_rate, plant.ht_pos_rad, plant.ht_vel_rad_s, plant.dm_pos_rad);
        DualRuntimeStep(&rt, now);
        if (rt.status.yaw_ht_state == HT_DRIVE_READY &&
            rt.status.drive_state[GIMBAL_PITCH] == DM_MIT_READY &&
            rt.status.control.fault == 0U && rt.status.motors_confirmed_off &&
            !rt.status.control.needs_off)
        {
            break;
        }
    }
    assert(rt.status.yaw_ht_state == HT_DRIVE_READY);
    assert(rt.status.yaw_ht_model_confirmed);
    assert(!rt.status.yaw_ht_torque_valid);
    assert(rt.status.drive_state[GIMBAL_PITCH] == DM_MIT_READY);
    assert(rt.status.motors_confirmed_off);
    assert(rt.status.control.fault == 0U);

    /* 2. Switch to MANUAL (SWITCH_UP=1) and run with 30 rpm then 45 rpm base rotation at 35 deg Pitch tilt. */
    double max_err_30 = 0.0, max_err_45 = 0.0;
    for (unsigned step = 0U; step < 1500U; ++step)
    {
        now += 2U;
        if (step < 150U) base_rate = 0.0;
        else if (step < 800U) base_rate = 3.14159265;  /* 30 rpm */
        else base_rate = 4.71238898;                   /* 45 rpm */
        base_yaw += base_rate * 0.002;
        StepPlantAndDeliver(&rt, &plant, now, 0.002);
        if (step % 7U == 0U)
        {
            SendRemote(&rt, now, 1U /* MANUAL */, 2U /* BOTH */, 0.0f);
        }
        FeedAttitude(&rt, now, base_yaw, base_rate, plant.ht_pos_rad, plant.ht_vel_rad_s, plant.dm_pos_rad);
        DualRuntimeStep(&rt, now);

        if (step > 650U && step < 800U)
        {
            double err = fabs(base_yaw + plant.ht_pos_rad);
            if (err > max_err_30) max_err_30 = err;
        }
        if (step > 1200U)
        {
            double err = fabs(base_yaw + plant.ht_pos_rad);
            if (err > max_err_45) max_err_45 = err;
        }
    }
    assert(rt.status.yaw_ht_state == HT_DRIVE_RUNNING);
    assert(rt.status.yaw_ht_torque_valid);
    assert(rt.status.drive_state[GIMBAL_PITCH] == DM_MIT_RUNNING);
    assert(plant.dm_tqe_nm > 0.5); /* Gravity feedforward active on Pitch (~1.18*cos(35deg) = 0.967 Nm) */
    assert(plant.ht_vel_frames > 100U && plant.dm_torque_frames > 100U);
    assert(max_err_30 < 0.02);     /* Tight world stabilization at 30 rpm base spin & 35 deg Pitch */
    assert(max_err_45 < 0.02);     /* Tight world stabilization at 45 rpm base spin & 35 deg Pitch */
    assert(plant.ht_vel_rad_s < -4.5); /* Motor actively spinning opposite to 45 rpm base */

    /* 3. Inject HT5036 comm-timeout fault (mode=0x04, fault=0x15) -> must stop BOTH axes immediately. */
    plant.ht_mode = HT_MODE_FAULT;
    plant.ht_fault = HT_ERR_COMM_TIMEOUT;
    plant.ht_lag_stop_replies = 1U;
    uint32_t prev_dm_dis = plant.dm_disable_frames;
    uint32_t prev_ht_em = plant.ht_emergency_frames;
    HtFdcanFrame_s fault_rx = {
        .id = HtFdcanRxId(HT_FDCAN_TYPE_TINT32, 1U), .length = 16U,
        .fd_frame = true, .brs = true,
        .data = {HT_QUERY_STATE, HT_MODE_FAULT, HT_ERR_COMM_TIMEOUT}
    };
    WriteI32LE(&fault_rx.data[3], (int32_t)llround(plant.ht_pos_rad / HT_FDCAN_TWO_PI * HT_FDCAN_TINT32_POS_SCALE));
    now += 2U;
    DualRuntimeHtCan(&rt, &fault_rx, now, now);
    FeedAttitude(&rt, now, base_yaw, 0.0, plant.ht_pos_rad, 0.0, plant.dm_pos_rad);
    DualRuntimeStep(&rt, now);
    assert(rt.status.control.enabled_mask == 0U);
    assert(rt.status.control.fault & DUAL_FAULT_MOTOR);
    assert(rt.status.yaw_ht_fault != 0U);
    assert(plant.dm_disable_frames > prev_dm_dis);
    assert(plant.ht_emergency_frames > prev_ht_em);

    /* 4. Recover via centered OFF across 1-frame-lagged STOP reply. */
    base_rate = 0.0;
    for (unsigned step = 0U; step < 150U; ++step)
    {
        now += 2U;
        StepPlantAndDeliver(&rt, &plant, now, 0.002);
        if (step % 7U == 0U)
        {
            SendRemote(&rt, now, 2U /* OFF */, 2U /* BOTH */, 0.0f);
        }
        FeedAttitude(&rt, now, base_yaw, 0.0, plant.ht_pos_rad, plant.ht_vel_rad_s, plant.dm_pos_rad);
        DualRuntimeStep(&rt, now);
        if (rt.status.yaw_ht_state == HT_DRIVE_READY && rt.status.drive_state[GIMBAL_PITCH] == DM_MIT_READY &&
            rt.status.control.fault == 0U && rt.status.motors_confirmed_off)
        {
            break;
        }
    }
    assert(rt.status.yaw_ht_state == HT_DRIVE_READY);
    assert(rt.status.yaw_ht_fault == 0U);
    assert(rt.status.drive_state[GIMBAL_PITCH] == DM_MIT_READY);
    assert(rt.status.control.fault == 0U);

    /* 5. RAM tuning updates yaw_velocity.kp_out_s safely while stopped. */
    float new_gains[6] = {6.0f, 1.0f, 0.0f, 18.0f, 0.7f, 0.0f};
    assert(DualRuntimeApplyGains(&rt, new_gains, now));
    assert(fabsf(rt.status.configuration.control.yaw_velocity.kp_out_s - 6.0f) < 1e-6f);
    assert(rt.tuning_needs_off);
}

int main(void)
{
    TestUncommissionedFailClosed();
    TestDualC2EndToEnd();
    printf("test_yaw_c2_integration: ALL PASSED\n");
    return 0;
}
