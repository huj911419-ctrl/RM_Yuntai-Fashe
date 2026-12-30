/* Focused host test for merged friction_bench + gimbal_dual control path:
 * - DualRuntimeRemoteInput with direct_manual_control=true & auto_arm_centered_manual=true
 * - Classic CAN 1M (TINT16 4B/8B + FW version 0x04) Yaw HT5036 + Pitch DM4310 (0x04/0x54)
 * - Late 24V power-on pre-boot drive recovery
 * - S1/S2 ignored while right stick CH0/CH1 drives both axes
 * - Post-arm remote timeout latches needs_off=true; DualRuntimeClearAutoArmFault recovers only when stopped.
 */
#include "dual_runtime.h"
#include "gimbal_bench_config.h"
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define TEST_PI 3.14159265358979323846

static void WriteI16LE(uint8_t *dst, int16_t v)
{
    uint16_t raw;
    memcpy(&raw, &v, sizeof(raw));
    dst[0] = (uint8_t)(raw & 0xFFU);
    dst[1] = (uint8_t)((raw >> 8U) & 0xFFU);
}

static int16_t ReadI16LE(const uint8_t *src)
{
    uint16_t raw = (uint16_t)src[0] | ((uint16_t)src[1] << 8U);
    int16_t v;
    memcpy(&v, &raw, sizeof(v));
    return v;
}

typedef struct
{
    bool motor_power_on;
    uint8_t ht_mode;
    uint8_t ht_fault;
    double ht_pos_rad;
    double ht_vel_rad_s;
    double ht_cmd_vel_rad_s;
    uint32_t ht_vel_frames;
    HtFdcanFrame_s ht_last_rx;
    bool ht_rx_pending;

    bool dm_on;
    double dm_pos_rad;
    double dm_vel_rad_s;
    double dm_tqe_nm;
    uint32_t dm_torque_frames;
    DmMitFrame_s dm_last_rx;
    bool dm_rx_pending;
} MergedPlant_s;

static int16_t WrapPosRaw5000(double pos_rad)
{
    int64_t raw = (int64_t)llround((pos_rad / HT_FDCAN_TWO_PI) * HT_FDCAN_TINT16_POS_SCALE);
    int64_t mod = (raw + 5000) % 10000;
    if (mod < 0)
    {
        mod += 10000;
    }
    return (int16_t)(mod - 5000);
}

static bool SendHt(void *ctx, const HtFdcanFrame_s *tx, bool em)
{
    (void)em;
    MergedPlant_s *p = ctx;
    if (!p->motor_power_on || tx->fd_frame || tx->brs)
    {
        return true; /* Unpowered motors drop silently; bus stays healthy. */
    }
    HtFdcanFrame_s rx = {0};
    rx.id = HtFdcanRxId(HT_FDCAN_TYPE_TINT16, 1U);
    rx.fd_frame = false;
    rx.brs = false;
    if (tx->length == 2U && tx->data[0] == HT_MODE_QUERY && tx->data[1] == HT_QUERY_FW_VERSION)
    {
        rx.length = 4U;
        rx.data[0] = HT_QUERY_FW_VERSION;
        rx.data[1] = 1U;
        rx.data[2] = 2U;
        rx.data[3] = 4U;
        p->ht_last_rx = rx;
        p->ht_rx_pending = true;
        return true;
    }
    if (tx->length == 2U && tx->data[0] == HT_MODE_STOP && tx->data[1] == HT_QUERY_STATE)
    {
        p->ht_mode = HT_MODE_STOP;
        p->ht_fault = 0U;
        p->ht_cmd_vel_rad_s = 0.0;
    }
    else if (tx->length == 2U && tx->data[0] == HT_MODE_QUERY && tx->data[1] == HT_QUERY_STATE)
    {
        /* Reply current state below. */
    }
    else if (tx->length == 4U && tx->data[0] == HT_MODE_VEL && tx->data[1] == HT_QUERY_STATE)
    {
        p->ht_mode = HT_MODE_VEL;
        int16_t vel_raw = ReadI16LE(&tx->data[2]);
        p->ht_cmd_vel_rad_s = ((double)vel_raw / HT_FDCAN_TINT16_VEL_SCALE) * HT_FDCAN_TWO_PI;
        ++p->ht_vel_frames;
    }
    else
    {
        return true;
    }
    rx.length = 8U;
    rx.data[0] = HT_QUERY_STATE;
    rx.data[1] = p->ht_mode;
    rx.data[2] = p->ht_fault;
    WriteI16LE(&rx.data[3], WrapPosRaw5000(p->ht_pos_rad));
    WriteI16LE(&rx.data[5], (int16_t)llround((p->ht_vel_rad_s / HT_FDCAN_TWO_PI) * HT_FDCAN_TINT16_VEL_SCALE));
    p->ht_last_rx = rx;
    p->ht_rx_pending = true;
    return true;
}

static bool SendDm(void *ctx, const DmMitFrame_s frames[2], uint8_t mask, bool em)
{
    (void)em;
    MergedPlant_s *p = ctx;
    assert((mask & (1U << GIMBAL_YAW)) == 0U);
    if (!p->motor_power_on || !(mask & (1U << GIMBAL_PITCH)))
    {
        return true;
    }
    const DmMitFrame_s *tx = &frames[GIMBAL_PITCH];
    DmMitFrame_s rx = {.id = GIMBAL_BENCH_PITCH_MASTER_ID, .length = 8U};
    if (tx->id == 0x7FFU && tx->length == 4U && tx->data[2] == 0x33U && tx->data[3] == 0x0AU)
    {
        rx.data[0] = GIMBAL_BENCH_PITCH_ESC_ID;
        rx.data[2] = 0x33U;
        rx.data[3] = 0x0AU;
        rx.data[4] = 1U; /* MIT mode confirmed */
    }
    else if (tx->id == GIMBAL_BENCH_PITCH_ESC_ID && tx->length == 8U)
    {
        static const uint8_t kEnable[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
        static const uint8_t kDisable[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
        if (memcmp(tx->data, kEnable, 8U) == 0)
        {
            p->dm_on = true;
        }
        else if (memcmp(tx->data, kDisable, 8U) == 0)
        {
            p->dm_on = false;
            p->dm_tqe_nm = 0.0;
        }
        else
        {
            uint16_t t_raw = (uint16_t)(((tx->data[6] & 0x0FU) << 8U) | tx->data[7]);
            p->dm_tqe_nm = ((double)t_raw / 4095.0) * (2.0 * GIMBAL_BENCH_PITCH_MIT_TMAX_NM) - GIMBAL_BENCH_PITCH_MIT_TMAX_NM;
            ++p->dm_torque_frames;
        }
        uint16_t p_raw = (uint16_t)llround(((p->dm_pos_rad + GIMBAL_BENCH_PITCH_MIT_PMAX_RAD) / (2.0 * GIMBAL_BENCH_PITCH_MIT_PMAX_RAD)) * 65535.0);
        uint16_t v_raw = (uint16_t)llround(((p->dm_vel_rad_s + GIMBAL_BENCH_PITCH_MIT_VMAX_RAD_S) / (2.0 * GIMBAL_BENCH_PITCH_MIT_VMAX_RAD_S)) * 4095.0);
        uint16_t t_raw = (uint16_t)llround(((p->dm_tqe_nm + GIMBAL_BENCH_PITCH_MIT_TMAX_NM) / (2.0 * GIMBAL_BENCH_PITCH_MIT_TMAX_NM)) * 4095.0);
        rx.data[0] = (uint8_t)((GIMBAL_BENCH_PITCH_ESC_ID & 0x0FU) | (p->dm_on ? 0x10U : 0x00U));
        rx.data[1] = (uint8_t)(p_raw >> 8U);
        rx.data[2] = (uint8_t)(p_raw & 0xFFU);
        rx.data[3] = (uint8_t)(v_raw >> 4U);
        rx.data[4] = (uint8_t)(((v_raw & 0x0FU) << 4U) | (t_raw >> 8U));
        rx.data[5] = (uint8_t)(t_raw & 0xFFU);
        rx.data[6] = 25U;
        rx.data[7] = 25U;
    }
    p->dm_last_rx = rx;
    p->dm_rx_pending = true;
    return true;
}

static DualRuntimeConfig_s MakeMergedConfig(void)
{
    DualRuntimeConfig_s c = {
        .control = {
            .installed_axes = GIMBAL_BOTH_AXES,
            .hardware_confirmed = true,
            .max_step_ms = 10U,
            .remote_timeout_ms = 100U,
            .imu_timeout_ms = 20U,
            .motor_timeout_ms = 100U,
            .vision_timeout_ms = 100U,
            .velocity_feedforward = true,
            .auto_arm_centered_manual = true,
            .yaw_control_mode = GIMBAL_YAW_CTRL_VELOCITY_CASCADE,
            .yaw_velocity = {
                .kp_out_s = GIMBAL_BENCH_YAW_VEL_KP_OUT_S,
                .velocity_limit_rad_s = GIMBAL_BENCH_YAW_VEL_LIMIT_RAD_S,
                .velocity_slew_rad_s2 = GIMBAL_BENCH_YAW_VEL_SLEW_RAD_S2,
                .base_rate_lpf_tau_s = 0.0f,
                .tracking_error_limit_rad = 0.5f,
                .maximum_measured_rate_rad_s = 6.0f,
                .dt_min_s = 0.001f, .dt_max_s = 0.010f,
                .feedback_timeout_s = 0.020f, .reference_timeout_s = 0.100f,
                .limit_enabled = false,
                .velocity_feedforward = true, .base_rate_feedforward = true
            }
        },
        .remote = {
            .channel = {0U, 1U}, .direction = {-1, 1},
            .max_rate_rad_s = {0.8f, 0.8f},
            .deadband = GIMBAL_BENCH_STICK_DEADBAND,
            .expo = GIMBAL_BENCH_STICK_EXPO,
            .timeout_ms = 100U,
            .manual_only = true,
            .direct_manual_control = true
        },
        .yaw_ht_drive = {
            .control_mode = HT_CTRL_VELOCITY,
            .protocol = {
                .motor_id = GIMBAL_BENCH_YAW_HT_MOTOR_ID,
                .expected_model = GIMBAL_BENCH_YAW_HT_MODEL,
                .control_format = HT_FORMAT_TINT16,
                .classic_can = true, .use_brs = false,
                .motor_rad_per_joint_rad = 1.0f, .direction = 1,
                .velocity_limit_rad_s = GIMBAL_BENCH_YAW_VEL_LIMIT_RAD_S,
                .torque_ff_limit_nm = GIMBAL_BENCH_YAW_HT_TORQUE_LIMIT_NM,
                .command_timeout_ms = 10U,
                .transport_confirmed = true, .velocity_protocol_confirmed = true,
                .global_torque_limit_confirmed = true, .comm_timeout_confirmed = true
            },
            .power_up_delay_ms = 500U, .feedback_timeout_ms = 100U,
            .setup_timeout_ms = 3000U, .retry_ms = 20U,
            .stop_velocity_limit_rad_s = 0.5f, .stop_torque_limit_nm = 0.5f,
            .run_velocity_limit_rad_s = GIMBAL_BENCH_YAW_VEL_LIMIT_RAD_S,
            .run_torque_limit_nm = GIMBAL_BENCH_YAW_HT_TORQUE_LIMIT_NM,
            .max_position_error_rad = 0.5f, .encoder_confirmed = true
        },
        .send_ht = SendHt,
        .minimum_cos_pitch = 0.2f,
        .installation_confirmed = true,
        .output_enabled = true
    };
    c.drive[GIMBAL_PITCH] = (DmMitDriveConfig_s){
        .protocol = {
            .esc_id = GIMBAL_BENCH_PITCH_ESC_ID,
            .master_id = GIMBAL_BENCH_PITCH_MASTER_ID,
            .pmax_rad = GIMBAL_BENCH_PITCH_MIT_PMAX_RAD,
            .vmax_rad_s = GIMBAL_BENCH_PITCH_MIT_VMAX_RAD_S,
            .tmax_nm = GIMBAL_BENCH_PITCH_MIT_TMAX_NM,
            .motor_torque_limit_nm = GIMBAL_BENCH_PITCH_TORQUE_LIMIT_NM,
            .joint_torque_limit_nm = GIMBAL_BENCH_PITCH_TORQUE_LIMIT_NM,
            .direction = 1, .motor_rad_per_joint_rad = 1.0f,
            .command_timeout_ms = 10U, .protocol_confirmed = true
        },
        .position_zero_motor_rad = GIMBAL_BENCH_PITCH_ZERO_MOTOR_RAD,
        .position_wrap_rad = GIMBAL_BENCH_PITCH_WRAP_MOTOR_RAD,
        .temperature_limit_c = 60.0f, .feedback_timeout_ms = 100U,
        .setup_timeout_ms = 3000U, .retry_ms = 20U, .encoder_confirmed = true
    };
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        c.control.axis[i].trajectory = (GimbalTrajectoryConfig_s){
            .max_rate_rad_s = 0.8f, .acceleration_rad_s2 = 3.0f,
            .deceleration_rad_s2 = 5.0f, .tracking_window_rad = 0.2f
        };
        c.control.axis[i].maximum_tracking_error_rad = 0.5f;
        c.control.axis[i].maximum_measured_rate_rad_s = 6.0f;
        c.control.axis[i].maximum_temperature_c = 60.0f;
        c.control.axis[i].limit_enabled = (i == GIMBAL_PITCH);
        c.control.axis[i].lqr = (YawConfig){
            .inertia_kg_m2 = 0.02f, .damping_nm_s_rad = 0.02f,
            .k_position = 12.0f, .k_velocity = 0.60f, .k_integral = 0.0f,
            .integral_limit_nm = 1.5f, .antiwindup_rate_s = 2.0f,
            .coulomb_velocity_rad_s = 0.04f, .eso_bandwidth_rad_s = 20.0f, .eso_gain = 0.0f,
            .disturbance_limit_nm = 2.0f, .compensation_limit_nm = 1.0f, .compensation_slew_nm_s = 3.0f,
            .torque_limit_nm = (i == GIMBAL_PITCH) ? 4.0f : 0.3f, .torque_slew_nm_s = 80.0f,
            .dt_min_s = 0.001f, .dt_max_s = 0.010f,
            .feedback_timeout_s = 0.020f, .reference_timeout_s = 0.10f,
            .position_min_rad = -FLT_MAX, .position_max_rad = FLT_MAX,
            .velocity_limit_rad_s = 6.0f, .tracking_error_limit_rad = 0.5f
        };
    }
    c.control.axis[GIMBAL_PITCH].mechanical_min_rad = GIMBAL_BENCH_PITCH_MIN_RAD;
    c.control.axis[GIMBAL_PITCH].mechanical_max_rad = GIMBAL_BENCH_PITCH_MAX_RAD;
    c.control.axis[GIMBAL_PITCH].soft_margin_rad = GIMBAL_BENCH_PITCH_MARGIN_RAD;
    c.control.axis[GIMBAL_PITCH].gravity_cos_nm = GIMBAL_BENCH_PITCH_GRAVITY_COS_NM;
    return c;
}

static void StepOnce(DualRuntime_s *rt, MergedPlant_s *p, uint32_t now,
                     bool send_rc, uint8_t s1, uint8_t s2, float ch0, float ch1)
{
    if (p->dm_rx_pending)
    {
        p->dm_rx_pending = false;
        DualRuntimeCan(rt, &p->dm_last_rx, now, now);
    }
    if (p->ht_rx_pending)
    {
        p->ht_rx_pending = false;
        DualRuntimeHtCan(rt, &p->ht_last_rx, now, now);
    }
    if (send_rc)
    {
        DbusInput_s in = {
            .channel = {ch0, ch1, 0.0f, 0.0f},
            .s1 = s1, .s2 = s2,
            .received_ms = now, .sequence = now + 1U, .valid = true
        };
        DualRuntimeRemoteInput(rt, &in);
    }
    AttitudeOutput_s att = {
        .pitch_rad = (float)(p->dm_pos_rad - GIMBAL_BENCH_PITCH_ZERO_MOTOR_RAD),
        .yaw_unwrapped_rad = p->ht_pos_rad,
        .gyro_rad_s = {0.0f, (float)p->dm_vel_rad_s, (float)p->ht_vel_rad_s},
        .sample_ms = now, .state = ATTITUDE_TRACKING,
        .valid = true, .heading_valid = true, .yaw_continuous = true
    };
    DualRuntimeAttitude(rt, &att, 1U, true);
    DualRuntimeStep(rt, now);

    /* Simple kinematic plant integration so trajectories move cleanly. */
    if (p->ht_mode == HT_MODE_VEL)
    {
        p->ht_vel_rad_s = p->ht_cmd_vel_rad_s;
        p->ht_pos_rad += p->ht_vel_rad_s * 0.002;
    }
    else
    {
        p->ht_vel_rad_s = 0.0;
    }
    if (p->dm_on)
    {
        double target = rt->status.control.reference[GIMBAL_PITCH].angle_rad;
        p->dm_vel_rad_s = 5.0 * (target - (p->dm_pos_rad - GIMBAL_BENCH_PITCH_ZERO_MOTOR_RAD));
        p->dm_pos_rad += p->dm_vel_rad_s * 0.002;
    }
    else
    {
        p->dm_vel_rad_s = 0.0;
    }
}

static void TestAutoRearmAfterTransientFaults(void)
{
    DualRuntimeConfig_s cfg = MakeMergedConfig();
    cfg.control.auto_rearm_centered_manual = true;
    MergedPlant_s plant = {
        .motor_power_on = true,
        .ht_mode = HT_MODE_STOP,
        .ht_pos_rad = 0.0,
        .dm_pos_rad = GIMBAL_BENCH_PITCH_ZERO_MOTOR_RAD
    };
    DualRuntime_s rt;
    assert(DualRuntimeInit(&rt, &cfg, SendDm, &plant, 0U));

    uint32_t now = 0U;
    /* Initial boot auto-arm. */
    for (; now < 2000U; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
    assert(rt.status.motor_running_mask == GIMBAL_BOTH_AXES);
    assert(rt.control.boot_armed_once);

    /* 1. DR16 remote timeout >100 ms disarms; deflected stick must NOT re-arm;
     *    centered stick auto-rearms after 500 ms dwell without explicit clear. */
    for (uint32_t end = now + 160U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, false, 3U, 1U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == 0U);
    assert(rt.status.control.needs_off);

    for (uint32_t end = now + 800U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.5f, 0.0f);
        assert(rt.status.control.enabled_mask == 0U);
    }
    for (uint32_t end = now + 1500U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
    assert(rt.status.motor_running_mask == GIMBAL_BOTH_AXES);

    /* 2. Short 24V power dip (250 ms) on both Pitch DM4310 and Yaw HT5036:
     *    must recover cleanly and auto-rearm when power returns. */
    plant.motor_power_on = false;
    for (uint32_t end = now + 250U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == 0U);
    plant.motor_power_on = true;
    for (uint32_t end = now + 2000U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
    assert(rt.status.motor_running_mask == GIMBAL_BOTH_AXES);

    /* 3. Long 24V power outage (2500 ms): must recover and auto-rearm. */
    plant.motor_power_on = false;
    for (uint32_t end = now + 2500U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == 0U);
    plant.motor_power_on = true;
    for (uint32_t end = now + 2000U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
    assert(rt.status.motor_running_mask == GIMBAL_BOTH_AXES);

    /* 4. Pitch mechanical limit trip (>= GIMBAL_BENCH_PITCH_MAX_RAD): ramp smoothly past limit
     *    so it triggers pure DUAL_FAULT_LIMIT (not DM_DRIVE_POSITION). */
    double limit_target = GIMBAL_BENCH_PITCH_ZERO_MOTOR_RAD + GIMBAL_BENCH_PITCH_MAX_RAD + 0.02;
    while (plant.dm_pos_rad < limit_target)
    {
        plant.dm_pos_rad += 0.01;
        if (plant.dm_pos_rad > limit_target) plant.dm_pos_rad = limit_target;
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
        now += 2U;
    }
    for (uint32_t end = now + 400U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
        assert(rt.status.control.enabled_mask == 0U);
    }
    assert((rt.status.control.fault & DUAL_FAULT_LIMIT) != 0U);
    double safe_target = GIMBAL_BENCH_PITCH_ZERO_MOTOR_RAD + 0.10;
    while (plant.dm_pos_rad > safe_target)
    {
        plant.dm_pos_rad -= 0.01;
        if (plant.dm_pos_rad < safe_target) plant.dm_pos_rad = safe_target;
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
        now += 2U;
    }
    for (uint32_t end = now + 1500U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
    assert(rt.status.motor_running_mask == GIMBAL_BOTH_AXES);

    /* 5a. Pure mid-motion DM_DRIVE_POSITION (fresh frames, no timeout/dropout) MUST stay locked out. */
    DmMitDriveFault(&rt.drive[GIMBAL_PITCH], DM_DRIVE_POSITION);
    for (uint32_t end = now + 2200U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == 0U);
    assert(rt.status.drive_state[GIMBAL_PITCH] == DM_MIT_FAULT);
    assert((rt.status.drive_fault[GIMBAL_PITCH] & DM_DRIVE_POSITION) != 0U);

    /* 5b. Pure mid-motion HT_FAULT_POSITION (fresh frames, no timeout/dropout) MUST stay locked out. */
    assert(DualRuntimeInit(&rt, &cfg, SendDm, &plant, now));
    for (uint32_t end = now + 2000U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
    HtFdcanDriveFault(&rt.yaw_ht, HT_FAULT_POSITION);
    for (uint32_t end = now + 2200U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == 0U);
    assert(rt.status.yaw_ht_state == HT_DRIVE_FAULT);
    assert((rt.status.yaw_ht_fault & HT_FAULT_POSITION) != 0U);

    /* 5c. DM_DRIVE_MODE MUST stay locked out. */
    assert(DualRuntimeInit(&rt, &cfg, SendDm, &plant, now));
    for (uint32_t end = now + 2000U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
    DmMitDriveFault(&rt.drive[GIMBAL_PITCH], DM_DRIVE_MODE);
    for (uint32_t end = now + 2200U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == 0U);
    assert(rt.status.drive_state[GIMBAL_PITCH] == DM_MIT_FAULT);
    assert((rt.status.drive_fault[GIMBAL_PITCH] & DM_DRIVE_MODE) != 0U);

    /* 5d. HT_FAULT_MODEL MUST stay locked out. */
    assert(DualRuntimeInit(&rt, &cfg, SendDm, &plant, now));
    for (uint32_t end = now + 2000U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
    HtFdcanDriveFault(&rt.yaw_ht, HT_FAULT_MODEL);
    for (uint32_t end = now + 2200U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == 0U);
    assert(rt.status.yaw_ht_state == HT_DRIVE_FAULT);
    assert((rt.status.yaw_ht_fault & HT_FAULT_MODEL) != 0U);

    puts("PASS: auto-rearm after RC timeout, short/long 24V dip, limit trip; pure POSITION/MODE/MODEL stay locked out");
}

int main(void)
{
    DualRuntimeConfig_s cfg = MakeMergedConfig();
    MergedPlant_s plant = {
        .motor_power_on = false,
        .ht_mode = HT_MODE_STOP,
        .ht_pos_rad = 3.088, /* +176.9 deg (pos_raw=+4915), right below the +180 deg wrap seam */
        .dm_pos_rad = GIMBAL_BENCH_PITCH_ZERO_MOTOR_RAD - 0.15
    };
    DualRuntime_s rt;
    assert(DualRuntimeInit(&rt, &cfg, SendDm, &plant, 0U));
    assert(rt.status.output_gate);

    /* 1. Boot with 24V motors off past DM setup_timeout (3000 ms) and HT power_up+setup (3500 ms). */
    uint32_t now = 0U;
    for (; now <= 3002U; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 1U, 2U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == 0U);
    assert(rt.status.drive_state[GIMBAL_PITCH] == DM_MIT_FAULT);
    for (; now <= 3504U; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 1U, 2U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == 0U);
    /* HtFdcanDriveFault preserves CHECK_MODEL's stage_ms (500 ms), so pre_boot_recover
     * immediately re-enters HT_DRIVE_POWER_WAIT (500 ms cooldown before re-probing). */
    assert(rt.status.yaw_ht_state == HT_DRIVE_FAULT ||
           (rt.status.yaw_ht_state == HT_DRIVE_POWER_WAIT && rt.yaw_ht.stage_ms >= 3500U));
    for (; now < 4200U; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 1U, 2U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == 0U);
    assert(!rt.status.motor_seen[GIMBAL_PITCH] && !rt.status.yaw_ht_seen);

    /* 2. Turn 24V power on late: pre_boot_recover brings both drives READY and auto-arms! */
    plant.motor_power_on = true;
    for (uint32_t end = now + 2000U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
    assert(rt.status.motor_running_mask == GIMBAL_BOTH_AXES);
    assert(rt.control.boot_armed_once);

    /* 3. Changing S1/S2 for friction gears must NOT disarm gimbal; right stick drives both axes. */
    double start_yaw = plant.ht_pos_rad;
    double start_pitch = plant.dm_pos_rad;
    for (uint32_t end = now + 600U; now < end; now += 2U)
    {
        uint8_t s1 = (now % 200U < 100U) ? 2U : 3U;
        uint8_t s2 = (now % 150U < 75U) ? 2U : 3U;
        StepOnce(&rt, &plant, now, true, s1, s2, -0.8f, 0.8f);
    }
    assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
    assert(plant.ht_pos_rad > start_yaw + 0.05);
    assert(plant.dm_pos_rad > start_pitch + 0.05);
    assert(plant.ht_vel_frames > 10U);
    assert(plant.dm_torque_frames > 10U);

    /* 3b. Cross the +180 deg (+5000 -> -5000 LSB) seam forward past +200 deg and back to +160 deg. */
    for (uint32_t end = now + 1000U; now < end && plant.ht_pos_rad < 3.55; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, -1.0f, 0.0f);
        assert(rt.status.yaw_ht_fault == 0U);
        assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
        assert(rt.status.motor_running_mask == GIMBAL_BOTH_AXES);
    }
    assert(plant.ht_pos_rad >= 3.50); /* Past +200 deg (+3.491 rad) */
    for (uint32_t end = now + 2000U; now < end && plant.ht_pos_rad > 2.78; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 1.0f, 0.0f);
        assert(rt.status.yaw_ht_fault == 0U);
        assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
        assert(rt.status.motor_running_mask == GIMBAL_BOTH_AXES);
    }
    assert(plant.ht_pos_rad <= 2.80); /* Back past +160 deg (+2.793 rad) */

    /* 4. DualRuntimeClearAutoArmFault MUST refuse while running. */
    assert(!DualRuntimeClearAutoArmFault(&rt, now));

    /* 5. Remote timeout >100 ms disarms both axes and latches needs_off=true. */
    for (uint32_t end = now + 160U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, false, 3U, 1U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == 0U);
    assert(rt.status.control.needs_off);

    /* 6. Simply restoring centered stick must NOT auto-restart after a post-arm fault. */
    for (uint32_t end = now + 500U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == 0U);

    /* 7. Explicit DualRuntimeClearAutoArmFault allows clean re-arm after 300 ms centered. */
    assert(DualRuntimeClearAutoArmFault(&rt, now));
    for (uint32_t end = now + 800U; now < end; now += 2U)
    {
        StepOnce(&rt, &plant, now, true, 3U, 1U, 0.0f, 0.0f);
    }
    assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
    assert(rt.status.motor_running_mask == GIMBAL_BOTH_AXES);

    puts("PASS: merged direct manual arm, late 24V recovery, S1/S2 independence, timeout latch, explicit clear");
    TestAutoRearmAfterTransientFaults();
    return 0;
}
