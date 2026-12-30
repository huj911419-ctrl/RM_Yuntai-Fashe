/* Full production-chain integration test for Yaw C2 (0x1C velocity cascade +
 * 3D base-rate feedforward) alongside Pitch DM4310 MIT pure torque LQR.
 * Uses synthetic host plant parameters only; never touches hardware. */
#include "dual_runtime.h"
#include "hardware_config.h"
#include "gimbal_dual_config.h"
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
    assert(c.control.yaw_velocity.kp_out_s == 7.5f);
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
    static const uint8_t special[7] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU};
    assert(tx->id == 0x04U && tx->length == 8U);
    bool command = memcmp(tx->data, special, sizeof(special)) == 0;
    if (command && tx->data[7] == 0xFDU)
    {
        ++p->dm_disable_frames;
        p->dm_on = false;
        p->dm_tqe_nm = 0.0;
    }
    else if (command && tx->data[7] == 0xFCU)
    {
        assert(!emergency);
        p->dm_on = true;
    }
    else
    {
        assert(!emergency && !command);
        ++p->dm_torque_frames;
        unsigned t_raw = ((unsigned)(tx->data[6] & 0x0FU) << 8U) | tx->data[7];
        p->dm_tqe_nm = ((2.0 * t_raw) / 4095.0 - 1.0) * 10.0;
    }
    /* The plant stores the physical tilt, while CAN reports motor position. */
    double motor_rad = p->dm_pos_rad + GIMBAL_PITCH_ZERO_MOTOR_RAD;
    uint16_t p_raw = (uint16_t)llround(((motor_rad / GIMBAL_PITCH_MIT_PMAX_RAD) + 1.0) * 32767.5);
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

static DualRuntimeConfig_s MakeTestC2Config(bool rotating)
{
    DualRuntimeConfig_s c = GimbalHardwareConfig();
    /* Exercise the TINT32 CAN-FD variant with the measured controllers. The direct
     * arm test covers the installed TINT16 Classic CAN transport. */
    assert(!c.control.yaw_velocity.base_rate_feedforward);
    if (rotating)
    {
        /* Retain the previous moving-base regression with its original notch
         * and feedforward. Profile E was measured with a stationary base. */
        c.control.yaw_velocity.base_rate_feedforward = true;
        c.control.yaw_velocity.kp_out_s = 6.5f;
        c.control.yaw_velocity.velocity_slew_rad_s2 = 85.0f;
        c.control.yaw_velocity.notch_freq_hz = 2.45f;
        c.control.yaw_velocity.notch_z_num = 0.26f;
        c.control.yaw_velocity.notch_z_den = 0.95f;
        c.control.yaw_velocity.ref_lpf_tau_s = 0.060f;
    }
    c.yaw_ht_drive.protocol.classic_can = false;
    c.yaw_ht_drive.protocol.control_format = HT_FORMAT_TINT32;
    c.yaw_ht_drive.protocol.use_brs = true;
    c.yaw_ht_drive.protocol.transport_confirmed = true;
    c.yaw_ht_drive.protocol.velocity_protocol_confirmed = true;
    c.yaw_ht_drive.protocol.global_torque_limit_confirmed = true;
    c.yaw_ht_drive.protocol.comm_timeout_confirmed = true;
    c.yaw_ht_drive.encoder_confirmed = true;
    c.drive[GIMBAL_PITCH].protocol.protocol_confirmed = true;
    c.drive[GIMBAL_PITCH].encoder_confirmed = true;
    c.send_ht = PlantSendHt;
    c.control.hardware_confirmed = true;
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

static void TestDualC2EndToEnd(bool rotating)
{
    TestPlant_s plant = {0};
    plant.ht_mode = HT_MODE_STOP;
    plant.ht_tqe_nm = -0.295; /* Boot STOP offset. */

    DualRuntimeConfig_s cfg = MakeTestC2Config(rotating);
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

    /* 2. MANUAL at 35 degrees Pitch. Exercise the installed fixed-base
     * profile with opposing DT7 strokes, then the rotating-base fixture. */
    double max_err_30 = 0.0, max_err_45 = 0.0;
    float max_rate = 0.0f, min_rate = 0.0f;
    for (unsigned step = 0U; step < 1500U; ++step)
    {
        now += 2U;
        if (!rotating || step < 150U) base_rate = 0.0;
        else if (step < 800U) base_rate = 3.14159265;  /* 30 rpm */
        else base_rate = 4.71238898;                   /* 45 rpm */
        base_yaw += base_rate * 0.002;
        StepPlantAndDeliver(&rt, &plant, now, 0.002);
        if (step % 7U == 0U)
        {
            float stick = 0.0f;
            if (!rotating)
            {
                /* 13 frames per direction at 14 ms, with no neutral gap. */
                if (step >= 210U && step < 301U) stick = -0.65f;
                if (step >= 301U && step < 392U) stick = 0.65f;
            }
            SendRemote(&rt, now, 1U /* MANUAL */, 2U /* BOTH */, stick);
        }
        FeedAttitude(&rt, now, base_yaw, base_rate, plant.ht_pos_rad, plant.ht_vel_rad_s, plant.dm_pos_rad);
        DualRuntimeStep(&rt, now);

        float rate = rt.status.control.reference[GIMBAL_YAW].rate_rad_s;
        max_rate = fmaxf(max_rate, rate);
        min_rate = fminf(min_rate, rate);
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
    assert(fabs(rt.status.mechanical_rad[GIMBAL_PITCH] - pitch_tilt) < 0.0001);
    const double gravity_nm = 1.334 * cos(pitch_tilt) + 0.091 * sin(pitch_tilt);
    assert(fabs(rt.status.control.axis[GIMBAL_PITCH].gravity_nm - gravity_nm) < 1e-5);
    assert(plant.dm_tqe_nm > 0.5);
    assert(plant.ht_vel_frames > 100U && plant.dm_torque_frames > 100U);
    if (rotating)
    {
        assert(max_err_30 < 0.02);
        assert(max_err_45 < 0.02);
        assert(plant.ht_vel_rad_s < -4.5); /* Motor actively spinning opposite to 45 rpm base */
    }
    else
    {
        assert(fabsf(max_rate - 2.225f) < 0.002f && fabsf(min_rate + 2.225f) < 0.002f);
        assert(rt.status.control.reference[GIMBAL_YAW].rate_rad_s == 0.0f);
        assert(fabs(rt.status.control.reference[GIMBAL_YAW].angle_rad - plant.ht_pos_rad) < 0.005);
        assert(fabs(plant.ht_vel_rad_s) < 0.02);
    }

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
    assert(rt.status.configuration.control.yaw_velocity.notch_freq_hz == cfg.control.yaw_velocity.notch_freq_hz);
    assert(rt.status.configuration.control.yaw_velocity.ref_lpf_tau_s == cfg.control.yaw_velocity.ref_lpf_tau_s);
    assert(rt.tuning_needs_off);
}

static void TestYawExternalOwnerAndSeamlessTakeover(void)
{
    TestPlant_s plant = {0};
    plant.ht_mode = HT_MODE_STOP;
    plant.ht_tqe_nm = -0.295;
    const double pitch_tilt = 25.0 * TEST_PI / 180.0;
    plant.dm_pos_rad = pitch_tilt;

    DualRuntimeConfig_s cfg = MakeTestC2Config(false);
    DualRuntime_s rt;
    assert(DualRuntimeInit(&rt, &cfg, PlantSendDm, &plant, 0U));
    DualRuntimeSetYawExternalOwner(&rt, true, 0U);
    assert(rt.status.yaw_external_owner && !rt.status.yaw_handover_priming);

    /* 1. Pitch reaches DM_MIT_READY while Yaw sends ZERO frames. */
    uint32_t now = 0U;
    double slave_yaw = 0.0;
    for (; now <= 200U; now += 2U)
    {
        StepPlantAndDeliver(&rt, &plant, now, 0.002);
        if (now % 14U == 0U)
        {
            SendRemote(&rt, now, 2U /* OFF */, 2U /* BOTH */, 0.0f);
        }
        FeedAttitude(&rt, now, 0.0, 0.0, slave_yaw, 0.0, plant.dm_pos_rad);
        DualRuntimeStep(&rt, now);
        if (rt.status.drive_state[GIMBAL_PITCH] == DM_MIT_READY &&
            rt.status.control.fault == 0U && !rt.status.control.needs_off)
        {
            break;
        }
    }
    assert(rt.status.drive_state[GIMBAL_PITCH] == DM_MIT_READY);
    assert(rt.status.motor_on_mask == 0U);
    assert(plant.ht_vel_frames == 0U && plant.ht_stop_frames == 0U && plant.ht_emergency_frames == 0U);

    /* 2. Pitch arms (with centered MANUAL entry) and tracks while slave rotates Yaw continuously. */
    for (unsigned step = 0U; step < 200U; ++step)
    {
        now += 2U;
        double slave_rate = 0.8;
        slave_yaw += slave_rate * 0.002;
        StepPlantAndDeliver(&rt, &plant, now, 0.002);
        if (step % 7U == 0U)
        {
            float stick = (step < 30U) ? 0.0f : 0.5f; /* stick ignored for yaw */
            SendRemote(&rt, now, 1U /* MANUAL */, 2U /* BOTH */, stick);
        }
        FeedAttitude(&rt, now, 0.0, 0.0, slave_yaw, slave_rate, plant.dm_pos_rad);
        DualRuntimeStep(&rt, now);
    }
    assert(rt.status.drive_state[GIMBAL_PITCH] == DM_MIT_RUNNING);
    assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
    assert(rt.status.control.fault == 0U);
    assert(plant.dm_tqe_nm > 0.5);
    assert(plant.ht_vel_frames == 0U && plant.ht_stop_frames == 0U && plant.ht_emergency_frames == 0U);

    /* 3. Emergency / OFF while yaw_external_owner == true sends ZERO HT frames. */
    uint32_t prev_dm_dis = plant.dm_disable_frames;
    now += 2U;
    SendRemote(&rt, now, 2U /* OFF */, 2U /* BOTH */, 0.0f);
    FeedAttitude(&rt, now, 0.0, 0.0, slave_yaw, 0.0, plant.dm_pos_rad);
    DualRuntimeStep(&rt, now);
    assert(plant.dm_disable_frames > prev_dm_dis);
    assert(plant.ht_vel_frames == 0U && plant.ht_stop_frames == 0U && plant.ht_emergency_frames == 0U);

    /* 4. Re-arm Pitch cleanly, then execute seamless Yaw takeover while Pitch runs. */
    for (unsigned step = 0U; step < 120U; ++step)
    {
        now += 2U;
        StepPlantAndDeliver(&rt, &plant, now, 0.002);
        if (step % 7U == 0U)
        {
            uint8_t mode = (step < 14U) ? 2U : 1U;
            SendRemote(&rt, now, mode, 2U /* BOTH */, 0.0f);
        }
        FeedAttitude(&rt, now, 0.0, 0.0, slave_yaw, 0.0, plant.dm_pos_rad);
        DualRuntimeStep(&rt, now);
    }
    assert(rt.status.drive_state[GIMBAL_PITCH] == DM_MIT_RUNNING);
    assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
    assert(rt.status.control.fault == 0U);

    plant.ht_pos_rad = slave_yaw;
    plant.ht_vel_rad_s = 0.0;
    plant.ht_tqe_nm = 0.0;
    plant.ht_rx_pending = false;
    prev_dm_dis = plant.dm_disable_frames;
    uint32_t handover_ms = now;

    DualRuntimeSetYawExternalOwner(&rt, false, now);
    assert(rt.yaw_handover_priming && !rt.yaw_external_owner);

    bool took_over = false;
    for (unsigned step = 0U; step < 40U; ++step) /* <= 80 ms, skipping 500 ms cold wait */
    {
        now += 2U;
        StepPlantAndDeliver(&rt, &plant, now, 0.002);
        if (step % 7U == 0U)
        {
            SendRemote(&rt, now, 1U /* MANUAL */, 2U /* BOTH */, 0.0f);
        }
        FeedAttitude(&rt, now, 0.0, 0.0, plant.ht_pos_rad, plant.ht_vel_rad_s, plant.dm_pos_rad);
        DualRuntimeStep(&rt, now);
        assert(rt.status.drive_state[GIMBAL_PITCH] == DM_MIT_RUNNING);
        assert(plant.dm_disable_frames == prev_dm_dis);
        assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
        assert(rt.status.control.fault == 0U);
        if (!rt.status.yaw_handover_priming && rt.status.yaw_ht_state == HT_DRIVE_RUNNING)
        {
            took_over = true;
            break;
        }
    }
    assert(took_over);
    assert((now - handover_ms) < 80U);
    assert(rt.status.yaw_ht_model_confirmed);
    assert(!rt.status.yaw_external_owner && !rt.status.yaw_handover_priming);

    /* 5. Continue running after takeover: bumpless hold on both axes. */
    for (unsigned step = 0U; step < 50U; ++step)
    {
        now += 2U;
        StepPlantAndDeliver(&rt, &plant, now, 0.002);
        if (step % 7U == 0U)
        {
            SendRemote(&rt, now, 1U /* MANUAL */, 2U /* BOTH */, 0.0f);
        }
        FeedAttitude(&rt, now, 0.0, 0.0, plant.ht_pos_rad, plant.ht_vel_rad_s, plant.dm_pos_rad);
        DualRuntimeStep(&rt, now);
    }
    assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
    assert(rt.status.control.fault == 0U);
    assert(rt.status.yaw_ht_state == HT_DRIVE_RUNNING);
    assert(rt.status.drive_state[GIMBAL_PITCH] == DM_MIT_RUNNING);
    assert(fabs(plant.ht_vel_rad_s) < 0.05);
}

static void FeedSweepAttitude(DualRuntime_s *rt, uint32_t now, float roll_rad, float pitch_rad,
                              float yaw_rad, bool heading_valid, bool yaw_continuous,
                              float world_yaw_rate)
{
    AttitudeOutput_s att = {
        .roll_rad = roll_rad,
        .pitch_rad = pitch_rad,
        .yaw_rad = yaw_rad,
        .yaw_unwrapped_rad = yaw_rad,
        .gyro_rad_s = {
            (float)(-sin(pitch_rad) * world_yaw_rate),
            (float)(sin(roll_rad) * cos(pitch_rad) * world_yaw_rate),
            (float)(cos(roll_rad) * cos(pitch_rad) * world_yaw_rate)
        },
        .sample_ms = now,
        .state = ATTITUDE_TRACKING,
        .valid = true,
        .heading_valid = heading_valid,
        .yaw_continuous = yaw_continuous
    };
    DualRuntimeAttitude(rt, &att, 1U, true);
}

static void SendRemoteDual(DualRuntime_s *rt, uint32_t stamp, uint8_t mode, uint8_t axes,
                           float yaw_stick, float pitch_stick)
{
    uint16_t ch0 = (uint16_t)llround(1024.0 + (double)yaw_stick * 660.0);
    uint16_t ch1 = (uint16_t)llround(1024.0 + (double)pitch_stick * 660.0);
    uint64_t bits = (uint64_t)ch0 | ((uint64_t)ch1 << 11U) | ((uint64_t)1024U << 22U) |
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

static void TestFullPitchSweepAcross90Deg(void)
{
    TestPlant_s plant = {0};
    plant.ht_mode = HT_MODE_STOP;
    plant.ht_tqe_nm = -0.295;
    /* Start folded backwards (-198.4 deg = -3.464 rad). */
    plant.dm_pos_rad = -3.464;

    DualRuntimeConfig_s cfg = MakeTestC2Config(false);
    cfg.full_pitch_sweep_mode = true;
    cfg.control.axis[GIMBAL_PITCH].mechanical_min_rad = -100.0f;
    cfg.control.axis[GIMBAL_PITCH].mechanical_max_rad = 100.0f;
    cfg.control.axis[GIMBAL_PITCH].soft_margin_rad = 0.09f;

    DualRuntime_s rt;
    assert(DualRuntimeInit(&rt, &cfg, PlantSendDm, &plant, 0U));

    uint32_t now = 0U;
    for (; now <= 800U; now += 2U)
    {
        StepPlantAndDeliver(&rt, &plant, now, 0.002);
        if (now % 14U == 0U)
        {
            SendRemoteDual(&rt, now, 2U /* OFF */, 2U /* BOTH */, 0.0f, 0.0f);
        }
        FeedSweepAttitude(&rt, now, (float)TEST_PI, 0.28f, 0.0f, true, true, 0.0f);
        DualRuntimeStep(&rt, now);
        if (rt.status.yaw_ht_state == HT_DRIVE_READY &&
            rt.status.drive_state[GIMBAL_PITCH] == DM_MIT_READY &&
            rt.status.control.fault == 0U && !rt.status.control.needs_off)
        {
            break;
        }
    }
    assert(rt.status.yaw_ht_state == HT_DRIVE_READY);
    assert(rt.status.drive_state[GIMBAL_PITCH] == DM_MIT_READY);
    assert(rt.status.control.fault == 0U);

    /* Arm both axes while barrel is folded backwards. */
    for (unsigned step = 0U; step < 80U; ++step)
    {
        now += 2U;
        StepPlantAndDeliver(&rt, &plant, now, 0.002);
        if (step % 7U == 0U)
        {
            SendRemoteDual(&rt, now, 1U /* MANUAL */, 2U /* BOTH */, 0.0f, 0.0f);
        }
        FeedSweepAttitude(&rt, now, (float)TEST_PI, 0.28f, 0.0f, true, true, 0.0f);
        DualRuntimeStep(&rt, now);
    }
    assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
    assert(rt.status.control.fault == 0U);
    assert(rt.status.drive_state[GIMBAL_PITCH] == DM_MIT_RUNNING);
    assert(rt.status.yaw_ht_state == HT_DRIVE_RUNNING);
    assert(rt.status.control.axis[GIMBAL_PITCH].gravity_nm < -1.0f);

    /* Sweep continuously via CH1 manual stick: -3.464 rad (backwards) -> -4.712 rad
     * (vertical UP +90 deg) -> <= -6.87 rad (forward -34 deg - 360 deg).
     * Once past +90 deg, yaw_continuous stays false permanently. */
    bool yaw_cont = true;
    bool reached_forward = false;
    for (unsigned step = 1U; step <= 1800U; ++step)
    {
        now += 2U;
        double ref_p = rt.status.control.reference[GIMBAL_PITCH].angle_rad;
        double next_p = plant.dm_pos_rad + (ref_p - plant.dm_pos_rad) * (0.002 / 0.015);
        plant.dm_vel_rad_s = (next_p - plant.dm_pos_rad) / 0.002;
        plant.dm_pos_rad = next_p;
        StepPlantAndDeliver(&rt, &plant, now, 0.002);
        if (step % 7U == 0U)
        {
            float pstick = (plant.dm_pos_rad > -6.87) ? -0.9f : 0.0f;
            SendRemoteDual(&rt, now, 1U /* MANUAL */, 2U /* BOTH */, 0.0f, pstick);
        }

        bool in_singularity = fabs(plant.dm_pos_rad - (-4.71238898)) < 0.20;
        if (in_singularity)
        {
            yaw_cont = false;
        }
        float imu_roll = (plant.dm_pos_rad > -4.71238898) ? (float)TEST_PI : 0.0f;
        float imu_pitch = in_singularity ? 1.56f :
                          (plant.dm_pos_rad > -4.71238898 ? 0.28f : -0.59f);
        float imu_yaw = (plant.dm_pos_rad > -4.71238898) ? 0.0f : (float)TEST_PI;
        FeedSweepAttitude(&rt, now, imu_roll, imu_pitch, imu_yaw, !in_singularity, yaw_cont, 0.0f);
        DualRuntimeStep(&rt, now);

        assert(rt.status.control.fault == 0U);
        assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
        assert(rt.status.drive_state[GIMBAL_PITCH] == DM_MIT_RUNNING);
        assert(rt.status.yaw_ht_state == HT_DRIVE_RUNNING);
        if (plant.dm_pos_rad <= -6.85)
        {
            reached_forward = true;
        }
    }
    assert(!yaw_cont);
    assert(reached_forward);
    double expected_g = 1.334 * cos(plant.dm_pos_rad) + 0.091 * sin(plant.dm_pos_rad);
    assert(rt.status.control.axis[GIMBAL_PITCH].gravity_nm > 0.7f);
    assert(fabs((double)rt.status.control.axis[GIMBAL_PITCH].gravity_nm - expected_g) < 0.05);
}

int main(void)
{
    TestUncommissionedFailClosed();
    TestDualC2EndToEnd(false);
    TestDualC2EndToEnd(true);
    TestYawExternalOwnerAndSeamlessTakeover();
    TestFullPitchSweepAcross90Deg();
    printf("test_yaw_c2_integration: ALL PASSED\n");
    return 0;
}
