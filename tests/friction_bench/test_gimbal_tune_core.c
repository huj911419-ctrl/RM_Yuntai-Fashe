/* Focused host unit test for pure-C11 GimbalTuneCore (parse, validate, bumpless apply). */
#include "gimbal_tune_core.h"
#include "gimbal_bench_config.h"
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void WriteI16LE(uint8_t *dst, int16_t v)
{
    uint16_t raw;
    memcpy(&raw, &v, sizeof(raw));
    dst[0] = (uint8_t)(raw & 0xFFU);
    dst[1] = (uint8_t)((raw >> 8U) & 0xFFU);
}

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

typedef struct
{
    uint8_t ht_mode;
    double ht_pos_rad;
    double ht_vel_rad_s;
    HtFdcanFrame_s ht_last_rx;
    bool ht_rx_pending;

    bool dm_on;
    double dm_pos_rad;
    double dm_vel_rad_s;
    double dm_last_tqe_cmd;
    DmMitFrame_s dm_last_rx;
    bool dm_rx_pending;
} TunePlant_s;

static bool SendHt(void *ctx, const HtFdcanFrame_s *tx, bool em)
{
    (void)em;
    TunePlant_s *p = ctx;
    HtFdcanFrame_s rx = {0};
    rx.id = HtFdcanRxId(HT_FDCAN_TYPE_TINT16, 1U);
    if (tx->length == 2U && tx->data[0] == HT_MODE_QUERY && tx->data[1] == HT_QUERY_FW_VERSION)
    {
        rx.length = 4U;
        rx.data[0] = HT_QUERY_FW_VERSION;
        rx.data[1] = 1U;
        rx.data[2] = 8U;
        rx.data[3] = 0U;
        p->ht_last_rx = rx;
        p->ht_rx_pending = true;
        return true;
    }
    if (tx->length == 2U && tx->data[0] == HT_MODE_STOP && tx->data[1] == HT_QUERY_STATE)
    {
        p->ht_mode = HT_MODE_STOP;
    }
    else if (tx->length == 4U && tx->data[0] == HT_MODE_VEL && tx->data[1] == HT_QUERY_STATE)
    {
        p->ht_mode = HT_MODE_VEL;
    }
    rx.length = 8U;
    rx.data[0] = HT_QUERY_STATE;
    rx.data[1] = p->ht_mode;
    rx.data[2] = 0U;
    WriteI16LE(&rx.data[3], WrapPosRaw5000(p->ht_pos_rad));
    WriteI16LE(&rx.data[5], (int16_t)llround((p->ht_vel_rad_s / HT_FDCAN_TWO_PI) * HT_FDCAN_TINT16_VEL_SCALE));
    p->ht_last_rx = rx;
    p->ht_rx_pending = true;
    return true;
}

static bool SendDm(void *ctx, const DmMitFrame_s frames[2], uint8_t mask, bool em)
{
    (void)em;
    TunePlant_s *p = ctx;
    if (!(mask & (1U << GIMBAL_PITCH)))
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
        rx.data[4] = 1U;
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
            p->dm_last_tqe_cmd = 0.0;
        }
        else
        {
            uint16_t t_raw = (uint16_t)(((tx->data[6] & 0x0FU) << 8U) | tx->data[7]);
            p->dm_last_tqe_cmd = ((double)t_raw / 4095.0) * (2.0 * GIMBAL_BENCH_PITCH_MIT_TMAX_NM) - GIMBAL_BENCH_PITCH_MIT_TMAX_NM;
        }
        uint16_t p_raw = (uint16_t)llround(((p->dm_pos_rad + GIMBAL_BENCH_PITCH_MIT_PMAX_RAD) / (2.0 * GIMBAL_BENCH_PITCH_MIT_PMAX_RAD)) * 65535.0);
        uint16_t v_raw = (uint16_t)llround(((p->dm_vel_rad_s + GIMBAL_BENCH_PITCH_MIT_VMAX_RAD_S) / (2.0 * GIMBAL_BENCH_PITCH_MIT_VMAX_RAD_S)) * 4095.0);
        uint16_t t_raw = (uint16_t)llround(((p->dm_last_tqe_cmd + GIMBAL_BENCH_PITCH_MIT_TMAX_NM) / (2.0 * GIMBAL_BENCH_PITCH_MIT_TMAX_NM)) * 4095.0);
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

static DualRuntimeConfig_s MakeCfg(void)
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
            .run_velocity_limit_rad_s = 6.0f,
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

static void TestParseAndValidate(void)
{
    DualRuntimeConfig_s cfg = MakeCfg();
    GimbalTuneParams_s base, out;
    char err[64];

    GimbalTuneExtract(&cfg, &base);
    assert(fabsf(base.p_kp - 12.0f) < 1e-6f);
    assert(fabsf(base.y_kp - GIMBAL_BENCH_YAW_VEL_KP_OUT_S) < 1e-6f);

    /* Multi key=val */
    assert(GimbalTuneParseLine("p_kp=28.5 p_kv=1.4 p_aff=1 y_bff=0 y_btau=0.012", &base, &out, err, sizeof(err)));
    assert(fabsf(out.p_kp - 28.5f) < 1e-5f && fabsf(out.p_kv - 1.4f) < 1e-5f);
    assert(out.p_aff && !out.y_bff && fabsf(out.y_btau - 0.012f) < 1e-5f);
    assert(GimbalTuneApplyToConfig(&out, &cfg, err, sizeof(err)));

    /* Single key val */
    assert(GimbalTuneParseLine("p_gcos 1.32", &base, &out, err, sizeof(err)));
    assert(fabsf(out.p_gcos - 1.32f) < 1e-5f);

    /* Reject bad inputs */
    assert(!GimbalTuneParseLine("", &base, &out, err, sizeof(err)));
    assert(!GimbalTuneParseLine("bogus=1.0", &base, &out, err, sizeof(err)));
    assert(!GimbalTuneParseLine("p_kp=nan", &base, &out, err, sizeof(err)));
    assert(!GimbalTuneParseLine("p_kp=inf", &base, &out, err, sizeof(err)));
    assert(!GimbalTuneParseLine("p_kp=12abc", &base, &out, err, sizeof(err)));
    assert(!GimbalTuneParseLine("p_kp=999", &base, &out, err, sizeof(err)));
    assert(!GimbalTuneParseLine("p_aff=2", &base, &out, err, sizeof(err)));
    assert(!GimbalTuneParseLine("p_kp=10 p_kv", &base, &out, err, sizeof(err)));

    /* Routh-Hurwitz rejection: (b+kv)*kp <= J*ki => (0.02+0.05)*1.0 = 0.07 <= 0.5*60 = 30 */
    DualRuntimeConfig_s rh_cfg = MakeCfg();
    GimbalTuneExtract(&rh_cfg, &base);
    assert(GimbalTuneParseLine("p_kp=1 p_kv=0.05 p_j=0.5 p_ki=60", &base, &out, err, sizeof(err)));
    assert(!GimbalTuneApplyToConfig(&out, &rh_cfg, err, sizeof(err)));

    /* Rate > yaw velocity limit rejection (yaw_velocity.velocity_limit_rad_s = 5.236, try 5.2? lower limit first) */
    DualRuntimeConfig_s lim_cfg = MakeCfg();
    lim_cfg.control.yaw_velocity.velocity_limit_rad_s = 3.0f;
    GimbalTuneExtract(&lim_cfg, &base);
    assert(GimbalTuneParseLine("y_rate=3.5", &base, &out, err, sizeof(err)));
    assert(!GimbalTuneApplyToConfig(&out, &lim_cfg, err, sizeof(err)));

    /* Valid agile profile keeps safety/hardware limits intact */
    DualRuntimeConfig_s orig = MakeCfg();
    DualRuntimeConfig_s mod = orig;
    GimbalTuneExtract(&orig, &base);
    assert(GimbalTuneParseLine("p_kp=35 p_kv=1.5 p_ki=4 p_gcos=1.30 p_gsin=0.10 p_rate=2.5 p_acc=20 p_dec=35 y_kp=9 y_slew=60 y_btau=0.012 y_rate=3.5 deadband=0.06 expo=0.4", &base, &out, err, sizeof(err)));
    assert(GimbalTuneApplyToConfig(&out, &mod, err, sizeof(err)));
    assert(mod.control.axis[GIMBAL_PITCH].lqr.torque_limit_nm == orig.control.axis[GIMBAL_PITCH].lqr.torque_limit_nm);
    assert(mod.control.axis[GIMBAL_PITCH].mechanical_min_rad == orig.control.axis[GIMBAL_PITCH].mechanical_min_rad);
    assert(mod.control.axis[GIMBAL_PITCH].mechanical_max_rad == orig.control.axis[GIMBAL_PITCH].mechanical_max_rad);
    assert(mod.control.yaw_velocity.velocity_limit_rad_s == orig.control.yaw_velocity.velocity_limit_rad_s);
    assert(mod.output_enabled == orig.output_enabled);
}

static void StepRt(DualRuntime_s *rt, TunePlant_s *p, uint32_t now)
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
    DbusInput_s in = {.channel = {0, 0, 0, 0}, .s1 = 1, .s2 = 2, .received_ms = now, .sequence = now + 1U, .valid = true};
    DualRuntimeRemoteInput(rt, &in);
    AttitudeOutput_s att = {
        .pitch_rad = (float)(p->dm_pos_rad - GIMBAL_BENCH_PITCH_ZERO_MOTOR_RAD),
        .yaw_unwrapped_rad = p->ht_pos_rad,
        .gyro_rad_s = {0.0f, (float)p->dm_vel_rad_s, (float)p->ht_vel_rad_s},
        .sample_ms = now, .state = ATTITUDE_TRACKING,
        .valid = true, .heading_valid = true, .yaw_continuous = true
    };
    DualRuntimeAttitude(rt, &att, 1U, true);
    DualRuntimeStep(rt, now);
}

static void TestBumplessRuntimeApply(void)
{
    DualRuntimeConfig_s cfg = MakeCfg();
    TunePlant_s plant = {.ht_mode = HT_MODE_STOP, .dm_pos_rad = GIMBAL_BENCH_PITCH_ZERO_MOTOR_RAD};
    DualRuntime_s rt;
    assert(DualRuntimeInit(&rt, &cfg, SendDm, &plant, 0U));

    uint32_t now = 0U;
    for (; now < 1500U; now += 2U)
    {
        StepRt(&rt, &plant, now);
    }
    assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
    assert(rt.status.motor_running_mask == GIMBAL_BOTH_AXES);
    assert(rt.control.pitch.core.ready);
    assert(rt.status.control.axis[GIMBAL_PITCH].torque_nm > 1.0f);

    /* Apply new gravity & gains + nonzero I/ESO first. */
    GimbalTuneParams_s base, next;
    char err[64];
    GimbalTuneExtract(&rt.config, &base);
    assert(GimbalTuneParseLine("p_kp=30 p_kv=1.2 p_ki=2.0 p_eso=0.3 p_gcos=1.35 p_gsin=0.10 y_kp=8.0 y_slew=60 y_btau=0.012 p_rate=2.0 y_rate=3.0", &base, &next, err, sizeof(err)));
    assert(GimbalTuneApplyRuntimeBumpless(&rt, &next, err, sizeof(err)));

    /* Must stay ready and output continuous holding torque (no zero-torque warmup drop). */
    assert(rt.control.pitch.core.ready);
    StepRt(&rt, &plant, now);
    now += 2U;
    assert(rt.control.pitch.core.ready);
    assert(rt.status.control.enabled_mask == GIMBAL_BOTH_AXES);
    assert(rt.status.control.axis[GIMBAL_PITCH].torque_nm > 1.15f);
    assert(fabsf(rt.status.control.axis[GIMBAL_PITCH].gravity_nm - 1.35f) < 0.05f);
    assert(fabsf(rt.control.yaw_cascade.config.kp_out_s - 8.0f) < 1e-5f);
    assert(fabsf(rt.control.yaw_cascade.config.base_rate_lpf_tau_s - 0.012f) < 1e-5f);

    /* Zeroing ki and eso must clear integral_nm and compensation_nm cleanly. */
    rt.control.pitch.core.integral_nm = 0.25f;
    rt.control.pitch.core.compensation_nm = -0.15f;
    GimbalTuneExtract(&rt.config, &base);
    assert(GimbalTuneParseLine("p_ki=0 p_eso=0", &base, &next, err, sizeof(err)));
    assert(GimbalTuneApplyRuntimeBumpless(&rt, &next, err, sizeof(err)));
    assert(rt.control.pitch.core.integral_nm == 0.0f);
    assert(rt.control.pitch.core.compensation_nm == 0.0f);

    /* Safety gates unchanged. */
    assert(rt.status.output_gate);
    assert(rt.config.control.axis[GIMBAL_PITCH].lqr.torque_limit_nm == cfg.control.axis[GIMBAL_PITCH].lqr.torque_limit_nm);
    assert(rt.config.control.axis[GIMBAL_PITCH].mechanical_min_rad == cfg.control.axis[GIMBAL_PITCH].mechanical_min_rad);
    assert(rt.config.control.axis[GIMBAL_PITCH].mechanical_max_rad == cfg.control.axis[GIMBAL_PITCH].mechanical_max_rad);
}

int main(void)
{
    TestParseAndValidate();
    TestBumplessRuntimeApply();
    puts("PASS gimbal_tune_core: parse, validate, Routh/limit guards, bumpless runtime apply");
    return 0;
}
