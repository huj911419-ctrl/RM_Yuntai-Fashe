/** @file gimbal_bench.c
 * @brief Runs DualRuntime (Pitch DM4310 LQR + Yaw HT5036 C2) inside friction_bench. */
#include "../bench_features.h"
#include "gimbal_bench.h"
#include "gimbal_bench_config.h"
#include "gimbal_imu_config.h"
#include "gimbal_tune_core.h"
#include "yaw_recorder.h"
#include "yaw_trial.h"
#include "vision_bench.h"
#include "friction_remote_bench.h"
#include "control_platform.h"
#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* Keep all large runtime/status buffers in static BSS, never on RTOS task stacks. */
static DualRuntime_s runtime;
static DualRuntimeStatus_s published;
static GimbalImuStatus_s imu_published;
static GimbalBenchPortStats_s port_published;
static FrictionRemoteBenchStatus_s step_rc;
static GimbalImuStatus_s step_imu;
static GimbalBenchStatus_s cmd_status;
#if defined(__arm__) && defined(STM32H723xx)
__attribute__((section(".ram_d1")))
#endif
static YawRecorder_s yaw_rec;

static bool initialized;
static bool port_ready;
static bool commissioned;
static bool have_step;
static uint32_t last_step_ms;
static bool pending_clear;
static bool pending_tune;
static GimbalTuneParams_s pending_tune_params;
static uint32_t tune_revision;
static bool pending_yrec_arm;
static bool pending_yrec_freeze;
static YawTrial_s yaw_trial;
static uint8_t pending_ytrial_cmd; /* 0=none, 1=anchor, 2=pulse, 3=center, 4=stop */
static int16_t pending_ytrial_ch0;
static uint32_t pending_ytrial_move_ms;
static YawTrial_s ytrial_published;
static Can2Handover_s yaw_handover;
static Can2Handover_s handover_published;
static bool pending_handover_bypass;
static bool pending_handover_request;
static bool handover_wheel_pending;
static uint32_t handover_wheel_since_ms;
#if GIMBAL_BENCH_YAW_EXTERNAL_ONLY
static HtFdcanFeedback_s yaw_obs_fb;
static bool yaw_obs_seen;
static uint32_t yaw_obs_init_ms;
static uint32_t yaw_obs_last_rx_ms;
static uint32_t yaw_obs_last_query_ms;
#endif
#if BENCH_ENABLE_YAW_POS_LOCK_TEST
static bool yaw_pos_lock_req;
#endif

typedef enum
{
    BOOT_LEVEL_WAIT_ARM = 0,
    BOOT_LEVEL_MOVING,
    BOOT_LEVEL_DONE
} BootLevelState_e;

static BootLevelState_e boot_level_state;
static double boot_level_yaw_ctrl_rad;
static double boot_level_pitch_target_rad;
static bool boot_level_target_from_fwd;
static uint32_t boot_level_start_ms;
static uint32_t boot_level_settle_ms;
static bool yaw_boot_center_seeded;
static double yaw_boot_center_mech_rad;
static bool vis_lpf_seeded;
static double vis_lpf_yaw_rad;
static double vis_lpf_pitch_rad;
static uint32_t rc_free_seq;
static bool rc_free_active_state;
static bool boot_level_done_pub;
static bool rc_free_pub;
static bool yaw_soft_limit_pub;
static double yaw_center_mech_pub;

static int16_t ClampI16Scaled(double value, double scale)
{
    double s = round(value * scale);
    if (!isfinite(s)) return 0;
    if (s > 32767.0) return 32767;
    if (s < -32768.0) return -32768;
    return (int16_t)s;
}

static uint16_t ClampAgeU16(uint32_t now_ms, uint32_t sample_ms)
{
    uint32_t age = now_ms - sample_ms;
    return age > 65535U ? 65535U : (uint16_t)age;
}

static DualRuntimeConfig_s BuildConfig(void)
{
    const uint8_t axes = GIMBAL_BOTH_AXES;
    const bool enabled = (GIMBAL_BENCH_ENABLE_OUTPUT != 0) && BENCH_ENABLE_REMOTE && BENCH_ATTITUDE_ACTIVE;
    const bool yaw_ht_ok = enabled && (GIMBAL_BENCH_YAW_HT_PROTOCOL_CONFIRMED != 0);
    const bool yaw_enc_ok = enabled && (GIMBAL_BENCH_YAW_HT_ENCODER_CONFIRMED != 0);

    DualRuntimeConfig_s c = {
        .control = {
            .installed_axes = axes,
            .hardware_confirmed = enabled,
            .max_step_ms = 10U,
            .remote_timeout_ms = GIMBAL_BENCH_REMOTE_TIMEOUT_MS,
            .imu_timeout_ms = 20U,
            .motor_timeout_ms = 100U,
            .vision_timeout_ms = 100U,
            .velocity_feedforward = true,
            .auto_arm_centered_manual = (GIMBAL_BENCH_DIRECT_MANUAL_ARM != 0),
            .auto_rearm_centered_manual = (GIMBAL_BENCH_DIRECT_MANUAL_ARM != 0 && GIMBAL_BENCH_AUTO_REARM != 0),
            .yaw_control_mode = GIMBAL_YAW_CTRL_VELOCITY_CASCADE,
            .yaw_velocity = {
                .kp_out_s = GIMBAL_BENCH_YAW_VEL_KP_OUT_S,
                .velocity_limit_rad_s = GIMBAL_BENCH_YAW_VEL_LIMIT_RAD_S,
                .velocity_slew_rad_s2 = GIMBAL_BENCH_YAW_VEL_SLEW_RAD_S2,
                .base_rate_lpf_tau_s = 0.0f,
                .tracking_error_limit_rad = 0.5f,
                .maximum_measured_rate_rad_s = 6.0f,
                .dt_min_s = 0.001f,
                .dt_max_s = 0.010f,
                .feedback_timeout_s = 0.020f,
                .reference_timeout_s = 0.100f,
                .limit_enabled = false,
                .velocity_feedforward = true,
                .base_rate_feedforward = (GIMBAL_BENCH_YAW_BASE_RATE_FF != 0),
                .notch_freq_hz = GIMBAL_BENCH_YAW_NOTCH_FREQ_HZ,
                .notch_z_num = GIMBAL_BENCH_YAW_NOTCH_Z_NUM,
                .notch_z_den = GIMBAL_BENCH_YAW_NOTCH_Z_DEN,
                .accel_ff_s = GIMBAL_BENCH_YAW_ACCEL_FF_S,
                .ref_lpf_tau_s = GIMBAL_BENCH_YAW_REF_LPF_TAU_S,
                .ki_out_s2 = GIMBAL_BENCH_YAW_KI_OUT_S2
            }
        },
        .remote = {
            .channel = {0U, 1U},
            .direction = {-1, 1},
            .max_rate_rad_s = {GIMBAL_BENCH_YAW_MAX_RATE_RAD_S, GIMBAL_BENCH_PITCH_MAX_RATE_RAD_S},
            .deadband = GIMBAL_BENCH_STICK_DEADBAND,
            .expo = GIMBAL_BENCH_STICK_EXPO,
            .timeout_ms = GIMBAL_BENCH_REMOTE_TIMEOUT_MS,
            .manual_only = true,
            .direct_manual_control = (GIMBAL_BENCH_DIRECT_MANUAL_ARM != 0)
        },
        .yaw_ht_drive = {
            .control_mode = HT_CTRL_VELOCITY,
            .protocol = {
                .motor_id = GIMBAL_BENCH_YAW_HT_MOTOR_ID,
                .expected_model = GIMBAL_BENCH_YAW_HT_MODEL,
                .control_format = HT_FORMAT_TINT16,
                .classic_can = true,
                .use_brs = false,
                .motor_rad_per_joint_rad = GIMBAL_BENCH_YAW_HT_TRANSMISSION,
                .direction = GIMBAL_BENCH_YAW_HT_DIRECTION,
                .velocity_limit_rad_s = GIMBAL_BENCH_YAW_VEL_LIMIT_RAD_S,
                .torque_ff_limit_nm = GIMBAL_BENCH_YAW_HT_TORQUE_LIMIT_NM,
                .kp_limit = 0.0f,
                .kd_limit = 0.0f,
                .command_timeout_ms = 40U,
                .transport_confirmed = yaw_ht_ok,
                .velocity_protocol_confirmed = yaw_ht_ok,
                .mit_protocol_confirmed = false,
                .global_torque_limit_confirmed = yaw_ht_ok,
                .comm_timeout_confirmed = yaw_ht_ok
            },
            .power_up_delay_ms = 500U,
            .feedback_timeout_ms = GIMBAL_BENCH_YAW_HT_TIMEOUT_MS,
            .setup_timeout_ms = 3000U,
            .retry_ms = 20U,
            .stop_velocity_limit_rad_s = 0.5f,
            .stop_torque_limit_nm = 0.5f,
            .run_velocity_limit_rad_s = 6.0f,
            .run_torque_limit_nm = GIMBAL_BENCH_YAW_HT_TORQUE_LIMIT_NM,
            .max_position_error_rad = 0.5f,
            .position_zero_rad = 0.0f,
            .encoder_confirmed = yaw_enc_ok
        },
        .send_ht = GimbalBenchPortSendHt,
        .minimum_cos_pitch = 0.2f,
        .installation_confirmed = GIMBAL_IMU_MOUNTING_CONFIRMED,
        .output_enabled = enabled,
        .full_pitch_sweep_mode = true,
        .yaw_use_encoder_feedback = (GIMBAL_BENCH_YAW_USE_ENCODER_FEEDBACK != 0)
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
            .direction = GIMBAL_BENCH_PITCH_DIRECTION,
            .motor_rad_per_joint_rad = GIMBAL_BENCH_PITCH_TRANSMISSION,
            .command_timeout_ms = 10U,
            .protocol_confirmed = enabled
        },
        .position_zero_motor_rad = GIMBAL_BENCH_PITCH_ZERO_MOTOR_RAD,
        .position_wrap_rad = GIMBAL_BENCH_PITCH_WRAP_MOTOR_RAD,
        .temperature_limit_c = GIMBAL_BENCH_PITCH_TEMPERATURE_C,
        .feedback_timeout_ms = c.control.motor_timeout_ms,
        .setup_timeout_ms = 3000U,
        .retry_ms = 20U,
        .encoder_confirmed = enabled
    };

    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        DualGimbalAxisConfig_s *axis = &c.control.axis[i];
        axis->trajectory = (GimbalTrajectoryConfig_s){
            .max_rate_rad_s = c.remote.max_rate_rad_s[i],
            .acceleration_rad_s2 = 3.0f,
            .deceleration_rad_s2 = 5.0f,
            .tracking_window_rad = 0.2f
        };
        axis->maximum_tracking_error_rad = 0.5f;
        axis->maximum_measured_rate_rad_s = 6.0f;
        axis->maximum_temperature_c = GIMBAL_BENCH_PITCH_TEMPERATURE_C;
        axis->limit_enabled = (i == GIMBAL_PITCH);
        axis->lqr = (YawConfig){
            .integral_limit_nm = 0.05f,
            .antiwindup_rate_s = 2.0f,
            .coulomb_velocity_rad_s = 0.04f,
            .eso_bandwidth_rad_s = 20.0f,
            .eso_gain = 0.3f,
            .disturbance_limit_nm = 0.15f,
            .compensation_limit_nm = 0.08f,
            .compensation_slew_nm_s = 3.0f,
            .torque_limit_nm = (i == GIMBAL_PITCH) ? GIMBAL_BENCH_PITCH_TORQUE_LIMIT_NM : 0.3f,
            .torque_slew_nm_s = 8.0f,
            .dt_min_s = 0.001f,
            .dt_max_s = 0.010f,
            .feedback_timeout_s = 0.020f,
            .reference_timeout_s = 0.10f,
            .position_min_rad = -FLT_MAX,
            .position_max_rad = FLT_MAX,
            .velocity_limit_rad_s = axis->maximum_measured_rate_rad_s,
            .tracking_error_limit_rad = axis->maximum_tracking_error_rad
        };
    }

    DualGimbalAxisConfig_s *yaw = &c.control.axis[GIMBAL_YAW];
    yaw->trajectory.acceleration_rad_s2 = GIMBAL_BENCH_YAW_ACC_RAD_S2;
    yaw->trajectory.deceleration_rad_s2 = GIMBAL_BENCH_YAW_DEC_RAD_S2;

    DualGimbalAxisConfig_s *pitch = &c.control.axis[GIMBAL_PITCH];
    pitch->trajectory.acceleration_rad_s2 = GIMBAL_BENCH_PITCH_ACC_RAD_S2;
    pitch->trajectory.deceleration_rad_s2 = GIMBAL_BENCH_PITCH_DEC_RAD_S2;
    pitch->mechanical_min_rad = GIMBAL_BENCH_PITCH_MIN_RAD;
    pitch->mechanical_max_rad = GIMBAL_BENCH_PITCH_MAX_RAD;
    pitch->soft_margin_rad = GIMBAL_BENCH_PITCH_MARGIN_RAD;
    pitch->gravity_cos_nm = GIMBAL_BENCH_PITCH_GRAVITY_COS_NM;
    pitch->gravity_sin_nm = GIMBAL_BENCH_PITCH_GRAVITY_SIN_NM;
    pitch->lqr.inertia_kg_m2 = GIMBAL_BENCH_PITCH_INERTIA_KG_M2;
    pitch->lqr.damping_nm_s_rad = GIMBAL_BENCH_PITCH_DAMPING_NM_S_RAD;
    pitch->lqr.coulomb_nm = GIMBAL_BENCH_PITCH_COULOMB_NM;
    pitch->lqr.k_position = GIMBAL_BENCH_PITCH_K_POSITION;
    pitch->lqr.k_velocity = GIMBAL_BENCH_PITCH_K_VELOCITY;
    pitch->lqr.k_integral = GIMBAL_BENCH_PITCH_K_INTEGRAL;
    pitch->lqr.eso_gain = GIMBAL_BENCH_PITCH_ESO_GAIN;
    pitch->lqr.torque_slew_nm_s = GIMBAL_BENCH_PITCH_TORQUE_SLEW_NM_S;
    pitch->lqr.integral_limit_nm = 1.5f;
    pitch->lqr.disturbance_limit_nm = 2.0f;
    pitch->lqr.compensation_limit_nm = 1.0f;
    return c;
}

void GimbalBenchInit(void)
{
    if (!BENCH_FRICTION_GIMBAL_ACTIVE)
    {
        return;
    }
    const uint32_t now = ControlPlatformNowMs();
    port_ready = GimbalBenchPortInit(GIMBAL_BENCH_PITCH_ESC_ID,
                                     GIMBAL_BENCH_PITCH_MASTER_ID,
                                     GIMBAL_BENCH_YAW_HT_MOTOR_ID);
    DualRuntimeConfig_s cfg = BuildConfig();
    commissioned = DualRuntimeInit(&runtime, &cfg, GimbalBenchPortSendDm, NULL, now);
    Can2HandoverConfig_s ho_cfg = {
        .initial_delay_ms = GIMBAL_BENCH_HANDOVER_INIT_DELAY_MS,
        .tx_period_ms = GIMBAL_BENCH_HANDOVER_TX_PERIOD_MS,
        .settle_quiet_ms = GIMBAL_BENCH_HANDOVER_SETTLE_QUIET_MS,
        .settle_max_ms = GIMBAL_BENCH_HANDOVER_SETTLE_MAX_MS,
        .manual_trigger = (GIMBAL_BENCH_HANDOVER_MANUAL_TRIGGER != 0),
        .direct_takeover = (GIMBAL_BENCH_HANDOVER_DIRECT_TAKEOVER != 0)
    };
    (void)Can2HandoverInit(&yaw_handover, &ho_cfg, now);
#if GIMBAL_BENCH_YAW_EXTERNAL_ONLY || GIMBAL_BENCH_ENABLE_CAN2_HANDOVER
    DualRuntimeSetYawExternalOwner(&runtime, true, now);
#else
    Can2HandoverForceMaster(&yaw_handover);
    (void)Can2HandoverStep(&yaw_handover, now);
#endif
    if (!port_ready)
    {
        DualRuntimeTransportFault(&runtime, 1U);
    }
    runtime.status.control = runtime.control.status;
    (void)GimbalImuInit(now);

    GimbalImuGetStatus(&step_imu);
    GimbalBenchPortStats_s pstats;
    GimbalBenchPortGetStats(&pstats);

    uint32_t lock = ControlPlatformEnter();
    published = runtime.status;
    imu_published = step_imu;
    port_published = pstats;
    initialized = true;
    have_step = false;
    pending_clear = false;
    pending_tune = false;
    pending_yrec_arm = false;
    pending_yrec_freeze = false;
    pending_ytrial_cmd = 0U;
    pending_ytrial_ch0 = 0;
    pending_ytrial_move_ms = 0U;
#if BENCH_ENABLE_YAW_POS_LOCK_TEST
    yaw_pos_lock_req = false;
#endif
    tune_revision = 0U;
    YawRecorderInit(&yaw_rec);
    YawTrialInit(&yaw_trial);
    ytrial_published = yaw_trial;
    handover_published = yaw_handover;
    pending_handover_bypass = false;
    pending_handover_request = false;
    handover_wheel_pending = false;
    handover_wheel_since_ms = 0U;
    boot_level_state = (GIMBAL_BENCH_BOOT_LEVEL_PITCH != 0) ? BOOT_LEVEL_WAIT_ARM : BOOT_LEVEL_DONE;
    boot_level_yaw_ctrl_rad = 0.0;
    boot_level_pitch_target_rad = 0.0;
    boot_level_target_from_fwd = false;
    boot_level_start_ms = 0U;
    boot_level_settle_ms = 0U;
    yaw_boot_center_seeded = false;
    yaw_boot_center_mech_rad = 0.0;
    vis_lpf_seeded = false;
    vis_lpf_yaw_rad = 0.0;
    vis_lpf_pitch_rad = 0.0;
    rc_free_seq = 0U;
    rc_free_active_state = false;
#if GIMBAL_BENCH_YAW_EXTERNAL_ONLY
    memset(&yaw_obs_fb, 0, sizeof(yaw_obs_fb));
    yaw_obs_seen = false;
    yaw_obs_init_ms = now;
    yaw_obs_last_rx_ms = now;
    yaw_obs_last_query_ms = now;
#endif
    ControlPlatformExit(lock);
}

void GimbalBenchTask(uint32_t now_ms)
{
    if (!BENCH_FRICTION_GIMBAL_ACTIVE || !initialized)
    {
        return;
    }
    if (have_step && (uint32_t)(now_ms - last_step_ms) < GIMBAL_BENCH_PERIOD_MS)
    {
        return;
    }
    have_step = true;
    last_step_ms = now_ms;

    GimbalBenchHandoverCan_s ho_rx;
    for (unsigned budget = 0U; budget < 16U && GimbalBenchPortPopHandover403(&ho_rx); ++budget)
    {
        (void)Can2HandoverOnRx403(&yaw_handover, ho_rx.data, ho_rx.length, ho_rx.received_ms);
    }

    GimbalBenchDmCan_s dm;
    for (unsigned budget = 0U; budget < 64U && GimbalBenchPortPopDm(&dm); ++budget)
    {
        DualRuntimeCan(&runtime, &dm.frame, dm.received_ms, now_ms);
    }
    GimbalBenchHtCan_s ht;
    for (unsigned budget = 0U; budget < 64U && GimbalBenchPortPopHt(&ht); ++budget)
    {
#if GIMBAL_BENCH_YAW_EXTERNAL_ONLY
        HtFdcanFeedback_s decoded;
        if (HtFdcanDecodeState(&runtime.config.yaw_ht_drive.protocol, &ht.frame, ht.received_ms, &decoded))
        {
            yaw_obs_fb = decoded;
        }
        else
        {
            yaw_obs_fb.received_ms = ht.received_ms;
        }
        yaw_obs_seen = true;
        yaw_obs_last_rx_ms = ht.received_ms;
#else
        if (Can2HandoverMasterOwns(&yaw_handover))
        {
            DualRuntimeHtCan(&runtime, &ht.frame, ht.received_ms, now_ms);
        }
        else
        {
            Can2HandoverObserveMotorRx(&yaw_handover, ht.received_ms);
        }
#endif
    }
#if GIMBAL_BENCH_YAW_EXTERNAL_ONLY
    if (port_ready && commissioned &&
        (uint32_t)(now_ms - yaw_obs_init_ms) >= 500U &&
        (!yaw_obs_seen || (uint32_t)(now_ms - yaw_obs_last_rx_ms) >= 120U) &&
        (uint32_t)(now_ms - yaw_obs_last_query_ms) >= 100U)
    {
        HtFdcanFrame_s qframe;
        if (HtFdcanEncodeQueryState(&runtime.config.yaw_ht_drive.protocol, HT_FORMAT_TINT16, &qframe))
        {
            (void)GimbalBenchPortSendHt(NULL, &qframe, false);
        }
        yaw_obs_last_query_ms = now_ms;
    }
#endif

#if BENCH_FRICTION_REMOTE_ACTIVE
    memset(&step_rc, 0, sizeof(step_rc));
    FrictionRemoteBenchGetStatus(&step_rc);
#endif

    GimbalImuGetStatus(&step_imu);
    bool imu_ctrl_ok = step_imu.port_ready &&
                       step_imu.sensor_state == BMI088_SENSOR_READY &&
                       step_imu.sensor_fault == 0U &&
                       step_imu.attitude.state == ATTITUDE_TRACKING &&
                       step_imu.attitude.fault == 0U &&
                       step_imu.attitude.valid;
    DualRuntimeAttitude(&runtime, &step_imu.attitude, step_imu.reference_id, imu_ctrl_ok);

    uint32_t lock = ControlPlatformEnter();
    bool req_clear = pending_clear;
    pending_clear = false;
    bool req_tune = pending_tune;
    GimbalTuneParams_s req_tune_params = pending_tune_params;
    pending_tune = false;
    bool req_yrec_arm = pending_yrec_arm;
    pending_yrec_arm = false;
    bool req_yrec_freeze = pending_yrec_freeze;
    pending_yrec_freeze = false;
    uint8_t req_yt = pending_ytrial_cmd;
    int16_t req_yt_ch0 = pending_ytrial_ch0;
    uint32_t req_yt_ms = pending_ytrial_move_ms;
    bool req_ho_bypass = pending_handover_bypass;
    pending_handover_bypass = false;
    bool req_ho_request = pending_handover_request;
    pending_handover_request = false;
#if BENCH_ENABLE_YAW_POS_LOCK_TEST
    bool req_pos_lock = yaw_pos_lock_req;
#endif
    pending_ytrial_cmd = 0U;
    ControlPlatformExit(lock);

#if GIMBAL_BENCH_YAW_EXTERNAL_ONLY
    (void)req_ho_request;
    (void)req_ho_bypass;
    (void)handover_wheel_pending;
    (void)handover_wheel_since_ms;
#else
    if (req_ho_request)
    {
        (void)Can2HandoverRequestTakeover(&yaw_handover, now_ms);
    }
#if BENCH_FRICTION_REMOTE_ACTIVE
    {
        bool rc_ho_online = step_rc.initialized && step_rc.remote.online &&
                            step_rc.remote.input.valid && step_rc.remote.input.wheel_valid &&
                            (uint32_t)(now_ms - step_rc.remote.input.received_ms) <= GIMBAL_BENCH_REMOTE_TIMEOUT_MS;
        bool wheel_up = rc_ho_online && (step_rc.remote.input.wheel <= -GIMBAL_BENCH_HANDOVER_WHEEL_HIGH);
        if (yaw_handover.state == CAN2_HANDOVER_IDLE && wheel_up)
        {
            if (!handover_wheel_pending)
            {
                handover_wheel_pending = true;
                handover_wheel_since_ms = now_ms;
            }
            else if ((uint32_t)(now_ms - handover_wheel_since_ms) >= GIMBAL_BENCH_HANDOVER_WHEEL_DEBOUNCE_MS)
            {
                handover_wheel_pending = false;
                (void)Can2HandoverRequestTakeover(&yaw_handover, now_ms);
            }
        }
        else
        {
            handover_wheel_pending = false;
        }
    }
#endif
    if (req_ho_bypass)
    {
        Can2HandoverForceMaster(&yaw_handover);
    }
    Can2HandoverStepResult_s ho_res = Can2HandoverStep(&yaw_handover, now_ms);
    if (ho_res.send_303)
    {
        uint8_t ho_tx[CAN2_HANDOVER_DLC];
        Can2HandoverGetTxPayload(ho_tx);
        (void)GimbalBenchPortSendHandover303(ho_tx);
    }
    if (ho_res.takeover_just_completed)
    {
        GimbalBenchPortFlushHt();
        DualRuntimeSetYawExternalOwner(&runtime, false, now_ms);
    }
#endif

    if (GIMBAL_BENCH_YAW_HALF_SPAN_RAD > 0.0f &&
        !yaw_boot_center_seeded &&
        !runtime.yaw_external_owner &&
        runtime.yaw_ht.have_feedback)
    {
        yaw_boot_center_mech_rad = runtime.yaw_ht.mechanical_rad;
        yaw_boot_center_seeded = true;
        DualRuntimeSetYawSoftSpan(&runtime, true, yaw_boot_center_mech_rad,
                                  (double)GIMBAL_BENCH_YAW_HALF_SPAN_RAD);
    }

#if BENCH_FRICTION_REMOTE_ACTIVE
    DbusInput_s rc_in = step_rc.gimbal_input;
    bool real_rc_valid = step_rc.initialized && step_rc.gimbal_input.valid;
    if (real_rc_valid)
    {
        rc_free_active_state = false;
        float db = runtime.config.remote.deadband;
        bool phys_centered = fabsf(rc_in.channel[0]) <= db && fabsf(rc_in.channel[1]) <= db;
        bool yaw_armed = ((runtime.status.control.enabled_mask >> GIMBAL_YAW) & 1U) != 0U;
        bool yaw_ready_for_trial = yaw_armed && Can2HandoverMasterOwns(&yaw_handover) &&
                                   !runtime.status.yaw_handover_priming;
        bool any_fault = runtime.status.control.fault != 0U || runtime.status.yaw_ht_fault != 0U;
        double yaw_now = step_imu.attitude.yaw_unwrapped_rad;
#if BENCH_ENABLE_YAW_POS_LOCK_TEST
        if (req_pos_lock)
        {
            YawTrialStop(&yaw_trial);
        }
        else if (req_yt == 1U)
#else
        if (req_yt == 1U)
#endif
        {
            YawTrialSetAnchor(&yaw_trial, yaw_now);
        }
        else if (req_yt == 2U && rc_in.valid && phys_centered && yaw_ready_for_trial && !any_fault)
        {
            if (YawTrialStartPulse(&yaw_trial, yaw_now, req_yt_ch0, req_yt_ms, now_ms))
            {
                req_yrec_arm = true;
            }
        }
        else if (req_yt == 3U && rc_in.valid && phys_centered && yaw_ready_for_trial && !any_fault)
        {
            (void)YawTrialStartCenter(&yaw_trial, yaw_now, now_ms);
        }
        else if (req_yt == 4U)
        {
            YawTrialStop(&yaw_trial);
        }
        float vch0 = 0.0f;
#if BENCH_ENABLE_YAW_POS_LOCK_TEST
        if (!req_pos_lock &&
            YawTrialStep(&yaw_trial, now_ms, yaw_now, rc_in.valid, phys_centered, yaw_ready_for_trial, any_fault, &vch0))
#else
        if (YawTrialStep(&yaw_trial, now_ms, yaw_now, rc_in.valid, phys_centered, yaw_ready_for_trial, any_fault, &vch0))
#endif
        {
            rc_in.channel[0] = vch0;
        }
        DualRuntimeRemoteInput(&runtime, &rc_in);
    }
    else if (GIMBAL_BENCH_ALLOW_RC_FREE_VISION != 0)
    {
        YawTrialStop(&yaw_trial);
        rc_free_active_state = true;
        DbusInput_s synth = {
            .received_ms = now_ms,
            .sequence = ++rc_free_seq,
            .valid = true
        };
        rc_in = synth;
        DualRuntimeRemoteInput(&runtime, &synth);
    }
    else if (step_rc.initialized)
    {
        rc_free_active_state = false;
        DualRuntimeRemoteInput(&runtime, &rc_in);
    }
#else
    DbusInput_s rc_in = {0};
    bool real_rc_valid = false;
    if (GIMBAL_BENCH_ALLOW_RC_FREE_VISION != 0)
    {
        rc_free_active_state = true;
        DbusInput_s synth = {
            .received_ms = now_ms,
            .sequence = ++rc_free_seq,
            .valid = true
        };
        rc_in = synth;
        DualRuntimeRemoteInput(&runtime, &synth);
    }
#endif
    if (req_clear)
    {
        (void)DualRuntimeClearAutoArmFault(&runtime, now_ms);
    }
    if (req_tune && GimbalTuneApplyRuntimeBumpless(&runtime, &req_tune_params, NULL, 0U))
    {
        lock = ControlPlatformEnter();
        ++tune_revision;
        ControlPlatformExit(lock);
    }

#if BENCH_ENABLE_YAW_POS_LOCK_TEST
    DualRuntimeSetYawPosLock(&runtime, req_pos_lock);
#endif
    {
        uint8_t req_run = runtime.yaw_external_owner ? (1U << GIMBAL_PITCH) : GIMBAL_BOTH_AXES;
        bool gimbal_running = runtime.status.control.enabled_mask == GIMBAL_BOTH_AXES &&
                              runtime.status.control.fault == 0U &&
                              (runtime.status.motor_running_mask & req_run) == req_run &&
                              runtime.input_attitude_valid &&
                              runtime.yaw_sweep_seeded;
        float db = runtime.config.remote.deadband;
        bool stick_moved = real_rc_valid &&
                           (fabsf(rc_in.channel[0]) > db || fabsf(rc_in.channel[1]) > db);
        bool fwd = fabsf(step_imu.attitude.roll_rad) < 1.0f &&
                   fabsf(step_imu.attitude.pitch_rad) < 1.25f;

        if (boot_level_state == BOOT_LEVEL_WAIT_ARM)
        {
            if (stick_moved)
            {
                boot_level_state = BOOT_LEVEL_DONE;
            }
            else if (gimbal_running)
            {
                boot_level_yaw_ctrl_rad = runtime.yaw_sweep_angle_rad;
                boot_level_target_from_fwd = fwd;
                boot_level_pitch_target_rad = fwd
                    ? ((double)runtime.drive[GIMBAL_PITCH].mechanical_rad -
                       (double)step_imu.attitude.pitch_rad)
                    : 0.0;
                boot_level_start_ms = now_ms;
                boot_level_settle_ms = 0U;
                boot_level_state = BOOT_LEVEL_MOVING;
            }
        }
        else if (boot_level_state == BOOT_LEVEL_MOVING)
        {
            if (stick_moved)
            {
                boot_level_state = BOOT_LEVEL_DONE;
            }
            else if (!gimbal_running)
            {
                boot_level_state = BOOT_LEVEL_WAIT_ARM;
            }
            else
            {
                if (!boot_level_target_from_fwd && fwd)
                {
                    boot_level_pitch_target_rad =
                        (double)runtime.drive[GIMBAL_PITCH].mechanical_rad -
                        (double)step_imu.attitude.pitch_rad;
                    boot_level_target_from_fwd = true;
                }
                if (fwd && fabsf(step_imu.attitude.pitch_rad) <= 0.035f &&
                    fabsf(runtime.feedback.rate_rad_s[GIMBAL_PITCH]) <= 0.15f)
                {
                    boot_level_settle_ms += GIMBAL_BENCH_PERIOD_MS;
                }
                else
                {
                    boot_level_settle_ms = 0U;
                }
                if (boot_level_settle_ms >= 150U ||
                    (uint32_t)(now_ms - boot_level_start_ms) >= 5000U)
                {
                    boot_level_state = BOOT_LEVEL_DONE;
                }
            }
        }

        if (boot_level_state == BOOT_LEVEL_MOVING)
        {
            vis_lpf_seeded = false;
            vis_lpf_yaw_rad = 0.0;
            vis_lpf_pitch_rad = 0.0;
            DualGimbalTrackTarget_s lvl = {
                .active = true,
                .angle_rad = {boot_level_yaw_ctrl_rad, boot_level_pitch_target_rad}
            };
            DualRuntimeSetVisionTrack(&runtime, &lvl);
        }
        else
        {
#if BENCH_VISION_ACTIVE
            VisionBenchControlInput_s vin;
            VisionBenchGetControlInput(&vin);
            DualGimbalTrackTarget_s world_vt = {0};
            if (boot_level_state == BOOT_LEVEL_DONE &&
                vin.allow_track && vin.cmd_fresh && vin.cmd.control)
            {
                DgeVisionTargetOut_s world;
                if (DgeVisionCmdToImuWorld(&vin.cmd, -0.60f, 0.80f, &world))
                {
                    static const double kTwoPi = 6.28318530717958647692;
                    if (!vis_lpf_seeded && imu_ctrl_ok &&
                        isfinite(step_imu.attitude.yaw_rad) &&
                        isfinite(step_imu.attitude.pitch_rad))
                    {
                        vis_lpf_yaw_rad = (double)step_imu.attitude.yaw_rad;
                        vis_lpf_pitch_rad = (double)step_imu.attitude.pitch_rad;
                        vis_lpf_seeded = true;
                    }
                    if (vis_lpf_seeded)
                    {
                        double db = (double)GIMBAL_BENCH_VISION_DEADBAND_RAD;
                        double dt = (double)GIMBAL_BENCH_PERIOD_MS * 0.001;
                        double tau = (double)GIMBAL_BENCH_VISION_LPF_TAU_S;
                        double alpha = (tau > 0.0) ? (dt / (tau + dt)) : 1.0;

                        double d_yaw = remainder(world.yaw_rad - vis_lpf_yaw_rad, kTwoPi);
                        double d_pitch = world.pitch_rad - vis_lpf_pitch_rad;
                        double eff_yaw = (fabs(d_yaw) > db) ? (d_yaw - copysign(db, d_yaw)) : 0.0;
                        double eff_pitch = (fabs(d_pitch) > db) ? (d_pitch - copysign(db, d_pitch)) : 0.0;
                        vis_lpf_yaw_rad = remainder(vis_lpf_yaw_rad + alpha * eff_yaw, kTwoPi);
                        vis_lpf_pitch_rad += alpha * eff_pitch;

                        world_vt.active = true;
                        world_vt.angle_rad[GIMBAL_YAW] = vis_lpf_yaw_rad;
                        world_vt.angle_rad[GIMBAL_PITCH] = vis_lpf_pitch_rad;
                        if (world.vel_valid)
                        {
                            world_vt.rate_valid_mask = GIMBAL_BOTH_AXES;
                            world_vt.rate_rad_s[GIMBAL_YAW] = world.yaw_vel_rad_s;
                            world_vt.rate_rad_s[GIMBAL_PITCH] = world.pitch_vel_rad_s;
                        }
                    }
                }
                else
                {
                    vis_lpf_seeded = false;
                }
            }
            else
            {
                vis_lpf_seeded = false;
            }
            DualRuntimeSetWorldVisionTrack(&runtime, &world_vt);
#else
            DualRuntimeSetVisionTrack(&runtime, NULL);
#endif
        }
    }
    DualRuntimeStep(&runtime, now_ms);

    const DualRuntimeStatus_s *rs = &runtime.status;
    float wrate = runtime.feedback.world_yaw_rate_valid
                      ? runtime.feedback.world_yaw_rate_rad_s
                      : runtime.feedback.rate_rad_s[GIMBAL_YAW];
    uint8_t yflags = 0U;
    if (((rs->control.enabled_mask >> GIMBAL_YAW) & 1U) != 0U) yflags |= YAW_REC_FLAG_EN;
    if (rs->control.axis[GIMBAL_YAW].saturated)                 yflags |= YAW_REC_FLAG_SAT;
    if (rs->yaw_ht_motor.mode == HT_MODE_VEL)                   yflags |= YAW_REC_FLAG_VEL_MODE;
    if (rs->control.fault != 0U)                                yflags |= YAW_REC_FLAG_CTRL_FAULT;
    if (rs->yaw_ht_fault != 0U)                                 yflags |= YAW_REC_FLAG_HT_FAULT;
    YawRecSample_s rec_sample = {
        .t_ms = now_ms,
        .ht_fb_cnt = rs->feedback_count[GIMBAL_YAW],
        .y_ref_mrad = (int32_t)TextConsoleScaled(rs->control.reference[GIMBAL_YAW].angle_rad, 1000.0),
        .y_imu_mrad = (int32_t)TextConsoleScaled(rs->attitude.yaw_unwrapped_rad, 1000.0),
        .y_mech_mrad = (int32_t)TextConsoleScaled(rs->mechanical_rad[GIMBAL_YAW], 1000.0),
        .ch0_milli = ClampI16Scaled(rc_in.channel[0], 1000.0),
        .y_wrate_mrad_s = ClampI16Scaled(wrate, 1000.0),
        .y_jvel_mrad_s = ClampI16Scaled(rs->yaw_ht_motor.velocity_rad_s, 1000.0),
        .y_vcmd_mrad_s = ClampI16Scaled(rs->control.axis[GIMBAL_YAW].velocity_cmd_rad_s, 1000.0),
        .y_vref_mrad_s = ClampI16Scaled(rs->control.axis[GIMBAL_YAW].target_rate_rad_s, 1000.0),
        .ht_fb_age_ms = ClampAgeU16(now_ms, rs->yaw_ht_motor.received_ms),
        .imu_age_ms = ClampAgeU16(now_ms, rs->attitude.sample_ms),
        .flags = yflags,
        .ht_mode = rs->yaw_ht_motor.mode
    };
    int16_t rel_thr = ClampI16Scaled(runtime.config.remote.deadband, 1000.0);
    if (rel_thr < 32762) rel_thr = (int16_t)(rel_thr + 5);

    GimbalBenchPortStats_s pstats;
    GimbalBenchPortGetStats(&pstats);
    lock = ControlPlatformEnter();
    if (req_yrec_arm)
    {
        YawRecorderArmRelease(&yaw_rec, 120, rel_thr);
    }
    if (req_yrec_freeze)
    {
        YawRecorderFreezeNow(&yaw_rec);
    }
    YawRecorderPush(&yaw_rec, &rec_sample);
#if GIMBAL_BENCH_YAW_EXTERNAL_ONLY
    if (yaw_obs_seen)
    {
        runtime.status.yaw_ht_seen = true;
        runtime.status.yaw_ht_motor = yaw_obs_fb;
        runtime.status.mechanical_rad[GIMBAL_YAW] = (float)yaw_obs_fb.position_rad;
    }
#endif
    published = runtime.status;
    boot_level_done_pub = (boot_level_state == BOOT_LEVEL_DONE);
    rc_free_pub = rc_free_active_state;
    yaw_soft_limit_pub = runtime.control.yaw_soft_span.enabled;
    yaw_center_mech_pub = yaw_boot_center_mech_rad;
    ytrial_published = yaw_trial;
    imu_published = step_imu;
    port_published = pstats;
    handover_published = yaw_handover;
    ControlPlatformExit(lock);
}

bool GimbalBenchCalibrationAllowed(void)
{
    uint32_t lock = ControlPlatformEnter();
    /* Allow parallel boot calibration and standalone IMU checks while both axes
     * are disabled; AttitudeUpdate still enforces 0.5 s strict stillness and
     * DUAL_FAULT_MOTOR still blocks enabling if CAN2 motors are offline. */
    bool off = !initialized ||
               (published.control.enabled_mask == 0U &&
                published.motor_on_mask == 0U);
    ControlPlatformExit(lock);
    return off;
}

void GimbalBenchGetStatus(GimbalBenchStatus_s *out)
{
    if (out == NULL)
    {
        return;
    }
    uint32_t lock = ControlPlatformEnter();
    out->initialized = initialized;
    out->port_ready = port_ready;
    out->commissioned = commissioned;
    out->boot_level_done = boot_level_done_pub;
    out->rc_free_active = rc_free_pub;
    out->yaw_soft_limit_active = yaw_soft_limit_pub;
    out->yaw_center_mech_rad = yaw_center_mech_pub;
    out->runtime = published;
    out->imu = imu_published;
    out->port = port_published;
    out->handover = handover_published;
    ControlPlatformExit(lock);
}

#if BENCH_ENABLE_YAW_POS_LOCK_TEST
void GimbalBenchSetYawPosLock(bool enable)
{
    uint32_t lock = ControlPlatformEnter();
    yaw_pos_lock_req = enable;
    ControlPlatformExit(lock);
}

bool GimbalBenchGetYawPosLock(void)
{
    uint32_t lock = ControlPlatformEnter();
    bool req = yaw_pos_lock_req;
    ControlPlatformExit(lock);
    return req;
}
#endif

static const char *DmStageName(DmMitDriveState_e st)
{
    static const char *const names[] = {
        "UNCFG", "STOP", "CHK", "READY", "PRIMED", "START", "RUN", "FAULT"
    };
    return (unsigned)st < sizeof(names) / sizeof(names[0]) ? names[st] : "?";
}

static const char *HtStageName(HtFdcanDriveState_e st)
{
    static const char *const names[] = {
        "UNCFG", "WAIT", "CHK", "STOP", "READY", "START", "RUN", "FAULT"
    };
    return (unsigned)st < sizeof(names) / sizeof(names[0]) ? names[st] : "?";
}

static void PrintPitchStatus(TextConsole_s *console, const GimbalBenchStatus_s *s)
{
    const DualRuntimeStatus_s *r = &s->runtime;
    TextConsolePrint(console,
        "PITCH_CFG,output_en=%u,cfg_ok=%u,port=%u,esc=0x%02x,master=0x%02x,min_mrad=%ld,max_mrad=%ld,zero_mrad=%ld",
        (unsigned)r->output_gate, (unsigned)r->configuration_valid, (unsigned)s->port_ready,
        GIMBAL_BENCH_PITCH_ESC_ID, GIMBAL_BENCH_PITCH_MASTER_ID,
        (long)TextConsoleScaled(GIMBAL_BENCH_PITCH_MIN_RAD, 1000.0),
        (long)TextConsoleScaled(GIMBAL_BENCH_PITCH_MAX_RAD, 1000.0),
        (long)TextConsoleScaled(GIMBAL_BENCH_PITCH_ZERO_MOTOR_RAD, 1000.0));
    TextConsolePrint(console,
        "PITCH_DRIVE,stage=%s,mode_ok=%u,on=%u,fb_cnt=%lu,fault=0x%lx,temp_C=%u/%u,mech_mrad=%ld",
        DmStageName(r->drive_state[GIMBAL_PITCH]), (unsigned)r->mode_confirmed[GIMBAL_PITCH],
        (unsigned)r->motor[GIMBAL_PITCH].on, (unsigned long)r->feedback_count[GIMBAL_PITCH],
        (unsigned long)r->drive_fault[GIMBAL_PITCH],
        r->motor[GIMBAL_PITCH].mos_temperature_c, r->motor[GIMBAL_PITCH].rotor_temperature_c,
        (long)TextConsoleScaled(r->mechanical_rad[GIMBAL_PITCH], 1000.0));
    TextConsolePrint(console,
        "PITCH_CTRL,en=%u,ref_mrad=%ld,imu_mrad=%ld,err_mrad=%ld,torque_mNm=%ld,grav_mNm=%ld,fault=0x%lx,needs_off=%u",
        (unsigned)((r->control.enabled_mask >> GIMBAL_PITCH) & 1U),
        (long)TextConsoleScaled(r->control.reference[GIMBAL_PITCH].angle_rad, 1000.0),
        (long)TextConsoleScaled(r->attitude.pitch_rad, 1000.0),
        (long)TextConsoleScaled(r->control.axis[GIMBAL_PITCH].error_rad, 1000.0),
        (long)TextConsoleScaled(r->control.axis[GIMBAL_PITCH].torque_nm, 1000.0),
        (long)TextConsoleScaled(r->control.axis[GIMBAL_PITCH].gravity_nm, 1000.0),
        (unsigned long)r->control.fault, (unsigned)r->control.needs_off);
}

static void PrintGimbalTune(TextConsole_s *console, const DualRuntimeConfig_s *cfg, uint32_t rev)
{
    GimbalTuneParams_s p;
    GimbalTuneExtract(cfg, &p);
    TextConsolePrint(console,
        "GTUNE_P,rev=%lu,kp_m=%ld,kv_m=%ld,ki_m=%ld,gcos_m=%ld,gsin_m=%ld,eso_m=%ld,esobw_m=%ld,j_u=%ld,b_m=%ld,coul_m=%ld,slew_m=%ld,cslew_m=%ld,vtau_ms=%ld,aff=%u",
        (unsigned long)rev,
        (long)TextConsoleScaled(p.p_kp, 1000.0),
        (long)TextConsoleScaled(p.p_kv, 1000.0),
        (long)TextConsoleScaled(p.p_ki, 1000.0),
        (long)TextConsoleScaled(p.p_gcos, 1000.0),
        (long)TextConsoleScaled(p.p_gsin, 1000.0),
        (long)TextConsoleScaled(p.p_eso, 1000.0),
        (long)TextConsoleScaled(p.p_esobw, 1000.0),
        (long)TextConsoleScaled(p.p_j, 1000000.0),
        (long)TextConsoleScaled(p.p_b, 1000.0),
        (long)TextConsoleScaled(p.p_coul, 1000.0),
        (long)TextConsoleScaled(p.p_slew, 1000.0),
        (long)TextConsoleScaled(p.p_cslew, 1000.0),
        (long)TextConsoleScaled(p.p_vtau, 1000.0),
        (unsigned)p.p_aff);
    TextConsolePrint(console,
        "GTUNE_Y,kp_m=%ld,slew_m=%ld,btau_ms=%ld,bff=%u,nf_m=%ld,nzn_m=%ld,nzd_m=%ld,aff_m=%ld,rtau_ms=%ld,ki_m=%ld",
        (long)TextConsoleScaled(p.y_kp, 1000.0),
        (long)TextConsoleScaled(p.y_slew, 1000.0),
        (long)TextConsoleScaled(p.y_btau, 1000.0),
        (unsigned)p.y_bff,
        (long)TextConsoleScaled(p.y_nf, 1000.0),
        (long)TextConsoleScaled(p.y_nzn, 1000.0),
        (long)TextConsoleScaled(p.y_nzd, 1000.0),
        (long)TextConsoleScaled(p.y_aff, 1000.0),
        (long)TextConsoleScaled(p.y_rtau, 1000.0),
        (long)TextConsoleScaled(p.y_ki, 1000.0));
    TextConsolePrint(console,
        "GTUNE_T,p_rate_m=%ld,p_acc_m=%ld,p_dec_m=%ld,y_rate_m=%ld,y_acc_m=%ld,y_dec_m=%ld,db_m=%ld,expo_m=%ld",
        (long)TextConsoleScaled(p.p_rate, 1000.0),
        (long)TextConsoleScaled(p.p_acc, 1000.0),
        (long)TextConsoleScaled(p.p_dec, 1000.0),
        (long)TextConsoleScaled(p.y_rate, 1000.0),
        (long)TextConsoleScaled(p.y_acc, 1000.0),
        (long)TextConsoleScaled(p.y_dec, 1000.0),
        (long)TextConsoleScaled(p.deadband, 1000.0),
        (long)TextConsoleScaled(p.expo, 1000.0));
}

bool GimbalBenchConsoleCommand(TextConsole_s *console, const char *line, uint32_t now_ms)
{
    (void)now_ms;
    if (console == NULL || line == NULL)
    {
        return false;
    }
    bool is_gimbal = strncmp(line, "gimbal", 6U) == 0 && (line[6] == '\0' || line[6] == ' ');
    bool is_pitch_status = strcmp(line, "pitch status") == 0;
    bool is_gtune = strncmp(line, "gtune", 5U) == 0 && (line[5] == '\0' || line[5] == ' ');
    bool is_yrec = strncmp(line, "yrec", 4U) == 0 && (line[4] == '\0' || line[4] == ' ');
    bool is_ytrial = strncmp(line, "ytrial", 6U) == 0 && (line[6] == '\0' || line[6] == ' ');
    bool is_handover = strncmp(line, "handover", 8U) == 0 && (line[8] == '\0' || line[8] == ' ');
#if BENCH_ENABLE_YAW_POS_LOCK_TEST
    bool is_yaw = strncmp(line, "yaw", 3U) == 0 && (line[3] == '\0' || line[3] == ' ');
    if (!is_gimbal && !is_pitch_status && !is_gtune && !is_yrec && !is_ytrial && !is_handover && !is_yaw)
#else
    if (!is_gimbal && !is_pitch_status && !is_gtune && !is_yrec && !is_ytrial && !is_handover)
#endif
    {
        return false;
    }
    if (!BENCH_FRICTION_GIMBAL_ACTIVE)
    {
        TextConsolePrint(console, "GIMBAL,enabled=0; BENCH_ENABLE_FRICTION_GIMBAL=0");
        return true;
    }
    if (is_handover)
    {
        if (strcmp(line, "handover") == 0 || strcmp(line, "handover status") == 0)
        {
            GimbalBenchGetStatus(&cmd_status);
            const Can2Handover_s *ho = &cmd_status.handover;
            TextConsolePrint(console,
                "HANDOVER,state=%s,tx303=%lu,rx403=%lu,rx_bad=%lu,motor_wait=%lu,aborts=%lu,priming=%u,bypass=%u,ho_tx=%lu,ho_rx=%lu,ho_rej=%lu,last403=%02X%02X%02X%02X%02X%02X%02X%02X(%u)",
                Can2HandoverStateName(ho->state),
                (unsigned long)ho->tx_303_count,
                (unsigned long)ho->rx_403_valid_count,
                (unsigned long)ho->rx_403_invalid_count,
                (unsigned long)ho->motor_rx_during_wait,
                (unsigned long)ho->settle_abort_count,
                (unsigned)cmd_status.runtime.yaw_handover_priming,
                (unsigned)ho->bypassed,
                (unsigned long)cmd_status.port.ho_tx,
                (unsigned long)cmd_status.port.ho_rx,
                (unsigned long)cmd_status.port.ho_rej,
                ho->last_rx_403[0], ho->last_rx_403[1], ho->last_rx_403[2], ho->last_rx_403[3],
                ho->last_rx_403[4], ho->last_rx_403[5], ho->last_rx_403[6], ho->last_rx_403[7],
                (unsigned)ho->last_rx_len);
            return true;
        }
        if (strcmp(line, "handover request") == 0)
        {
#if GIMBAL_BENCH_YAW_EXTERNAL_ONLY
            TextConsolePrint(console, "[INFO] Yaw已禁用(GIMBAL_BENCH_YAW_EXTERNAL_ONLY=1)，完全由他板控制");
#else
            uint32_t lock = ControlPlatformEnter();
            pending_handover_request = true;
            ControlPlatformExit(lock);
            TextConsolePrint(console, "[OK] HANDOVER request queued (sending 0x303 to slave)");
#endif
            return true;
        }
        if (strcmp(line, "handover bypass") == 0)
        {
#if GIMBAL_BENCH_YAW_EXTERNAL_ONLY
            TextConsolePrint(console, "[INFO] Yaw已禁用(GIMBAL_BENCH_YAW_EXTERNAL_ONLY=1)，完全由他板控制");
#else
            uint32_t lock = ControlPlatformEnter();
            pending_handover_bypass = true;
            ControlPlatformExit(lock);
            TextConsolePrint(console, "[OK] HANDOVER bypass queued (single-board mode: taking over Yaw now)");
#endif
            return true;
        }
        TextConsolePrint(console, "[ERR] HANDOVER: handover status | handover request | handover bypass");
        return true;
    }
#if BENCH_ENABLE_YAW_POS_LOCK_TEST
    if (is_yaw)
    {
        if (strcmp(line, "yaw poslock") == 0 || strcmp(line, "yaw lock") == 0)
        {
            GimbalBenchSetYawPosLock(true);
            TextConsolePrint(console, "[OK] FW2 YAW 0x1D internal position lock ON (STOP->0x1D, Pitch unaffected)");
            return true;
        }
        if (strcmp(line, "yaw unlock") == 0)
        {
            GimbalBenchSetYawPosLock(false);
            TextConsolePrint(console, "[OK] FW2 YAW 0x1D internal position lock OFF (STOP->0x1C)");
            return true;
        }
        if (strcmp(line, "yaw") == 0 || strcmp(line, "yaw status") == 0)
        {
            GimbalBenchGetStatus(&cmd_status);
            const DualRuntimeStatus_s *r = &cmd_status.runtime;
            bool req = GimbalBenchGetYawPosLock();
            long pos_raw = (long)r->yaw_ht_motor.position_raw;
            long lock_raw = (r->yaw_pos_hold_phase != 0U) ? (long)r->yaw_pos_hold_target_raw : pos_raw;
            TextConsolePrint(console,
                "YAW_POSLOCK,req=%u,phase=%u,ht_mode=%u,lock_raw=%ld,pos_raw=%ld,err_lsb=%ld,mech_mrad=%ld,fc=0x%x,flt=0x%lx",
                (unsigned)req, (unsigned)r->yaw_pos_hold_phase, (unsigned)r->yaw_ht_motor.mode,
                lock_raw, pos_raw, lock_raw - pos_raw,
                (long)TextConsoleScaled(r->mechanical_rad[GIMBAL_YAW], 1000.0),
                (unsigned)r->yaw_ht_motor.fault_code, (unsigned long)r->yaw_ht_fault);
            return true;
        }
        TextConsolePrint(console, "[ERR] YAW (FW2): yaw poslock | yaw lock | yaw unlock | yaw status");
        return true;
    }
#endif
    if (is_ytrial)
    {
        if (strcmp(line, "ytrial") == 0 || strcmp(line, "ytrial status") == 0)
        {
            YawTrial_s yt;
            uint32_t lock = ControlPlatformEnter();
            yt = ytrial_published;
            ControlPlatformExit(lock);
            TextConsolePrint(console,
                "YTRIAL,state=%u,abort=%u,anc_ok=%u,anc_mrad=%ld,done=%lu",
                (unsigned)yt.state, (unsigned)yt.last_abort, (unsigned)yt.anchor_valid,
                (long)TextConsoleScaled(yt.anchor_yaw_rad, 1000.0),
                (unsigned long)yt.completed_count);
            return true;
        }
        if (strcmp(line, "ytrial anchor") == 0)
        {
            uint32_t lock = ControlPlatformEnter();
            pending_ytrial_cmd = 1U;
            ControlPlatformExit(lock);
            TextConsolePrint(console, "[OK] YTRIAL anchor queued");
            return true;
        }
        if (strcmp(line, "ytrial center") == 0)
        {
            uint32_t lock = ControlPlatformEnter();
            pending_ytrial_cmd = 3U;
            ControlPlatformExit(lock);
            TextConsolePrint(console, "[OK] YTRIAL center queued");
            return true;
        }
        if (strcmp(line, "ytrial stop") == 0)
        {
            uint32_t lock = ControlPlatformEnter();
            pending_ytrial_cmd = 4U;
            ControlPlatformExit(lock);
            TextConsolePrint(console, "[OK] YTRIAL stop queued");
            return true;
        }
        if (strncmp(line, "ytrial pulse ", 13U) == 0)
        {
            const char *cur = line + 13U;
            char *end = NULL;
            long ch0_m = strtol(cur, &end, 10);
            if (end == cur || (ch0_m < 0 ? -ch0_m : ch0_m) < YAW_TRIAL_MIN_CH0 ||
                (ch0_m < 0 ? -ch0_m : ch0_m) > YAW_TRIAL_MAX_CH0)
            {
                TextConsolePrint(console, "[ERR] YTRIAL: |ch0| must be 150..650");
                return true;
            }
            long ms = strtol(end, &end, 10);
            if (*end != '\0' || ms < (long)YAW_TRIAL_MIN_MOVE_MS || ms > (long)YAW_TRIAL_MAX_MOVE_MS)
            {
                TextConsolePrint(console, "[ERR] YTRIAL: move_ms must be 60..600");
                return true;
            }
            uint32_t lock = ControlPlatformEnter();
            pending_ytrial_cmd = 2U;
            pending_ytrial_ch0 = (int16_t)ch0_m;
            pending_ytrial_move_ms = (uint32_t)ms;
            ControlPlatformExit(lock);
            TextConsolePrint(console, "[OK] YTRIAL pulse queued ch0=%ld ms=%ld", ch0_m, ms);
            return true;
        }
        TextConsolePrint(console, "[ERR] YTRIAL: anchor | pulse <ch0> <ms> | center | stop | status");
        return true;
    }
    if (is_yrec)
    {
        if (strcmp(line, "yrec help") == 0)
        {
            TextConsolePrint(console, "[YREC] yrec info | yrec arm | yrec freeze | yrec read <start> <1..8>");
            return true;
        }
        if (strcmp(line, "yrec arm") == 0)
        {
            uint32_t lock = ControlPlatformEnter();
            pending_yrec_arm = true;
            pending_yrec_freeze = false;
            ControlPlatformExit(lock);
            TextConsolePrint(console, "[OK] YREC armed (pre=256ms post=1280ms @500Hz)");
            return true;
        }
        if (strcmp(line, "yrec freeze") == 0)
        {
            uint32_t lock = ControlPlatformEnter();
            pending_yrec_freeze = true;
            pending_yrec_arm = false;
            ControlPlatformExit(lock);
            TextConsolePrint(console, "[OK] YREC freeze queued");
            return true;
        }
        if (strcmp(line, "yrec") == 0 || strcmp(line, "yrec info") == 0)
        {
            GimbalBenchGetStatus(&cmd_status);
            YawRecInfo_s info;
            uint32_t lock = ControlPlatformEnter();
            YawRecorderGetInfo(&yaw_rec, &info);
            ControlPlatformExit(lock);
            GimbalTuneParams_s p;
            GimbalTuneExtract(&cmd_status.runtime.configuration, &p);
            TextConsolePrint(console,
                "YREC_INFO,state=%u,count=%u,trig=%u,trig_ms=%lu,seq=%lu,kp_m=%ld,slew_m=%ld,bff=%u,rate_m=%ld,acc_m=%ld,dec_m=%ld",
                (unsigned)info.state, (unsigned)info.count, (unsigned)info.trigger_index,
                (unsigned long)info.trigger_ms, (unsigned long)info.sequence,
                (long)TextConsoleScaled(p.y_kp, 1000.0),
                (long)TextConsoleScaled(p.y_slew, 1000.0),
                (unsigned)p.y_bff,
                (long)TextConsoleScaled(p.y_rate, 1000.0),
                (long)TextConsoleScaled(p.y_acc, 1000.0),
                (long)TextConsoleScaled(p.y_dec, 1000.0));
            return true;
        }
        if (strncmp(line, "yrec read ", 10U) == 0)
        {
            if (TextConsolePending(console) != 0U)
            {
                TextConsolePrint(console, "[BUSY] yrec draining");
                return true;
            }
            const char *cur = line + 10U;
            char *end = NULL;
            long start = strtol(cur, &end, 10);
            if (end == cur || start < 0 || start >= (long)YAW_REC_CAPACITY)
            {
                TextConsolePrint(console, "[ERR] YREC: bad start");
                return true;
            }
            long count = strtol(end, &end, 10);
            if (*end != '\0' || count < 1 || count > 8)
            {
                TextConsolePrint(console, "[ERR] YREC: count must be 1..8");
                return true;
            }
            uint32_t dropped_before = console->dropped_lines;
            unsigned printed = 0U;
            YawRecSample_s s[8];
            uint32_t lock = ControlPlatformEnter();
            for (long k = 0; k < count; ++k)
            {
                if (!YawRecorderRead(&yaw_rec, (uint16_t)(start + k), &s[printed]))
                {
                    break;
                }
                ++printed;
            }
            ControlPlatformExit(lock);
            for (unsigned k = 0U; k < printed; ++k)
            {
                TextConsolePrint(console,
                    "YREC,%u,%lu,%u,%u,%lu,%d,%ld,%ld,%ld,%d,%d,%d,%d,%u,%u",
                    (unsigned)(start + k), (unsigned long)s[k].t_ms,
                    (unsigned)s[k].ht_fb_age_ms, (unsigned)s[k].imu_age_ms,
                    (unsigned long)s[k].ht_fb_cnt, (int)s[k].ch0_milli,
                    (long)s[k].y_ref_mrad, (long)s[k].y_imu_mrad, (long)s[k].y_mech_mrad,
                    (int)s[k].y_wrate_mrad_s, (int)s[k].y_jvel_mrad_s,
                    (int)s[k].y_vcmd_mrad_s, (int)s[k].y_vref_mrad_s,
                    (unsigned)s[k].flags, (unsigned)s[k].ht_mode);
            }
            TextConsolePrint(console, "YREC_END,%u,%u,%u",
                (unsigned)start, printed, (unsigned)(dropped_before == console->dropped_lines));
            return true;
        }
        TextConsolePrint(console, "[ERR] YREC: yrec info | yrec arm | yrec freeze | yrec read <start> <1..8>");
        return true;
    }
    if (is_gtune)
    {
        GimbalBenchGetStatus(&cmd_status);
        uint32_t lock = ControlPlatformEnter();
        uint32_t rev = tune_revision;
        bool has_pend = pending_tune;
        GimbalTuneParams_s pend_copy = pending_tune_params;
        ControlPlatformExit(lock);

        if (strcmp(line, "gtune") == 0 || strcmp(line, "gtune show") == 0)
        {
            PrintGimbalTune(console, &cmd_status.runtime.configuration, rev);
            return true;
        }
        if (strcmp(line, "gtune help") == 0)
        {
            TextConsolePrint(console, "[GTUNE] gtune show | gtune set k=v ... | gtune reset");
            TextConsolePrint(console, "[KEYS] p_kp p_kv p_ki p_gcos p_gsin p_eso p_esobw p_j p_b p_coul p_slew p_cslew p_vtau p_aff");
            TextConsolePrint(console, "[KEYS] y_kp y_slew y_btau y_bff y_nf y_nzn y_nzd y_aff p_rate p_acc p_dec y_rate y_acc y_dec deadband expo");
            return true;
        }
        if (strcmp(line, "gtune reset") == 0)
        {
            DualRuntimeConfig_s def_cfg = BuildConfig();
            GimbalTuneParams_s def_p;
            GimbalTuneExtract(&def_cfg, &def_p);
            char err[64] = {0};
            DualRuntimeConfig_s check_cfg = cmd_status.runtime.configuration;
            if (!GimbalTuneApplyToConfig(&def_p, &check_cfg, err, sizeof(err)))
            {
                TextConsolePrint(console, "[ERR] GTUNE: %s", err);
                return true;
            }
            lock = ControlPlatformEnter();
            pending_tune_params = def_p;
            pending_tune = true;
            ControlPlatformExit(lock);
            TextConsolePrint(console, "[OK] GTUNE reset queued");
            PrintGimbalTune(console, &check_cfg, rev + 1U);
            return true;
        }
        if (strncmp(line, "gtune set ", 10U) == 0)
        {
            GimbalTuneParams_s base;
            if (has_pend)
            {
                base = pend_copy;
            }
            else
            {
                GimbalTuneExtract(&cmd_status.runtime.configuration, &base);
            }
            GimbalTuneParams_s next;
            char err[64] = {0};
            if (!GimbalTuneParseLine(line + 10U, &base, &next, err, sizeof(err)))
            {
                TextConsolePrint(console, "[ERR] GTUNE: %s", err);
                return true;
            }
            DualRuntimeConfig_s preview_cfg = cmd_status.runtime.configuration;
            if (!GimbalTuneApplyToConfig(&next, &preview_cfg, err, sizeof(err)))
            {
                TextConsolePrint(console, "[ERR] GTUNE: %s", err);
                return true;
            }
            lock = ControlPlatformEnter();
            pending_tune_params = next;
            pending_tune = true;
            ControlPlatformExit(lock);
            TextConsolePrint(console, "[OK] GTUNE queued");
            PrintGimbalTune(console, &preview_cfg, rev + 1U);
            return true;
        }
        TextConsolePrint(console, "[ERR] GTUNE: gtune show | gtune set k=v ... | gtune reset | gtune help");
        return true;
    }
    if (is_pitch_status)
    {
        GimbalBenchGetStatus(&cmd_status);
        PrintPitchStatus(console, &cmd_status);
        return true;
    }
    if (strcmp(line, "gimbal") == 0 || strcmp(line, "gimbal help") == 0)
    {
        TextConsolePrint(console, "[GIMBAL] gimbal status | gimbal clear | pitch status | handover status | handover request | handover bypass");
        return true;
    }
    if (strcmp(line, "gimbal clear") == 0)
    {
        uint32_t lock = ControlPlatformEnter();
        pending_clear = true;
        ControlPlatformExit(lock);
        TextConsolePrint(console, "[OK] GIMBAL_CLEAR: 已排队清除故障锁存（仅停机态生效，右摇杆回中300ms自动重武装）");
        return true;
    }
    if (strcmp(line, "gimbal status") == 0)
    {
        GimbalBenchGetStatus(&cmd_status);
        const DualRuntimeStatus_s *r = &cmd_status.runtime;
        TextConsolePrint(console,
            "GIMBAL_MAIN,init=%u,port=%u,cfg=%u,gate=%u,en=0x%x,on=0x%x,run=0x%x,off_ok=%u,fault=0x%lx,needs_off=%u,lvl=%u,rc_free=%u,ylim=%u,cyc=%lu",
            (unsigned)cmd_status.initialized, (unsigned)cmd_status.port_ready,
            (unsigned)r->configuration_valid, (unsigned)r->output_gate,
            (unsigned)r->control.enabled_mask, (unsigned)r->motor_on_mask,
            (unsigned)r->motor_running_mask, (unsigned)r->motors_confirmed_off,
            (unsigned long)r->control.fault, (unsigned)r->control.needs_off,
            (unsigned)cmd_status.boot_level_done, (unsigned)cmd_status.rc_free_active,
            (unsigned)cmd_status.yaw_soft_limit_active,
            (unsigned long)r->cycles);
#if BENCH_ENABLE_YAW_POS_LOCK_TEST
        TextConsolePrint(console,
            "GIMBAL_FW2,poslock_test=1,req=%u,phase=%u",
            (unsigned)GimbalBenchGetYawPosLock(), (unsigned)r->yaw_pos_hold_phase);
#endif
        PrintPitchStatus(console, &cmd_status);
        TextConsolePrint(console,
            "YAW_DRIVE,stage=%s,model_ok=%u,seen=%u,mode=%u,fc=0x%x,fault=0x%lx,mech_mrad=%ld,vcmd_mrad_s=%ld,base_mrad_s=%ld,pos_raw=%ld",
            HtStageName(r->yaw_ht_state), (unsigned)r->yaw_ht_model_confirmed,
            (unsigned)r->yaw_ht_seen, (unsigned)r->yaw_ht_motor.mode,
            (unsigned)r->yaw_ht_motor.fault_code, (unsigned long)r->yaw_ht_fault,
            (long)TextConsoleScaled(r->mechanical_rad[GIMBAL_YAW], 1000.0),
            (long)TextConsoleScaled(r->control.axis[GIMBAL_YAW].velocity_cmd_rad_s, 1000.0),
            (long)TextConsoleScaled(r->control.axis[GIMBAL_YAW].base_rate_est_rad_s, 1000.0),
            (long)r->yaw_ht_motor.position_raw);
        TextConsolePrint(console,
            "GIMBAL_IMU,state=%u,sfault=0x%lx,ast=%u,afault=0x%lx,ok=%u,cal=%u,roll_mrad=%ld,pitch_mrad=%ld,yaw_mrad=%ld",
            (unsigned)cmd_status.imu.sensor_state, (unsigned long)cmd_status.imu.sensor_fault,
            (unsigned)cmd_status.imu.attitude.state, (unsigned long)cmd_status.imu.attitude.fault,
            (unsigned)cmd_status.imu.valid_for_control, (unsigned)cmd_status.imu.attitude.calibration_count,
            (long)TextConsoleScaled(cmd_status.imu.attitude.roll_rad, 1000.0),
            (long)TextConsoleScaled(cmd_status.imu.attitude.pitch_rad, 1000.0),
            (long)TextConsoleScaled(cmd_status.imu.attitude.yaw_unwrapped_rad, 1000.0));
        TextConsolePrint(console,
            "YAW_HANDOVER,state=%s,ext=%u,priming=%u,tx303=%lu,rx403=%lu,ho_tx=%lu,ho_rx=%lu,ho_rej=%lu",
            Can2HandoverStateName(cmd_status.handover.state),
            (unsigned)r->yaw_external_owner,
            (unsigned)r->yaw_handover_priming,
            (unsigned long)cmd_status.handover.tx_303_count,
            (unsigned long)cmd_status.handover.rx_403_valid_count,
            (unsigned long)cmd_status.port.ho_tx,
            (unsigned long)cmd_status.port.ho_rx,
            (unsigned long)cmd_status.port.ho_rej);
        TextConsolePrint(console,
            "GIMBAL_PORT,dm_rx=%lu,dm_tx=%lu,dm_rej=%lu,dm_ovf=%lu,ht_rx=%lu,ht_tx=%lu,ht_rej=%lu,ht_ovf=%lu",
            (unsigned long)cmd_status.port.dm_rx, (unsigned long)cmd_status.port.dm_tx,
            (unsigned long)cmd_status.port.dm_rej, (unsigned long)cmd_status.port.dm_ovf,
            (unsigned long)cmd_status.port.ht_rx, (unsigned long)cmd_status.port.ht_tx,
            (unsigned long)cmd_status.port.ht_rej, (unsigned long)cmd_status.port.ht_ovf);
        return true;
    }
    TextConsolePrint(console, "[ERR] SYNTAX: 可用 gimbal status / gimbal clear / pitch status");
    return true;
}

bool GimbalBenchAxesHealthy(uint32_t now_ms)
{
    if (!initialized || !port_ready || !commissioned)
    {
        return false;
    }
    if (!DualRuntimeAxesHealthy(&runtime.status, now_ms))
    {
        return false;
    }
#if GIMBAL_BENCH_YAW_EXTERNAL_ONLY
    if (!yaw_obs_seen || yaw_obs_fb.fault_code != 0U ||
        (uint32_t)(now_ms - yaw_obs_last_rx_ms) > GIMBAL_BENCH_YAW_HT_TIMEOUT_MS)
    {
        return false;
    }
#endif
    return true;
}
