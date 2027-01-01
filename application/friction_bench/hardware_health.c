#include "../bench_features.h"
#include "hardware_health.h"
#include "hardware_health_core.h"
#include "board_status.h"
#include "control_platform.h"
#include "diagnostics.h"
#include "feeder_bench.h"
#include "friction.h"
#include "friction_config.h"
#include "friction_remote_bench.h"
#include "friction_remote_config.h"
#include "gimbal_bench.h"
#include "gimbal_bench_config.h"
#include "gimbal_imu_config.h"
#include "pitch_aim.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define HW_HEALTH_STEP_PERIOD_MS 10U

static const Friction_Control_Config_s hw_friction_cfg = FRICTION_CONTROL_CONFIG;
static const DjiSpeedMotorConfig_s hw_motor_cfg[FRICTION_MOTOR_COUNT] = FRICTION_MOTOR_CONFIGS;

static HwLinkTracker_s trk_remote;
static HwLinkTracker_s trk_wheel[FRICTION_MOTOR_COUNT];
static HwLinkTracker_s trk_feeder;
static HwLinkTracker_s trk_pitch;
static HwLinkTracker_s trk_yaw;
static HwLinkTracker_s trk_imu;
static uint32_t uart_err_baseline;
static uint32_t uart_err_prev_report;
static uint32_t uart_ovf_baseline;
static uint32_t can1_rej_baseline;
static uint32_t can1_ovf_baseline;
static uint32_t can2_rej_baseline;
static uint32_t can2_ovf_baseline;
static uint32_t last_step_ms;
static bool have_step;

/* Task-private scratch buffers keep large telemetry structs off task stacks. */
static Friction_Telemetry_s step_ft;
static FrictionRemoteBenchStatus_s step_rc;
static FeederBenchStatus_s step_fb;
static PitchAimStatus_s step_pa;
static GimbalBenchStatus_s step_gb;

static Friction_Telemetry_s rep_ft;
static FrictionRemoteBenchStatus_s rep_rc;
static FeederBenchStatus_s rep_fb;
static PitchAimStatus_s rep_pa;
static GimbalBenchStatus_s rep_gb;
static BoardStatus_s rep_board;

static long RoundInt(double value)
{
    return (long)TextConsoleScaled(round(value), 1.0);
}

static bool IsRemoteOnlineNow(const FrictionRemoteBenchStatus_s *rc, uint32_t now_ms)
{
    if (!BENCH_FRICTION_REMOTE_ACTIVE || !rc->initialized || !rc->port.started)
    {
        return false;
    }
    return (now_ms - rc->sample_ms <= hw_friction_cfg.max_step_ms) &&
           rc->remote.online && rc->remote.input.valid &&
           (now_ms - rc->remote.input.received_ms <= FRICTION_REMOTE_TIMEOUT_MS);
}

static bool IsWheelOnlineNow(const Friction_Telemetry_s *ft, unsigned wheel,
                             bool ft_fresh, uint32_t now_ms)
{
    if (!BENCH_FRICTION_ACTIVE || ((BENCH_FRICTION_MASK & (1U << wheel)) == 0U) || !ft_fresh)
    {
        return false;
    }
    const Friction_Feedback_s *fb = &ft->status.feedback[wheel];
    return fb->valid && isfinite(fb->rpm) &&
           (now_ms - fb->last_rx_ms <= hw_friction_cfg.feedback_timeout_ms);
}

static const char *SourceCn(Friction_Command_Source_e source)
{
    switch (source)
    {
        case FRICTION_SOURCE_REMOTE: return "遥控器";
        case FRICTION_SOURCE_USB:    return "USB/蓝牙";
        case FRICTION_SOURCE_VOFA:   return "VOFA";
        case FRICTION_SOURCE_RTT:    return "RTT";
        default:                     return "未选择";
    }
}

static const char *FeederStateCn(const FeederBenchStatus_s *fb)
{
    if (fb->jog_active)
    {
        return fb->jog_reversing ? "点动反转" : "点动连发";
    }
    if (fb->prestage_active)
    {
        return "预上膛中";
    }
    switch (fb->feeder.state)
    {
        case FEEDER_DISABLED: return "未使能";
        case FEEDER_READY:    return "待命就绪";
        case FEEDER_ADVANCE:  return "拨弹中";
        case FEEDER_REVERSE:  return "反转清卡";
        case FEEDER_SETTLE:   return "回稳中";
        case FEEDER_FAULT:    return "故障锁定";
        default:              return "未知";
    }
}

static void AppendSummary(char *buf, size_t size, unsigned *count, const char *tag)
{
    ++(*count);
    size_t used = strlen(buf);
    const char *sep = used > 0U ? "、" : "";
    size_t sep_len = strlen(sep);
    size_t tag_len = strlen(tag);
    if (used + sep_len + tag_len + 1U <= size)
    {
        memcpy(buf + used, sep, sep_len);
        used += sep_len;
        memcpy(buf + used, tag, tag_len);
        used += tag_len;
        buf[used] = '\0';
    }
}

static const char *CanShortState(const BoardCanStatus_s *can)
{
    if (!can->readable)      return "不可读";
    if (!can->started)       return "未启";
    if (can->bus_off)        return "BUS_OFF";
    if (can->error_passive)  return "被动错";
    if (can->warning)        return "预警";
    return "正常";
}

static bool IsCanHardFault(const BoardCanStatus_s *can)
{
    return !can->readable || !can->started || can->bus_off || can->error_passive;
}

static bool IsCanWarn(const BoardCanStatus_s *can)
{
    return can->warning || can->tx_error_count > 0U || can->rx_error_count > 0U;
}

static bool IsGimbalPitchOnlineNow(const GimbalBenchStatus_s *gb, uint32_t now_ms)
{
    const DualRuntimeStatus_s *r = &gb->runtime;
    return gb->initialized && r->motor_seen[GIMBAL_PITCH] &&
           (now_ms - r->motor[GIMBAL_PITCH].received_ms <=
            r->configuration.drive[GIMBAL_PITCH].feedback_timeout_ms);
}

static bool IsGimbalYawOnlineNow(const GimbalBenchStatus_s *gb, uint32_t now_ms)
{
    const DualRuntimeStatus_s *r = &gb->runtime;
#if GIMBAL_BENCH_YAW_EXTERNAL_ONLY
    return gb->initialized && r->yaw_ht_seen &&
           (now_ms - r->yaw_ht_motor.received_ms <= 250U);
#else
    return gb->initialized && r->yaw_ht_seen &&
           (now_ms - r->yaw_ht_motor.received_ms <=
            r->configuration.yaw_ht_drive.feedback_timeout_ms);
#endif
}

static bool IsGimbalImuOkNow(const GimbalBenchStatus_s *gb, uint32_t now_ms)
{
    bool att_ok = gb->runtime.configuration.full_pitch_sweep_mode
                      ? (gb->imu.attitude.valid && gb->imu.attitude.state == ATTITUDE_TRACKING)
                      : gb->imu.valid_for_control;
    return gb->initialized && gb->imu.sensor_state == BMI088_SENSOR_READY &&
           gb->imu.sensor_fault == 0U && gb->imu.attitude.fault == 0U &&
           att_ok &&
           (now_ms - gb->imu.attitude.sample_ms <= gb->runtime.configuration.control.imu_timeout_ms);
}

static uint32_t Can1RejectTotal(const FeederBenchStatus_s *fb)
{
    return BENCH_FEEDER_ACTIVE ? fb->port_rejected : 0U;
}

static uint32_t Can1OverflowTotal(const FeederBenchStatus_s *fb)
{
    return BENCH_FEEDER_ACTIVE ? fb->port_overflow : 0U;
}

static uint32_t Can2RejectTotal(const GimbalBenchStatus_s *gb)
{
    return BENCH_FRICTION_GIMBAL_ACTIVE ? (gb->port.dm_rej + gb->port.ht_rej + gb->port.ho_rej) : 0U;
}

static uint32_t Can2OverflowTotal(const GimbalBenchStatus_s *gb)
{
    return BENCH_FRICTION_GIMBAL_ACTIVE ? (gb->port.dm_ovf + gb->port.ht_ovf + gb->port.ho_ovf) : 0U;
}

void HardwareHealthInit(void)
{
    HwLinkTrackerInit(&trk_remote);
    for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
    {
        HwLinkTrackerInit(&trk_wheel[i]);
    }
    HwLinkTrackerInit(&trk_feeder);
    HwLinkTrackerInit(&trk_pitch);
    HwLinkTrackerInit(&trk_yaw);
    HwLinkTrackerInit(&trk_imu);
    uart_err_baseline = 0U;
    uart_err_prev_report = 0U;
    uart_ovf_baseline = 0U;
    can1_rej_baseline = 0U;
    can1_ovf_baseline = 0U;
    can2_rej_baseline = 0U;
    can2_ovf_baseline = 0U;
    last_step_ms = 0U;
    have_step = false;
    if (BENCH_ENABLE_USB || BENCH_FRICTION_BT_ACTIVE)
    {
        (void)DiagnosticsSetStatusReport(HardwareHealthReport, FRICTION_DIAGNOSTICS_PERIOD_MS);
    }
}

void HardwareHealthStep(uint32_t now_ms)
{
    if (have_step && (now_ms - last_step_ms) < HW_HEALTH_STEP_PERIOD_MS)
    {
        return;
    }
    have_step = true;
    last_step_ms = now_ms;

    bool ft_fresh = false;
    if (BENCH_FRICTION_ACTIVE)
    {
        FrictionGetTelemetry(&step_ft);
        ft_fresh = step_ft.sample_id != 0U &&
                   (now_ms - step_ft.sample_ms <= hw_friction_cfg.max_step_ms);
    }
    if (BENCH_FRICTION_REMOTE_ACTIVE)
    {
        FrictionRemoteBenchGetStatus(&step_rc);
    }
    if (BENCH_FEEDER_ACTIVE)
    {
        FeederBenchGetStatus(&step_fb);
    }
    if (BENCH_FRICTION_GIMBAL_ACTIVE)
    {
        GimbalBenchGetStatus(&step_gb);
    }
    else if (BENCH_FRICTION_PITCH_ACTIVE)
    {
        PitchAimGetStatus(&step_pa);
    }

    bool rc_online = IsRemoteOnlineNow(&step_rc, now_ms);
    bool wheel_online[FRICTION_MOTOR_COUNT];
    for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
    {
        wheel_online[i] = IsWheelOnlineNow(&step_ft, i, ft_fresh, now_ms);
    }
    bool feeder_online = BENCH_FEEDER_ACTIVE && step_fb.initialized && step_fb.drive_available;
    bool pitch_online = BENCH_FRICTION_GIMBAL_ACTIVE
                            ? IsGimbalPitchOnlineNow(&step_gb, now_ms)
                            : (BENCH_FRICTION_PITCH_ACTIVE && step_pa.initialized && step_pa.drive_available);
    bool yaw_online = BENCH_FRICTION_GIMBAL_ACTIVE && IsGimbalYawOnlineNow(&step_gb, now_ms);
    bool imu_ok = BENCH_FRICTION_GIMBAL_ACTIVE && IsGimbalImuOkNow(&step_gb, now_ms);

    uint32_t lock = ControlPlatformEnter();
    if (BENCH_FRICTION_REMOTE_ACTIVE)
    {
        HwLinkTrackerStep(&trk_remote, rc_online, now_ms);
    }
    for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
    {
        if ((BENCH_FRICTION_MASK & (1U << i)) != 0U)
        {
            HwLinkTrackerStep(&trk_wheel[i], wheel_online[i], now_ms);
        }
    }
    if (BENCH_FEEDER_ACTIVE)
    {
        HwLinkTrackerStep(&trk_feeder, feeder_online, now_ms);
    }
    if (BENCH_FRICTION_GIMBAL_ACTIVE || BENCH_FRICTION_PITCH_ACTIVE)
    {
        HwLinkTrackerStep(&trk_pitch, pitch_online, now_ms);
    }
    if (BENCH_FRICTION_GIMBAL_ACTIVE)
    {
        if (!step_gb.runtime.yaw_external_owner && !step_gb.runtime.yaw_handover_priming)
        {
            HwLinkTrackerStep(&trk_yaw, yaw_online, now_ms);
        }
        HwLinkTrackerStep(&trk_imu, imu_ok, now_ms);
    }
    ControlPlatformExit(lock);
}

void HardwareHealthReport(TextConsole_s *console, uint32_t now_ms)
{
    memset(&rep_ft, 0, sizeof(rep_ft));
    memset(&rep_rc, 0, sizeof(rep_rc));
    memset(&rep_fb, 0, sizeof(rep_fb));
    memset(&rep_pa, 0, sizeof(rep_pa));
    memset(&rep_gb, 0, sizeof(rep_gb));
    memset(&rep_board, 0, sizeof(rep_board));

    if (BENCH_FRICTION_ACTIVE)        FrictionGetTelemetry(&rep_ft);
    if (BENCH_FRICTION_REMOTE_ACTIVE) FrictionRemoteBenchGetStatus(&rep_rc);
    if (BENCH_FEEDER_ACTIVE)          FeederBenchGetStatus(&rep_fb);
    if (BENCH_FRICTION_GIMBAL_ACTIVE) GimbalBenchGetStatus(&rep_gb);
    else if (BENCH_FRICTION_PITCH_ACTIVE) PitchAimGetStatus(&rep_pa);
    if (BENCH_ENABLE_BOARD_DIAGNOSTICS) BoardStatusRead(&rep_board);

    HwLinkTracker_s c_remote;
    HwLinkTracker_s c_wheel[FRICTION_MOTOR_COUNT];
    HwLinkTracker_s c_feeder;
    HwLinkTracker_s c_pitch;
    HwLinkTracker_s c_yaw;
    HwLinkTracker_s c_imu;
    uint32_t err_base;
    uint32_t err_prev;
    uint32_t ovf_base;
    uint32_t can1_rej_base;
    uint32_t can1_ovf_base;
    uint32_t rej_base;
    uint32_t can2_ovf_base;

    uint32_t lock = ControlPlatformEnter();
    c_remote = trk_remote;
    for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
    {
        c_wheel[i] = trk_wheel[i];
    }
    c_feeder = trk_feeder;
    c_pitch = trk_pitch;
    c_yaw = trk_yaw;
    c_imu = trk_imu;
    err_base = uart_err_baseline;
    err_prev = uart_err_prev_report;
    ovf_base = uart_ovf_baseline;
    can1_rej_base = can1_rej_baseline;
    can1_ovf_base = can1_ovf_baseline;
    rej_base = can2_rej_baseline;
    can2_ovf_base = can2_ovf_baseline;
    uart_err_prev_report = rep_rc.port.uart_errors;
    ControlPlatformExit(lock);

    now_ms = ControlPlatformNowMs();

    bool ft_fresh = BENCH_FRICTION_ACTIVE && rep_ft.sample_id != 0U &&
                    (now_ms - rep_ft.sample_ms <= hw_friction_cfg.max_step_ms);
    bool rc_online = IsRemoteOnlineNow(&rep_rc, now_ms);
    bool wheel_online[FRICTION_MOTOR_COUNT];
    for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
    {
        wheel_online[i] = IsWheelOnlineNow(&rep_ft, i, ft_fresh, now_ms);
    }
    bool feeder_online = BENCH_FEEDER_ACTIVE && rep_fb.initialized && rep_fb.drive_available;
    bool pitch_online = BENCH_FRICTION_GIMBAL_ACTIVE
                            ? IsGimbalPitchOnlineNow(&rep_gb, now_ms)
                            : (BENCH_FRICTION_PITCH_ACTIVE && rep_pa.initialized && rep_pa.drive_available);
    bool yaw_online = BENCH_FRICTION_GIMBAL_ACTIVE && IsGimbalYawOnlineNow(&rep_gb, now_ms);
    bool imu_ok = BENCH_FRICTION_GIMBAL_ACTIVE && IsGimbalImuOkNow(&rep_gb, now_ms);

    uint32_t uart_err_total = rep_rc.port.uart_errors - err_base;
    uint32_t uart_err_delta = rep_rc.port.uart_errors - err_prev;
    uint32_t uart_ovf_total = rep_rc.port.overflows - ovf_base;
    uint32_t can1_rej_delta = Can1RejectTotal(&rep_fb) - can1_rej_base;
    uint32_t can1_ovf_delta = Can1OverflowTotal(&rep_fb) - can1_ovf_base;
    uint32_t can2_rej_delta = Can2RejectTotal(&rep_gb) - rej_base;
    uint32_t can2_ovf_delta = Can2OverflowTotal(&rep_gb) - can2_ovf_base;

    unsigned err_count = 0U;
    unsigned warn_count = 0U;
    char err_summary[192] = "";
    char warn_summary[192] = "";

    if (BENCH_FRICTION_REMOTE_ACTIVE)
    {
        if (!rc_online)
        {
            AppendSummary(err_summary, sizeof(err_summary), &err_count,
                          c_remote.ever_online ? "遥控器断线" : "遥控器未连");
        }
        else if (c_remote.drop_count > 0U || uart_err_total > 0U || uart_ovf_total > 0U)
        {
            AppendSummary(warn_summary, sizeof(warn_summary), &warn_count, "遥控器闪断/干扰");
        }
    }

    static const char *const wheel_drop_tags[FRICTION_MOTOR_COUNT] = {"F1掉线", "F2掉线", "F3掉线"};
    static const char *const wheel_unconn_tags[FRICTION_MOTOR_COUNT] = {"F1未接", "F2未接", "F3未接"};
    static const char *const wheel_hot_tags[FRICTION_MOTOR_COUNT] = {"F1超温", "F2超温", "F3超温"};
    static const char *const wheel_past_tags[FRICTION_MOTOR_COUNT] = {"F1曾掉线", "F2曾掉线", "F3曾掉线"};
    static const char *const wheel_warm_tags[FRICTION_MOTOR_COUNT] = {"F1偏热", "F2偏热", "F3偏热"};

    for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
    {
        if ((BENCH_FRICTION_MASK & (1U << i)) == 0U)
        {
            continue;
        }
        uint8_t temp = rep_ft.status.feedback[i].temperature_c;
        if (!wheel_online[i])
        {
            AppendSummary(err_summary, sizeof(err_summary), &err_count,
                          c_wheel[i].ever_online ? wheel_drop_tags[i] : wheel_unconn_tags[i]);
        }
        else
        {
            if (temp >= hw_friction_cfg.max_temperature_c)
            {
                AppendSummary(err_summary, sizeof(err_summary), &err_count, wheel_hot_tags[i]);
            }
            else if (temp >= 60U)
            {
                AppendSummary(warn_summary, sizeof(warn_summary), &warn_count, wheel_warm_tags[i]);
            }
            if (c_wheel[i].drop_count > 0U)
            {
                AppendSummary(warn_summary, sizeof(warn_summary), &warn_count, wheel_past_tags[i]);
            }
        }
    }

    bool feeder_startup_latch = false;
    if (BENCH_FEEDER_ACTIVE)
    {
        feeder_startup_latch = feeder_online && rep_fb.drive_fault == 0U &&
                               rep_fb.feeder.fault == FEEDER_FEEDBACK && rep_fb.feeder.needs_off;
        if (!feeder_online)
        {
            AppendSummary(err_summary, sizeof(err_summary), &err_count,
                          c_feeder.ever_online ? "拨盘掉线" : "拨盘未接");
        }
        else if (!feeder_startup_latch && (rep_fb.drive_fault != 0U || rep_fb.feeder.fault != 0U))
        {
            AppendSummary(err_summary, sizeof(err_summary), &err_count, "拨盘故障");
        }
        else
        {
            if (c_feeder.drop_count > 0U)
            {
                AppendSummary(warn_summary, sizeof(warn_summary), &warn_count, "拨盘曾掉线");
            }
            if (rep_fb.jog_jam_latched)
            {
                AppendSummary(warn_summary, sizeof(warn_summary), &warn_count, "拨盘曾卡弹");
            }
        }
    }

    uint32_t pitch_real_fault = 0U;
    bool pitch_remote_only = false;
    bool gimbal_cfg_bad = false;
    bool gimbal_boot_fault = false;
    bool gimbal_wait_center = false;
    bool gimbal_latched_remote = false;
    bool gimbal_latched_fault = false;
    if (BENCH_FRICTION_GIMBAL_ACTIVE)
    {
        const DualRuntimeStatus_s *gr = &rep_gb.runtime;
        uint8_t p_temp = gr->motor[GIMBAL_PITCH].mos_temperature_c >=
                                 gr->motor[GIMBAL_PITCH].rotor_temperature_c
                             ? gr->motor[GIMBAL_PITCH].mos_temperature_c
                             : gr->motor[GIMBAL_PITCH].rotor_temperature_c;
        if (!pitch_online)
        {
            if (gr->drive_fault[GIMBAL_PITCH] != 0U &&
                gr->drive_fault[GIMBAL_PITCH] != DM_DRIVE_TIMEOUT)
            {
                AppendSummary(err_summary, sizeof(err_summary), &err_count, "Pitch驱动故障");
            }
            else
            {
                AppendSummary(err_summary, sizeof(err_summary), &err_count,
                              c_pitch.ever_online ? "Pitch掉线" : "Pitch未接");
            }
        }
        else if (gr->drive_fault[GIMBAL_PITCH] != 0U)
        {
            AppendSummary(err_summary, sizeof(err_summary), &err_count, "Pitch故障");
        }
        else if (p_temp >= 70U)
        {
            AppendSummary(err_summary, sizeof(err_summary), &err_count, "Pitch超温");
        }
        else
        {
            if (c_pitch.drop_count > 0U)
            {
                AppendSummary(warn_summary, sizeof(warn_summary), &warn_count, "Pitch曾掉线");
            }
            if (p_temp >= 60U)
            {
                AppendSummary(warn_summary, sizeof(warn_summary), &warn_count, "Pitch偏热");
            }
        }

        bool yaw_ext = gr->yaw_external_owner;
        bool yaw_priming = gr->yaw_handover_priming;
        bool yaw_ok_or_ext = yaw_online || yaw_ext || yaw_priming;

        if (yaw_ext)
        {
#if GIMBAL_BENCH_YAW_EXTERNAL_ONLY
            if (!yaw_online)
            {
                AppendSummary(err_summary, sizeof(err_summary), &err_count,
                              c_yaw.ever_online ? "Yaw掉线" : "Yaw未接");
            }
            else if (gr->yaw_ht_motor.fault_code != 0U)
            {
                AppendSummary(err_summary, sizeof(err_summary), &err_count, "Yaw故障");
            }
            else if (c_yaw.drop_count > 0U)
            {
                AppendSummary(warn_summary, sizeof(warn_summary), &warn_count, "Yaw曾掉线");
            }
#else
            AppendSummary(warn_summary, sizeof(warn_summary), &warn_count,
                          rep_gb.handover.state == CAN2_HANDOVER_IDLE ? "Yaw从板控" : "Yaw等交接");
#endif
        }
        else if (yaw_priming)
        {
            AppendSummary(warn_summary, sizeof(warn_summary), &warn_count, "Yaw接管中");
        }
        else if (!yaw_online)
        {
            if (gr->yaw_ht_fault != 0U && gr->yaw_ht_fault != HT_FAULT_TIMEOUT)
            {
                AppendSummary(err_summary, sizeof(err_summary), &err_count, "Yaw驱动故障");
            }
            else
            {
                AppendSummary(err_summary, sizeof(err_summary), &err_count,
                              c_yaw.ever_online ? "Yaw掉线" : "Yaw未接");
            }
        }
        else if (gr->yaw_ht_fault != 0U || gr->yaw_ht_motor.fault_code != 0U)
        {
            AppendSummary(err_summary, sizeof(err_summary), &err_count, "Yaw故障");
        }
        else if (c_yaw.drop_count > 0U)
        {
            AppendSummary(warn_summary, sizeof(warn_summary), &warn_count, "Yaw曾掉线");
        }

        if (!rep_gb.imu.port_ready || rep_gb.imu.sensor_fault != 0U ||
            rep_gb.imu.attitude.fault != 0U)
        {
            AppendSummary(err_summary, sizeof(err_summary), &err_count, "IMU故障");
        }
        else if (!imu_ok)
        {
            AppendSummary(warn_summary, sizeof(warn_summary), &warn_count,
                          rep_gb.imu.sensor_state != BMI088_SENSOR_READY ? "IMU初始化中" :
                          rep_gb.imu.attitude.state == ATTITUDE_CALIBRATING ? "IMU校准中" : "IMU暂不可用");
        }
        else if (c_imu.drop_count > 0U)
        {
            AppendSummary(warn_summary, sizeof(warn_summary), &warn_count, "IMU曾异常");
        }

        if (!rep_gb.initialized || !gr->configuration_valid || !gr->output_gate)
        {
            gimbal_cfg_bad = true;
            AppendSummary(err_summary, sizeof(err_summary), &err_count, "云台未就绪");
        }
        else if (!(gr->control.enabled_mask == GIMBAL_BOTH_AXES && gr->control.fault == 0U))
        {
            if (!gr->control.boot_armed_once)
            {
                uint32_t non_startup = gr->control.fault &
                                       ~(DUAL_FAULT_REMOTE | DUAL_FAULT_IMU | DUAL_FAULT_MOTOR);
                if (non_startup != 0U)
                {
                    gimbal_boot_fault = true;
                    AppendSummary(err_summary, sizeof(err_summary), &err_count, "云台保护");
                }
                else if (rc_online && pitch_online && yaw_ok_or_ext && imu_ok && !gr->remote.centered)
                {
                    gimbal_wait_center = true;
                    AppendSummary(warn_summary, sizeof(warn_summary), &warn_count, "云台待回中");
                }
            }
            else if (gr->control.fault == DUAL_FAULT_REMOTE && pitch_online && yaw_ok_or_ext && imu_ok)
            {
                gimbal_latched_remote = true;
                AppendSummary(err_summary, sizeof(err_summary), &err_count, "云台遥控保护锁存");
            }
            else
            {
                gimbal_latched_fault = true;
                AppendSummary(err_summary, sizeof(err_summary), &err_count, "云台故障锁存");
            }
        }
    }
    else if (BENCH_FRICTION_PITCH_ACTIVE)
    {
        pitch_real_fault = rep_pa.core_output.fault & ~(PITCH_AIM_FAULT_REMOTE | PITCH_AIM_FAULT_USB_OFF);
        pitch_remote_only = pitch_online && rep_pa.drive_fault == 0U &&
                            (rep_pa.core_output.fault & PITCH_AIM_FAULT_REMOTE) != 0U &&
                            pitch_real_fault == 0U;
        if (!pitch_online)
        {
            AppendSummary(err_summary, sizeof(err_summary), &err_count,
                          c_pitch.ever_online ? "Pitch掉线" : "Pitch未接");
        }
        else if (rep_pa.drive_fault != 0U || pitch_real_fault != 0U)
        {
            AppendSummary(err_summary, sizeof(err_summary), &err_count, "Pitch故障");
        }
        else if (c_pitch.drop_count > 0U)
        {
            AppendSummary(warn_summary, sizeof(warn_summary), &warn_count, "Pitch曾掉线");
        }
    }

    bool power_off_warn = false;
    if (BENCH_ENABLE_BOARD_DIAGNOSTICS)
    {
        if (IsCanHardFault(&rep_board.can[0]))
        {
            AppendSummary(err_summary, sizeof(err_summary), &err_count, "CAN1总线故障");
        }
        else if (IsCanWarn(&rep_board.can[0]))
        {
            AppendSummary(warn_summary, sizeof(warn_summary), &warn_count, "CAN1有错误");
        }
        if (IsCanHardFault(&rep_board.can[1]))
        {
            AppendSummary(err_summary, sizeof(err_summary), &err_count, "CAN2总线故障");
        }
        else if (IsCanWarn(&rep_board.can[1]))
        {
            AppendSummary(warn_summary, sizeof(warn_summary), &warn_count, "CAN2有错误");
        }
        if (can1_rej_delta > 0U || can1_ovf_delta > 0U)
        {
            AppendSummary(warn_summary, sizeof(warn_summary), &warn_count, "CAN1丢帧/溢出");
        }
        if (can2_rej_delta > 0U || can2_ovf_delta > 0U)
        {
            AppendSummary(warn_summary, sizeof(warn_summary), &warn_count, "CAN2丢帧/溢出");
        }
        if (!rep_board.power_24v_1_command || !rep_board.power_24v_2_command ||
            !rep_board.power_5v_command)
        {
            power_off_warn = true;
            AppendSummary(err_summary, sizeof(err_summary), &err_count, "板载电源输出关");
        }
    }

    if (err_count > 0U)
    {
        TextConsolePrint(console, "【!!! 发现异常 (%u项) !!!】%s", err_count, err_summary);
    }
    else if (warn_count > 0U)
    {
        TextConsolePrint(console, "【! 曾有闪断/警告 (%u项) !】%s", warn_count, warn_summary);
    }
    else
    {
        TextConsolePrint(console, "【总览】全部硬件正常 | 控制:%s (S1=%s S2=%s)",
                         SourceCn(rep_ft.command_source),
                         HwS1Name(rep_rc.remote.input.s1),
                         HwS2Name(rep_rc.remote.input.s2));
    }

    if (BENCH_FRICTION_REMOTE_ACTIVE)
    {
        if (rc_online && c_remote.drop_count == 0U && uart_err_total == 0U && uart_ovf_total == 0U)
        {
            TextConsolePrint(console, "[遥控]  正常  S1=%s S2=%s | UART5无错误",
                             HwS1Name(rep_rc.remote.input.s1), HwS2Name(rep_rc.remote.input.s2));
        }
        else if (rc_online)
        {
            TextConsolePrint(console,
                             "[遥控]  !抖动! 在线(S1=%s S2=%s) | 串口错%lu(+%lu) 溢出%lu 掉线%lu次(最长%lums) -> 查DR16排线/5V",
                             HwS1Name(rep_rc.remote.input.s1), HwS2Name(rep_rc.remote.input.s2),
                             (unsigned long)uart_err_total, (unsigned long)uart_err_delta,
                             (unsigned long)uart_ovf_total,
                             (unsigned long)c_remote.drop_count, (unsigned long)c_remote.max_outage_ms);
        }
        else if (c_remote.ever_online)
        {
            TextConsolePrint(console,
                             "[遥控]  !!断线!! 已断%lums | 串口错%lu(+%lu) 溢出%lu 掉线%lu次 -> 查DR16排线/供电/对频",
                             (unsigned long)HwLinkTrackerCurrentOutageMs(&c_remote, now_ms),
                             (unsigned long)uart_err_total, (unsigned long)uart_err_delta,
                             (unsigned long)uart_ovf_total,
                             (unsigned long)c_remote.drop_count);
        }
        else
        {
            TextConsolePrint(console,
                             "[遥控]  !!未连!! 未收到信号 | 串口错%lu 溢出%lu -> 确认遥控器已开机且DR16插在UART5",
                             (unsigned long)uart_err_total, (unsigned long)uart_ovf_total);
        }
    }

    for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
    {
        if ((BENCH_FRICTION_MASK & (1U << i)) == 0U)
        {
            TextConsolePrint(console, "[F%u]    已关闭", i + 1U);
            continue;
        }
        const Friction_Feedback_s *fb = &rep_ft.status.feedback[i];
        long rpm = isfinite(fb->rpm) ? RoundInt((double)fb->rpm) : 0L;
        if (wheel_online[i] && fb->temperature_c >= hw_friction_cfg.max_temperature_c)
        {
            TextConsolePrint(console,
                             "[F%u]    !!超温!! CAN%u/ID%u %ld RPM %u℃ -> 停机降温查阻力",
                             i + 1U, hw_motor_cfg[i].can_bus, hw_motor_cfg[i].id,
                             rpm, fb->temperature_c);
        }
        else if (wheel_online[i] && c_wheel[i].drop_count > 0U)
        {
            uint32_t ago_s = (now_ms - c_wheel[i].last_offline_ms) / 1000U;
            TextConsolePrint(console,
                             "[F%u]    !曾掉线! 在线 %ld RPM %u℃ | 掉线%lu次(%lus前,最长%lums) -> 查F%u供电/CAN插头",
                             i + 1U, rpm, fb->temperature_c,
                             (unsigned long)c_wheel[i].drop_count, (unsigned long)ago_s,
                             (unsigned long)c_wheel[i].max_outage_ms, i + 1U);
        }
        else if (wheel_online[i] && fb->temperature_c >= 60U)
        {
            TextConsolePrint(console,
                             "[F%u]    !偏热! CAN%u/ID%u %ld RPM %u℃ -> 注意负载与散热",
                             i + 1U, hw_motor_cfg[i].can_bus, hw_motor_cfg[i].id,
                             rpm, fb->temperature_c);
        }
        else if (wheel_online[i])
        {
            TextConsolePrint(console, "[F%u]    正常  CAN%u/ID%u  %ld RPM  %u℃",
                             i + 1U, hw_motor_cfg[i].can_bus, hw_motor_cfg[i].id,
                             rpm, fb->temperature_c);
        }
        else if (c_wheel[i].ever_online)
        {
            uint32_t age = fb->valid ? (now_ms - fb->last_rx_ms) : HwLinkTrackerCurrentOutageMs(&c_wheel[i], now_ms);
            TextConsolePrint(console,
                             "[F%u]    !!掉线!! %lums无反馈 | 掉线%lu次 -> 查F%u电调供电与CAN%u支线",
                             i + 1U, (unsigned long)age, (unsigned long)c_wheel[i].drop_count,
                             i + 1U, hw_motor_cfg[i].can_bus);
        }
        else
        {
            TextConsolePrint(console,
                             "[F%u]    !!未接!! 从未收到反馈 -> 查F%u电调上电与CAN%u ID%u",
                             i + 1U, i + 1U, hw_motor_cfg[i].can_bus, hw_motor_cfg[i].id);
        }
    }

    if (BENCH_FEEDER_ACTIVE)
    {
        long temp_c = isfinite(rep_fb.temperature_c) ? RoundInt((double)rep_fb.temperature_c) : 0L;
        if (feeder_startup_latch)
        {
            TextConsolePrint(console, "[拨盘]  待解锁  CAN1/ID0 在线(%ld℃) | 上电锁存,S1拨停止位即可解锁",
                             temp_c);
        }
        else if (feeder_online && rep_fb.drive_fault == 0U && rep_fb.feeder.fault == 0U)
        {
            if (c_feeder.drop_count == 0U && !rep_fb.jog_jam_latched)
            {
                TextConsolePrint(console, "[拨盘]  正常  CAN1/ID0  %s  %ld℃",
                                 FeederStateCn(&rep_fb), temp_c);
            }
            else
            {
                TextConsolePrint(console,
                                 "[拨盘]  !曾异常! 在线(%s %ld℃) | 掉线%lu次%s -> 查CAN1 ID0插头/拨盘阻力",
                                 FeederStateCn(&rep_fb), temp_c, (unsigned long)c_feeder.drop_count,
                                 rep_fb.jog_jam_latched ? "+曾卡弹" : "");
            }
        }
        else if (!feeder_online && !c_feeder.ever_online)
        {
            TextConsolePrint(console, "[拨盘]  !!未接!! 从未收到反馈 -> 查CAN1 ID0上电与CAN线");
        }
        else if (!feeder_online)
        {
            TextConsolePrint(console,
                             "[拨盘]  !!掉线!! %lums无反馈 | 掉线%lu次 -> 查CAN1 ID0供电与CAN线",
                             (unsigned long)HwLinkTrackerCurrentOutageMs(&c_feeder, now_ms),
                             (unsigned long)c_feeder.drop_count);
        }
        else
        {
            char ff[48];
            char df[48];
            HwFormatFeederFault(rep_fb.feeder.fault, ff, sizeof(ff));
            HwFormatDmDriveFault(rep_fb.drive_fault, df, sizeof(df));
            TextConsolePrint(console, "[拨盘]  !!故障!! %s | 驱动:%s (%ld℃) -> 查拨盘卡弹/CAN1",
                             ff, df, temp_c);
        }
    }

    if (BENCH_FRICTION_GIMBAL_ACTIVE)
    {
        const DualRuntimeStatus_s *gr = &rep_gb.runtime;
        long p_deg10 = isfinite(gr->mechanical_rad[GIMBAL_PITCH])
                           ? RoundInt((double)gr->mechanical_rad[GIMBAL_PITCH] * 572.957795)
                           : 0L;
        char p_deg[24];
        HwFormatDeciDeg(p_deg10, p_deg, sizeof(p_deg));
        uint8_t p_temp = gr->motor[GIMBAL_PITCH].mos_temperature_c >=
                                 gr->motor[GIMBAL_PITCH].rotor_temperature_c
                             ? gr->motor[GIMBAL_PITCH].mos_temperature_c
                             : gr->motor[GIMBAL_PITCH].rotor_temperature_c;
        if (!pitch_online)
        {
            if (gr->drive_fault[GIMBAL_PITCH] != 0U &&
                gr->drive_fault[GIMBAL_PITCH] != DM_DRIVE_TIMEOUT)
            {
                char df[48];
                HwFormatDmDriveFault(gr->drive_fault[GIMBAL_PITCH], df, sizeof(df));
                TextConsolePrint(console,
                                 "[Pitch] !!故障!! CAN2/0x04 驱动:%s -> 查CAN2 0x04供电/MIT模式/CAN线", df);
            }
            else if (c_pitch.ever_online)
            {
                TextConsolePrint(console,
                                 "[Pitch] !!掉线!! %lums无反馈 | 掉线%lu次 -> 查CAN2 0x04供电与CAN线",
                                 (unsigned long)HwLinkTrackerCurrentOutageMs(&c_pitch, now_ms),
                                 (unsigned long)c_pitch.drop_count);
            }
            else
            {
                TextConsolePrint(console,
                                 "[Pitch] !!未接!! 从未收到反馈 -> 查CAN2 0x04供电与CAN线");
            }
        }
        else if (gr->drive_fault[GIMBAL_PITCH] != 0U)
        {
            char df[48];
            HwFormatDmDriveFault(gr->drive_fault[GIMBAL_PITCH], df, sizeof(df));
            TextConsolePrint(console,
                             "[Pitch] !!故障!! 驱动:%s (%u℃) -> 查CAN2 0x04供电/MIT模式/CAN线",
                             df, p_temp);
        }
        else if (p_temp >= 70U)
        {
            TextConsolePrint(console,
                             "[Pitch] !!超温!! CAN2/0x04 %s %u℃ -> 停机降温查机械阻力",
                             p_deg, p_temp);
        }
        else if (c_pitch.drop_count > 0U)
        {
            TextConsolePrint(console,
                             "[Pitch] !曾掉线! 在线(%s %u℃) | 掉线%lu次(最长%lums) -> 查CAN2 0x04插头/供电",
                             p_deg, p_temp,
                             (unsigned long)c_pitch.drop_count,
                             (unsigned long)c_pitch.max_outage_ms);
        }
        else if (p_temp >= 60U)
        {
            TextConsolePrint(console,
                             "[Pitch] !偏热! CAN2/0x04 %s %u℃ -> 注意负载与散热",
                             p_deg, p_temp);
        }
        else
        {
            TextConsolePrint(console, "[Pitch] 正常  CAN2/0x04  %s(%s)  %u℃",
                             ((gr->control.enabled_mask >> GIMBAL_PITCH) & 1U) ? "闭环" : "待机",
                             p_deg, p_temp);
        }

        long y_mech10 = isfinite(gr->mechanical_rad[GIMBAL_YAW])
                            ? RoundInt((double)gr->mechanical_rad[GIMBAL_YAW] * 572.957795)
                            : 0L;
        char y_deg[24];
        char y_mode[24];
        HwFormatDeciDeg(y_mech10, y_deg, sizeof(y_deg));
        HwFormatHtMode(gr->yaw_ht_motor.mode, y_mode, sizeof(y_mode));
        if (gr->yaw_external_owner)
        {
#if GIMBAL_BENCH_YAW_EXTERNAL_ONLY
            if (!yaw_online && !c_yaw.ever_online)
            {
                TextConsolePrint(console,
                                 "[Yaw]   !!未接!! 从未收到反馈 | 仅监测不控制 -> 查CAN2 HT1(id=1)供电与CAN线");
            }
            else if (!yaw_online)
            {
                TextConsolePrint(console,
                                 "[Yaw]   !!掉线!! %lums无反馈 | 仅监测不控制 | 掉线%lu次 -> 查CAN2 HT1供电与CAN线",
                                 (unsigned long)HwLinkTrackerCurrentOutageMs(&c_yaw, now_ms),
                                 (unsigned long)c_yaw.drop_count);
            }
            else if (gr->yaw_ht_motor.fault_code != 0U)
            {
                char me[32];
                HwFormatHtMotorError(gr->yaw_ht_motor.fault_code, me, sizeof(me));
                TextConsolePrint(console,
                                 "[Yaw]   !!故障!! 仅监测不控制 | 电机:%s(%s) -> 查CAN2 HT1供电/1M总线",
                                 me, y_mode);
            }
            else if (c_yaw.drop_count > 0U)
            {
                TextConsolePrint(console,
                                 "[Yaw]   !曾掉线! 仅监测不控制(%s %s) | 掉线%lu次(最长%lums) -> 查CAN2 HT1插头/供电",
                                 y_deg, y_mode,
                                 (unsigned long)c_yaw.drop_count,
                                 (unsigned long)c_yaw.max_outage_ms);
            }
            else
            {
                TextConsolePrint(console,
                                 "[Yaw]   正常  CAN2/HT1  仅监测不控制(%s %s)",
                                 y_deg, y_mode);
            }
#else
            if (rep_gb.handover.state == CAN2_HANDOVER_IDLE)
            {
                TextConsolePrint(console,
                                 "[Yaw]   从板控  等待拨轮向上接管Yaw (未发0x303; 单板可发 handover bypass)");
            }
            else
            {
                TextConsolePrint(console,
                                 "[Yaw]   等交接  从板控制中 | 已发0x303(%lu次) 等0x403 (单板可发 handover bypass)",
                                 (unsigned long)rep_gb.handover.tx_303_count);
            }
#endif
        }
        else if (gr->yaw_handover_priming)
        {
            TextConsolePrint(console,
                             "[Yaw]   接管中  已收0x403, 正在切入0x1C控制 (stage=%u)",
                             (unsigned)gr->yaw_ht_state);
        }
        else if (!yaw_online)
        {
            if (gr->yaw_ht_fault != 0U && gr->yaw_ht_fault != HT_FAULT_TIMEOUT)
            {
                char hf[64];
                HwFormatHtDriveFault(gr->yaw_ht_fault, hf, sizeof(hf));
                TextConsolePrint(console,
                                 "[Yaw]   !!故障!! CAN2/HT1 驱动:%s -> 查CAN2 HT1(id=1)型号/1M波特率/CAN线",
                                 hf);
            }
            else if (c_yaw.ever_online)
            {
                TextConsolePrint(console,
                                 "[Yaw]   !!掉线!! %lums无反馈 | 掉线%lu次 -> 查CAN2 HT1供电与CAN线",
                                 (unsigned long)HwLinkTrackerCurrentOutageMs(&c_yaw, now_ms),
                                 (unsigned long)c_yaw.drop_count);
            }
            else
            {
                TextConsolePrint(console,
                                 "[Yaw]   !!未接!! 从未收到反馈 -> 查CAN2 HT1(id=1)供电与CAN线");
            }
        }
        else if (gr->yaw_ht_fault != 0U || gr->yaw_ht_motor.fault_code != 0U)
        {
            char hf[64];
            char me[32];
            HwFormatHtDriveFault(gr->yaw_ht_fault, hf, sizeof(hf));
            HwFormatHtMotorError(gr->yaw_ht_motor.fault_code, me, sizeof(me));
            TextConsolePrint(console,
                             "[Yaw]   !!故障!! 驱动:%s | 电机:%s(%s) -> 查CAN2 HT1供电/1M总线/限流",
                             hf, me, y_mode);
        }
        else if (c_yaw.drop_count > 0U)
        {
            TextConsolePrint(console,
                             "[Yaw]   !曾掉线! 在线(%s %s) | 掉线%lu次(最长%lums) -> 查CAN2 HT1插头/供电",
                             y_deg, y_mode,
                             (unsigned long)c_yaw.drop_count,
                             (unsigned long)c_yaw.max_outage_ms);
        }
        else
        {
            TextConsolePrint(console, "[Yaw]   正常  CAN2/HT1   %s(%s %s)",
                             ((gr->control.enabled_mask >> GIMBAL_YAW) & 1U) ? "闭环" : "待机",
                             y_deg, y_mode);
        }

        if (!rep_gb.imu.port_ready || rep_gb.imu.sensor_fault != 0U ||
            rep_gb.imu.attitude.fault != 0U)
        {
            char imf[80];
            HwFormatImuFault(rep_gb.imu.sensor_fault, rep_gb.imu.attitude.fault, imf, sizeof(imf));
            TextConsolePrint(console,
                             "[IMU]   !!故障!! %s -> 查SPI2/BMI088焊接与供电",
                             !rep_gb.imu.port_ready ? "SPI2端口初始化失败" : imf);
        }
        else if (rep_gb.imu.sensor_state != BMI088_SENSOR_READY)
        {
            TextConsolePrint(console, "[IMU]   初始化中 SPI2/BMI088 (state=%u)",
                             (unsigned)rep_gb.imu.sensor_state);
        }
        else if (rep_gb.imu.attitude.state == ATTITUDE_CALIBRATING)
        {
            TextConsolePrint(console, "[IMU]   校准中 cal=%u/%u (请静置云台)",
                             (unsigned)rep_gb.imu.attitude.calibration_count,
                             (unsigned)GIMBAL_IMU_CALIBRATION_SAMPLES);
        }
        else if (!imu_ok)
        {
            const char *why = !rep_gb.imu.attitude.valid ? "姿态无效" :
                              !rep_gb.imu.attitude.heading_valid ? "俯仰近±90°奇异" :
                              !rep_gb.imu.valid_for_control ? "数据未就绪" : "采样超时";
            TextConsolePrint(console, "[IMU]   !暂不可用! %s -> 查SPI2采样周期与安装方向", why);
        }
        else
        {
            char rs[24], ps[24], ys[24];
            HwFormatDeciDeg(RoundInt((double)rep_gb.imu.attitude.roll_rad * 572.957795), rs, sizeof(rs));
            HwFormatDeciDeg(RoundInt((double)rep_gb.imu.attitude.pitch_rad * 572.957795), ps, sizeof(ps));
            HwFormatDeciDeg(RoundInt((double)rep_gb.imu.attitude.yaw_unwrapped_rad * 572.957795), ys, sizeof(ys));
            if (c_imu.drop_count > 0U)
            {
                TextConsolePrint(console,
                                 "[IMU]   !曾异常! R=%s P=%s Y=%s | 异常%lu次(最长%lums) -> 查SPI2/BMI088",
                                 rs, ps, ys,
                                 (unsigned long)c_imu.drop_count,
                                 (unsigned long)c_imu.max_outage_ms);
            }
            else
            {
                TextConsolePrint(console, "[IMU]   正常  BMI088 R=%s P=%s Y=%s", rs, ps, ys);
            }
        }

        if (gimbal_cfg_bad)
        {
            TextConsolePrint(console,
                             "[云台]  !!未就绪!! 配置/输出开关关闭(cfg=%u gate=%u port=%u)",
                             (unsigned)gr->configuration_valid,
                             (unsigned)gr->output_gate,
                             (unsigned)rep_gb.port_ready);
        }
        else if (gr->control.enabled_mask == GIMBAL_BOTH_AXES && gr->control.fault == 0U)
        {
            if (gr->yaw_external_owner)
            {
#if GIMBAL_BENCH_YAW_EXTERNAL_ONLY
                TextConsolePrint(console, "[云台]  正常  Pitch闭环运行(Yaw由他板控制)");
#else
                TextConsolePrint(console, "[云台]  正常  Pitch闭环运行(Yaw等从板交接)");
#endif
            }
            else if (gr->yaw_handover_priming)
            {
                TextConsolePrint(console, "[云台]  正常  Pitch闭环运行(Yaw接管中)");
            }
            else
            {
                TextConsolePrint(console, "[云台]  正常  %s",
                                 gr->motor_running_mask == GIMBAL_BOTH_AXES
                                     ? "双轴闭环运行"
                                     : "双轴启动中(等电机入环)");
            }
        }
        else if (gimbal_boot_fault)
        {
            char gf[80];
            HwFormatDualGimbalFault(gr->control.fault, gf, sizeof(gf));
            TextConsolePrint(console,
                             "[云台]  !!保护停机!! %s -> 排除后右摇杆回中自动解锁", gf);
        }
        else if (gimbal_latched_remote)
        {
            TextConsolePrint(console,
                             "[云台]  !!锁存停机!! 遥控断连保护(非电机坏) -> 遥控正常后发 gimbal clear 或重启");
        }
        else if (gimbal_latched_fault)
        {
            char gf[80];
            HwFormatDualGimbalFault(gr->control.fault, gf, sizeof(gf));
            TextConsolePrint(console,
                             "[云台]  !!故障锁存!! 原因:%s -> 排障后发 gimbal clear 或重启", gf);
        }
        else
        {
            const char *wait_why = !imu_ok ? "等IMU校准完" :
                                   !rc_online ? "等遥控器上线" :
                                   (!pitch_online || (!yaw_online && !gr->yaw_external_owner && !gr->yaw_handover_priming)) ? "等云台电机上线" :
                                   gimbal_wait_center ? "请将右摇杆回中" :
                                   "右摇杆居中0.3秒自动解锁";
            TextConsolePrint(console, "[云台]  待机  开机等待(%s)", wait_why);
        }
    }
    else if (BENCH_FRICTION_PITCH_ACTIVE)
    {
        long deg10 = isfinite(rep_pa.joint_rad)
                         ? RoundInt((double)rep_pa.joint_rad * 572.957795)
                         : 0L;
        const char *sign = deg10 < 0L ? "-" : "";
        long abs_deg10 = deg10 < 0L ? -deg10 : deg10;
        if (pitch_remote_only)
        {
            TextConsolePrint(console,
                             "[Pitch] 受牵连停机  CAN2/ID4 电机在线(%u℃) | 原因:遥控断连保护(非电机坏)",
                             rep_pa.temp_mos_c);
        }
        else if (pitch_online && rep_pa.drive_fault == 0U && pitch_real_fault == 0U)
        {
            if (c_pitch.drop_count == 0U)
            {
                TextConsolePrint(console, "[Pitch] 正常  CAN2/ID4  %s(%s%ld.%ld°)  %u℃",
                                 rep_pa.core_output.enable ? "使能保持" : "待机",
                                 sign, abs_deg10 / 10L, abs_deg10 % 10L, rep_pa.temp_mos_c);
            }
            else
            {
                TextConsolePrint(console,
                                 "[Pitch] !曾掉线! 在线(%s%ld.%ld° %u℃) | 掉线%lu次(最长%lums) -> 查CAN2 ID4插头",
                                 sign, abs_deg10 / 10L, abs_deg10 % 10L, rep_pa.temp_mos_c,
                                 (unsigned long)c_pitch.drop_count, (unsigned long)c_pitch.max_outage_ms);
            }
        }
        else if (!pitch_online && !c_pitch.ever_online)
        {
            TextConsolePrint(console, "[Pitch] !!未接!! 从未收到反馈 -> 查CAN2 ID4(0x04)电机上电与CAN线");
        }
        else if (!pitch_online)
        {
            TextConsolePrint(console,
                             "[Pitch] !!掉线!! %lums无反馈 | 掉线%lu次 -> 查CAN2 ID4供电与CAN线",
                             (unsigned long)HwLinkTrackerCurrentOutageMs(&c_pitch, now_ms),
                             (unsigned long)c_pitch.drop_count);
        }
        else
        {
            char pf[48];
            char df[48];
            HwFormatPitchFault(rep_pa.core_output.fault, pf, sizeof(pf));
            HwFormatDmDriveFault(rep_pa.drive_fault, df, sizeof(df));
            TextConsolePrint(console, "[Pitch] !!故障!! %s | 驱动:%s (%u℃) -> 查Pitch限位/供电/CAN2",
                             pf, df, rep_pa.temp_mos_c);
        }
    }

    if (BENCH_ENABLE_BOARD_DIAGNOSTICS)
    {
        const BoardCanStatus_s *c1 = &rep_board.can[0];
        const BoardCanStatus_s *c2 = &rep_board.can[1];
        bool can1_drop = can1_rej_delta > 0U || can1_ovf_delta > 0U;
        bool can2_drop = can2_rej_delta > 0U || can2_ovf_delta > 0U;
        bool bus_ok = !IsCanHardFault(c1) && !IsCanWarn(c1) && !can1_drop &&
                      !IsCanHardFault(c2) && !IsCanWarn(c2) && !can2_drop;
        if (bus_ok)
        {
            TextConsolePrint(console, "[总线]  正常  CAN1/CAN2无错误");
        }
        else
        {
            TextConsolePrint(console,
                             "[总线]  !!异常!! CAN1:%s(T%lu/R%lu 拒%lu 溢%lu) CAN2:%s(T%lu/R%lu 拒%lu 溢%lu) -> 查CAN线/终端",
                             CanShortState(c1), (unsigned long)c1->tx_error_count, (unsigned long)c1->rx_error_count,
                             (unsigned long)can1_rej_delta, (unsigned long)can1_ovf_delta,
                             CanShortState(c2), (unsigned long)c2->tx_error_count, (unsigned long)c2->rx_error_count,
                             (unsigned long)can2_rej_delta, (unsigned long)can2_ovf_delta);
        }
        if (power_off_warn)
        {
            TextConsolePrint(console,
                             "[电源]  !!关闭!! GPIO供电命令 24V1=%u 24V2=%u 5V=%u (仅引脚状态)",
                             (unsigned)rep_board.power_24v_1_command,
                             (unsigned)rep_board.power_24v_2_command,
                             (unsigned)rep_board.power_5v_command);
        }
    }

    if (rep_ft.status.fault != 0U || rep_ft.status.active_fault != 0U ||
        rep_ft.status.rearm_required || rep_rc.remote.needs_off)
    {
        char ff[48];
        if (rep_ft.status.fault != 0U)
        {
            HwFormatFrictionFault(rep_ft.status.fault, ff, sizeof(ff));
        }
        else
        {
            (void)snprintf(ff, sizeof(ff), "%s", "等待解锁");
        }
        TextConsolePrint(console, "[解锁]  摩擦轮%s；S1和S2均拨到最下(停止位)保持一下即可解锁", ff);
    }

    if (err_count > 0U || warn_count > 0U)
    {
        TextConsolePrint(console, "[提示]  插紧线后发 hw reset 清计数再测; 发 hw 随时重检; status detail 看详细参数");
    }
}

bool HardwareHealthConsoleCommand(TextConsole_s *console, const char *line, uint32_t now_ms)
{
    if (strcmp(line, "hw") == 0 || strcmp(line, "check") == 0)
    {
        if (TextConsolePending(console) != 0U)
        {
            TextConsolePrint(console, "[BUSY] 上一份报告发送中，请稍后再试");
            return true;
        }
        uint32_t dropped_before = console->dropped_lines;
        TextConsolePrint(console, "%s", "");
        TextConsolePrint(console, "-------- 硬件体检 --------");
        HardwareHealthReport(console, now_ms);
        if (console->dropped_lines != dropped_before)
        {
            TextConsolePrint(console, "报告不完整，请稍后再试");
        }
        TextConsolePrint(console, "--------------------------");
        return true;
    }
    if (strcmp(line, "hw reset") == 0)
    {
        memset(&rep_rc, 0, sizeof(rep_rc));
        memset(&rep_fb, 0, sizeof(rep_fb));
        memset(&rep_gb, 0, sizeof(rep_gb));
        if (BENCH_FRICTION_REMOTE_ACTIVE)
        {
            FrictionRemoteBenchGetStatus(&rep_rc);
        }
        if (BENCH_FEEDER_ACTIVE)
        {
            FeederBenchGetStatus(&rep_fb);
        }
        if (BENCH_FRICTION_GIMBAL_ACTIVE)
        {
            GimbalBenchGetStatus(&rep_gb);
        }
        uint32_t c1_rej_now = Can1RejectTotal(&rep_fb);
        uint32_t c1_ovf_now = Can1OverflowTotal(&rep_fb);
        uint32_t rej_now = Can2RejectTotal(&rep_gb);
        uint32_t ovf_now = Can2OverflowTotal(&rep_gb);
        now_ms = ControlPlatformNowMs();
        uint32_t lock = ControlPlatformEnter();
        HwLinkTrackerResetHistory(&trk_remote, now_ms);
        for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
        {
            HwLinkTrackerResetHistory(&trk_wheel[i], now_ms);
        }
        HwLinkTrackerResetHistory(&trk_feeder, now_ms);
        HwLinkTrackerResetHistory(&trk_pitch, now_ms);
        HwLinkTrackerResetHistory(&trk_yaw, now_ms);
        HwLinkTrackerResetHistory(&trk_imu, now_ms);
        uart_err_baseline = rep_rc.port.uart_errors;
        uart_err_prev_report = rep_rc.port.uart_errors;
        uart_ovf_baseline = rep_rc.port.overflows;
        can1_rej_baseline = c1_rej_now;
        can1_ovf_baseline = c1_ovf_now;
        can2_rej_baseline = rej_now;
        can2_ovf_baseline = ovf_now;
        ControlPlatformExit(lock);
        TextConsolePrint(console, "[OK] 已清空历史掉线、串口与CAN1/CAN2丢帧计数（不影响电机安全锁）");
        return true;
    }
    return false;
}
