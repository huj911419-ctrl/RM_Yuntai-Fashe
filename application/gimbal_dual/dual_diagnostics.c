/** @file dual_diagnostics.c
 * @brief Read-only USB troubleshooting for the independent dual gimbal. */
#include "dual_diagnostics.h"
#include "lqr_replay.h"
#include "record_diagnostics.h"
#include "gimbal.h"
#include "gimbal_imu.h"
#include "gimbal_imu_config.h"
#include "dual_gimbal_port.h"
#include "diagnostics.h"
#include "board_status.h"
#include "bench_features.h"
#include "gimbal_parameters.h"
#include "bt_console_port.h"
#include <stdio.h>
#include <string.h>

/* One diagnostic task owns this view. Large snapshots stay off its 4 KiB stack.
 * Control/IMU/port snapshots are individually coherent, not simultaneous samples. */
static DualRuntimeStatus_s state;
static GimbalImuStatus_s imu;
static DualPortStats_s port;

static const char *Profile(void)
{
    return "gimbal_dual";
}

static void Snapshot(void)
{
    GimbalGetStatus(&state);
    GimbalImuGetStatus(&imu);
    DualPortGetStats(&port);
}

static long Milli(double value)
{
    return (long)TextConsoleScaled(value, 1000.0);
}

static const char *Fresh(bool seen, bool valid, uint32_t stamp, uint32_t timeout, uint32_t now)
{
    return !seen ? "NO_DATA" : now - stamp > timeout ? "STALE" : valid ? "FRESH" : "INVALID";
}

static bool TaskFresh(uint32_t now)
{
    return state.cycles != 0U && now - state.control.sample_ms <= state.configuration.control.max_step_ms;
}

static const char *MotorState(unsigned axis, uint32_t now)
{
    if (!(axis == GIMBAL_YAW ? BENCH_ENABLE_YAW : BENCH_ENABLE_PITCH))
    {
        return "DISABLED";
    }
    if (!state.motor_configured[axis])
    {
        return "UNCONFIGURED";
    }
    return Fresh(state.motor_seen[axis], state.drive_fault[axis] == 0U,
        state.motor[axis].received_ms, state.configuration.drive[axis].feedback_timeout_ms, now);
}

static const char *RemoteState(uint32_t now)
{
    return !BENCH_ENABLE_REMOTE ? "DISABLED" : Fresh(state.dbus.valid || state.dbus.sequence != 0U,
        state.remote.valid, state.remote.received_ms, state.configuration.control.remote_timeout_ms, now);
}

static const char *HostTrackState(uint32_t now)
{
    if (!BENCH_ENABLE_HOST_TRACK)
        return "DISABLED";
    if (!port.host_track_bound)
        return "UNBOUND";
    if (!state.host_track_session)
        return "WAIT_OFF";
    return Fresh(state.host_target.valid || state.host_target.valid_for_ms != 0U,
        state.host_target.valid, state.host_target.received_ms, state.host_target.valid_for_ms, now);
}

static const char *Mode(void)
{
    switch (state.remote.mode)
    {
        case DUAL_GIMBAL_OFF: return "OFF";
        case DUAL_GIMBAL_MANUAL: return "MANUAL";
        case DUAL_GIMBAL_AUTO: return "AUTO";
        default: return "INVALID";
    }
}

static const char *DriveStage(DmMitDriveState_e stage)
{
    const char *names[] = {"UNCONFIGURED", "STOPPING", "CHECK_MODE", "READY", "PRIMED", "STARTING", "RUNNING", "FAULT"};
    return (unsigned)stage < sizeof(names) / sizeof(*names) ? names[stage] : "INVALID";
}

static const char *SensorStage(Bmi088State_e stage)
{
    const char *names[] = {"BOOT", "RESET_WAIT", "PROBE", "CONFIG_WRITE", "CONFIG_VERIFY", "READY", "FAULT"};
    return (unsigned)stage < sizeof(names) / sizeof(*names) ? names[stage] : "INVALID";
}

static void Summary(TextConsole_s *out, uint32_t now)
{
    TextConsolePrint(out, "[scope] GIMBAL_ONLY profile=%s friction=SEPARATE_FIRMWARE readonly=1", Profile());
    TextConsolePrint(out, "[dual] t=%lu task=%s cycles=%lu sample_age_ms=%lu config=%s gate=%u port_tx=%u",
        (unsigned long)now, TaskFresh(now) ? "FRESH" : state.cycles ? "STALE" : "NO_SAMPLE",
        (unsigned long)state.cycles, (unsigned long)(now - state.control.sample_ms),
        state.configuration_valid ? "VALID" : "UNCOMMISSIONED", state.output_gate, port.output_allowed);
    TextConsolePrint(out, "[authority] mode=%s last_enable_mask=%u reported_on_mask=%u needs_off=%u fault=0x%lx",
        Mode(), state.control.enabled_mask, state.motor_on_mask, state.control.needs_off, (unsigned long)state.control.fault);
    TextConsolePrint(out, "[health] remote=%s yaw=%s pitch=%s host_track=%s imu_control=%u imu_ref=%lu",
        RemoteState(now), MotorState(0U, now), MotorState(1U, now), HostTrackState(now),
        imu.valid_for_control, (unsigned long)imu.reference_id);
    TextConsolePrint(out, "[modules] yaw=%s pitch=%s remote=%s host_track=%s imu=%s attitude=%s",
        BENCH_ENABLE_YAW ? "ENABLED" : "DISABLED", BENCH_ENABLE_PITCH ? "ENABLED" : "DISABLED",
        BENCH_ENABLE_REMOTE ? "ENABLED" : "DISABLED", BENCH_ENABLE_HOST_TRACK ? "ENABLED" : "DISABLED",
        BENCH_ENABLE_IMU ? "ENABLED" : "DISABLED", BENCH_ATTITUDE_ACTIVE ? "ENABLED" : "DISABLED");
    TextConsolePrint(out, "[hint] 输入 check 查阻止原因；rc/imu/can/motors/host_track/faults/timing 分项查看；events 查历史。");
    if (!TaskFresh(now))
    {
        TextConsolePrint(out, "[hint] 控制快照无数据或已过期；上次授权/ON位不代表当前运行状态，先查 timing。");
    }
}

static void Check(TextConsole_s *out, uint32_t now)
{
    Summary(out, now);
    if (!state.configuration_valid)
    {
        TextConsolePrint(out, "[block CONFIG] 配置未通过；核对ID、协议缩放、方向/传动、力矩、限位和控制增益。");
    }
    if (!state.configuration.output_enabled)
    {
        TextConsolePrint(out, "[block OUTPUT_PERMISSION] 硬件输出许可关闭；需要完成实物标定，不能用查询开启。");
    }
    if (!imu.mounting_confirmed || !state.configuration.installation_confirmed)
    {
        TextConsolePrint(out, "[block IMU_MOUNT] IMU安装/轴向未确认；须核对是否随Pitch俯仰。");
    }
    if (!imu.valid_for_control)
    {
        TextConsolePrint(out, "[block IMU] 姿态尚不能用于控制；imu 查看采集、静止校准、安装确认及过期原因。");
    }
    if (strcmp(RemoteState(now), "FRESH") != 0 || !state.remote.centered)
    {
        TextConsolePrint(out, "[block REMOTE] 遥控无新鲜授权或未回中；rc 查看UART字节、有效帧、通道和拨杆。");
    }
    if (state.control.needs_off || state.control.fault != 0U)
    {
        TextConsolePrint(out, "[block REARM] 排除 faults 原因后须明确回中OFF，再选活动档；恢复数据不会自动使能。");
    }
    if (BENCH_ENABLE_HOST_TRACK)
        TextConsolePrint(out, "[host_track_scope] S2中档选择上位机跟踪；先确认姿态有效，再回中OFF并发送新目标。");
    else
        TextConsolePrint(out, "[host_track_scope] 手动模式；S2中档会停用控制，须再次回中OFF。");
    TextConsolePrint(out, "[check_note] 本查询是软件排查，不是硬件自检验收；不会探测ID、发电机帧或清故障。");
}

static void Remote(TextConsole_s *out, uint32_t now)
{
    const DbusInput_s *d = &state.dbus;
    TextConsolePrint(out, "[rc] %s UART5 rx_B=%lu consumed_B=%lu sequence=%lu age_ms=%lu timeout_ms=%lu",
        RemoteState(now), (unsigned long)port.remote_bytes, (unsigned long)state.remote_bytes,
        (unsigned long)d->sequence, (unsigned long)(now - d->received_ms),
        (unsigned long)state.configuration.control.remote_timeout_ms);
    TextConsolePrint(out, "[rc_raw] ch_milli=%ld,%ld,%ld,%ld s1=%u s2=%u decoder_valid=%u",
        Milli(d->channel[0]), Milli(d->channel[1]), Milli(d->channel[2]), Milli(d->channel[3]), d->s1, d->s2, d->valid);
    TextConsolePrint(out, "[rc_request] mode=%s axes=%u centered=%u stop=%u yaw_mrad_s=%ld pitch_mrad_s=%ld",
        Mode(), state.remote.axes, state.remote.centered, state.remote.stop_requested,
        Milli(state.remote.rate_rad_s[0]), Milli(state.remote.rate_rad_s[1]));
    TextConsolePrint(out, "[rc_map] yaw_ch=%u pitch_ch=%u directions=%d,%d deadband_milli=%ld expo_milli=%ld",
        state.configuration.remote.channel[0], state.configuration.remote.channel[1],
        state.configuration.remote.direction[0], state.configuration.remote.direction[1],
        Milli(state.configuration.remote.deadband), Milli(state.configuration.remote.expo));
    TextConsolePrint(out, "[hint RC] 无字节先查接线/接收机；有字节无有效帧查DBUS格式与UART配置。通道为归一化千分值。");
}

static void Imu(TextConsole_s *out, uint32_t now)
{
    const AttitudeConfig_s config = GIMBAL_ATTITUDE_CONFIG;
    TextConsolePrint(out, "[imu] %s port=%u sensor_stage=%s sensor_fault=0x%lx samples=%lu raw_age_ms=%lu",
        BENCH_ENABLE_IMU ? Fresh(imu.sample_count != 0U, imu.sensor_fault == 0U,
            imu.sensor_sample.timestamp_ms, config.stale_ms, now) : "DISABLED",
        imu.port_ready, SensorStage(imu.sensor_state), (unsigned long)imu.sensor_fault, (unsigned long)imu.sample_count,
        (unsigned long)(now - imu.sensor_sample.timestamp_ms));
    TextConsolePrint(out, "[attitude] %s stage=%u fault=0x%lx calibration=%lu/%lu mount=%u control=%u age_ms=%lu ref=%lu",
        BENCH_ATTITUDE_ACTIVE ? "ENABLED" : "DISABLED", imu.attitude.state, (unsigned long)imu.attitude.fault,
        (unsigned long)imu.attitude.calibration_count, (unsigned long)config.calibration_samples,
        imu.mounting_confirmed, imu.valid_for_control, (unsigned long)(now - imu.attitude.sample_ms),
        (unsigned long)imu.reference_id);
    TextConsolePrint(out, "[angles] valid=%u heading=%u continuous=%u roll_mrad=%ld pitch_mrad=%ld yaw_mrad=%ld",
        imu.attitude.valid, imu.attitude.heading_valid, imu.attitude.yaw_continuous,
        Milli(imu.attitude.roll_rad), Milli(imu.attitude.pitch_rad), Milli(imu.attitude.yaw_unwrapped_rad));
    TextConsolePrint(out, "[imu_raw] gyro_mrad_s=%ld,%ld,%ld accel_mm_s2=%ld,%ld,%ld temp_cC=%ld",
        Milli(imu.sensor_sample.gyro_rad_s[0]), Milli(imu.sensor_sample.gyro_rad_s[1]), Milli(imu.sensor_sample.gyro_rad_s[2]),
        Milli(imu.sensor_sample.accel_m_s2[0]), Milli(imu.sensor_sample.accel_m_s2[1]), Milli(imu.sensor_sample.accel_m_s2[2]),
        (long)TextConsoleScaled(imu.sensor_sample.temperature_c, 100.0));
    TextConsolePrint(out, "[hint IMU] sensor_fault: 1=SPI_IO 2=芯片ID 4=配置回读 8=启动超时 16=数值范围 32=设备错误。");
    TextConsolePrint(out, "[hint IMU] 姿态stage: 0=校准 1=跟踪 2=丢失 3=配置错误；fault: 1=数据 2=时序 4=源 8=配置。");
    TextConsolePrint(out, "[hint IMU] 校准需要停用且静止；六轴Yaw会漂移。无效/过期时数值只是历史，USB不执行校准。");
}

static void Can(TextConsole_s *out, uint32_t now)
{
    TextConsolePrint(out, "[can_monitor] CAN2 tx_allowed=%u queued_rx=%lu sent=%lu rejected=%lu ht_rx=%lu ht_sent=%lu ht_rej=%lu aborted=%lu overflow=%lu history=0x%lx",
        port.output_allowed, (unsigned long)port.can_received, (unsigned long)port.sent,
        (unsigned long)port.rejected, (unsigned long)port.ht_can_received,
        (unsigned long)port.ht_sent, (unsigned long)port.ht_rejected,
        (unsigned long)port.aborted, (unsigned long)port.overflow,
        (unsigned long)port.fault_history);
    if (BENCH_ENABLE_BOARD_DIAGNOSTICS)
    {
        BoardStatus_s board;
        BoardStatusRead(&board);
        const BoardCanStatus_s *c = &board.can[1];
        TextConsolePrint(out, "[can2_bus] readable=%u started=%u bus_off=%u passive=%u warning=%u bitrate=%lu TEC=%lu REC=%lu LEC=%lu",
            c->readable, c->started, c->bus_off, c->error_passive, c->warning,
            (unsigned long)c->bitrate, (unsigned long)c->tx_error_count, (unsigned long)c->rx_error_count,
            (unsigned long)c->protocol);
    }
    unsigned seen = 0U;
    for (unsigned i = 0U; i < DUAL_PORT_MONITOR_IDS; ++i)
    {
        const DualPortMonitor_s *m = &port.monitor[i];
        if (!m->seen)
        {
            continue;
        }
        ++seen;
        const uint8_t *b = m->latest.frame.data;
        TextConsolePrint(out, "[can_rx] id=0x%03x frames=%lu age_ms=%lu data=%02x %02x %02x %02x %02x %02x %02x %02x",
            m->latest.frame.id, (unsigned long)m->frames, (unsigned long)(now - m->latest.received_ms),
            b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]);
    }
    TextConsolePrint(out, "[can_cache] ids=%u/%u replaced=%lu; standard data DLC8 only; observed IDs are NOT assigned motor IDs",
        seen, DUAL_PORT_MONITOR_IDS, (unsigned long)port.monitor_replaced);
    TextConsolePrint(out, "[hint CAN] 无帧不能单独判定接线坏：检查供电/共地/H-L/终端/速率；CAN 监听模式不发请求也不 ACK。");
    TextConsolePrint(out, "[hint CAN] 查询只读缓存，不发现或配置ID；HAL启动不代表链路正常，GPIO电源指令不代表实测电压。");
}

static void Motors(TextConsole_s *out, uint32_t now)
{
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        const DmMitDriveConfig_s *c = &state.configuration.drive[i];
        TextConsolePrint(out, "[motor %s] %s stage=%s mode_confirmed=%u seen=%u frames=%lu age_ms=%lu timeout_ms=%lu",
            i == 0U ? "YAW" : "PITCH", MotorState(i, now), DriveStage(state.drive_state[i]),
            state.mode_confirmed[i], state.motor_seen[i], (unsigned long)state.feedback_count[i],
            (unsigned long)(now - state.motor[i].received_ms), (unsigned long)c->feedback_timeout_ms);
        TextConsolePrint(out, "[motor_config %u] esc=0x%x master=0x%x protocol_confirmed=%u encoder_confirmed=%u; 0xffff=UNASSIGNED",
            i, c->protocol.esc_id, c->protocol.master_id, c->protocol.protocol_confirmed, c->encoder_confirmed);
        TextConsolePrint(out, "[motor_data %u] reported_state=%u fault=0x%lx pos_mrad=%ld target_mrad=%ld torque_mNm=%ld integral_mNm=%ld saturated=%u temp_C=%u/%u",
            i, state.motor[i].state, (unsigned long)state.drive_fault[i], Milli(state.mechanical_rad[i]),
            Milli(state.control.reference[i].angle_rad), Milli(state.control.axis[i].torque_nm),
            Milli(state.control.axis[i].integral_nm), state.control.axis[i].saturated,
            state.motor[i].mos_temperature_c, state.motor[i].rotor_temperature_c);
        TextConsolePrint(out, "[limits %u] config_valid=%u enabled=%u min_mrad=%ld max_mrad=%ld margin_mrad=%ld torque_max_mNm=%ld",
            i, state.configuration_valid, state.configuration.control.axis[i].limit_enabled,
            Milli(state.configuration.control.axis[i].mechanical_min_rad), Milli(state.configuration.control.axis[i].mechanical_max_rad),
            Milli(state.configuration.control.axis[i].soft_margin_rad), Milli(state.configuration.control.axis[i].lqr.torque_limit_nm));
    }
    TextConsolePrint(out, "[hint MOTOR] 无seen不能把零值当反馈；未配置时参数/限位不生效，过期ON位不是当前使能证明。");
    if (state.configuration.control.yaw_control_mode == GIMBAL_YAW_CTRL_VELOCITY_CASCADE)
    {
        TextConsolePrint(out, "[yaw_c2] ht_state=%u ht_fault=0x%lx model_ok=%u tqe_valid=%u vcmd_mrad_s=%ld base_mrad_s=%ld kp_out_m=%ld",
            (unsigned)state.yaw_ht_state, (unsigned long)state.yaw_ht_fault,
            state.yaw_ht_model_confirmed, state.yaw_ht_torque_valid,
            Milli(state.control.axis[GIMBAL_YAW].velocity_cmd_rad_s),
            Milli(state.control.axis[GIMBAL_YAW].base_rate_est_rad_s),
            Milli(state.configuration.control.yaw_velocity.kp_out_s));
    }
    TextConsolePrint(out, "[hint STAGE] STOPPING等OFF，CHECK_MODE等MIT回读，STARTING等新鲜ON；查询不会推进握手。");
}

static void HostTrackReport(TextConsole_s *out, uint32_t now, const char *name)
{
    TextConsolePrint(out, "[%s] %s bound=%u rx_B=%lu updates=%lu consumed_B=%lu session=%u",
        name, HostTrackState(now), port.host_track_bound, (unsigned long)port.host_track_bytes,
        (unsigned long)state.host_track_updates, (unsigned long)state.host_track_bytes, state.host_track_session);
    if (BENCH_ENABLE_HOST_TRACK && state.host_target.valid_for_ms != 0U)
        TextConsolePrint(out, "[host_target] seq=%lu age_ms=%lu timeout_ms=%lu ref=%lu yaw_mrad=%ld pitch_mrad=%ld yaw_mrad_s=%ld",
            (unsigned long)state.host_target.sequence, (unsigned long)(now - state.host_target.received_ms),
            (unsigned long)state.host_target.valid_for_ms, (unsigned long)state.host_target.reference_id,
            Milli(state.host_target.angle_rad[GIMBAL_YAW]), Milli(state.host_target.angle_rad[GIMBAL_PITCH]),
            Milli(state.host_target.rate_rad_s[GIMBAL_YAW]));
}

static void HostTrack(TextConsole_s *out, uint32_t now)
{
    HostTrackReport(out, now, "host_track");
}

static void Vision(TextConsole_s *out, uint32_t now)
{
    HostTrackReport(out, now, "vision");
}

static void Faults(TextConsole_s *out, uint32_t now)
{
    (void)now;
    static const struct { uint32_t bit; const char *text; } reasons[] = {
        {DUAL_FAULT_CONFIG, "CONFIG: 配置未确认/不合法，查 check 和 motors"},
        {DUAL_FAULT_REMOTE, "REMOTE: 遥控无效/过期，查 rc"},
        {DUAL_FAULT_IMU, "IMU: 姿态/安装/参考/时效不满足，查 imu"},
        {DUAL_FAULT_MOTOR, "MOTOR: 未就绪/过期/温度或速率异常，查 motors 与 can"},
        {DUAL_FAULT_TIMING, "TIMING: 控制间隔异常，查 timing"},
        {DUAL_FAULT_LIMIT, "LIMIT: 编码器机械角触及限位，查 motors"},
        {DUAL_FAULT_DATA, "DATA: 非有限数值或非法请求"},
        {DUAL_FAULT_REFERENCE, "REFERENCE: 姿态参考变化，须停用后确认新参考"},
        {DUAL_FAULT_VISION, "HOST_TRACK: 目标无效/失联/坐标不匹配，查 host_track"},
        {DUAL_FAULT_TRACKING, "TRACKING: 跟踪误差超过配置门槛，查负载/方向/限位"},
        {DUAL_FAULT_TRANSPORT, "TRANSPORT: 发送失败/接收队列或串口错误，查 can 与 events"}
    };
    TextConsolePrint(out, "[faults] core=0x%lx transport_history=0x%lx port_history=0x%lx needs_off=%u",
        (unsigned long)state.control.fault, (unsigned long)state.transport_history,
        (unsigned long)port.fault_history, state.control.needs_off);
    for (unsigned i = 0U; i < sizeof(reasons) / sizeof(*reasons); ++i)
    {
        if (state.control.fault & reasons[i].bit)
        {
            TextConsolePrint(out, "[reason] %s", reasons[i].text);
        }
    }
    TextConsolePrint(out, "[drive_fault] yaw=0x%lx pitch=0x%lx; 1=CONFIG 2=MODE 4=TIMEOUT 8=FEEDBACK 16=TX 32=POSITION",
        (unsigned long)state.drive_fault[0], (unsigned long)state.drive_fault[1]);
    TextConsolePrint(out, "[transport_bits] 1=CAN 2=DBUS_UART 4=HOST_TRACK_UART 8=RX_OVERFLOW; history stays in RAM until reset");
    TextConsolePrint(out, "[recovery] 原因消失后回中OFF再选活动档；CONFIG/MODE/POSITION还需核对配置或重建参考。");
    TextConsolePrint(out, "[note] fault=0只描述上次控制判断，不等于电机ON；USB查询不清故障，events保留最近32条变化。");
}

static void Timing(TextConsole_s *out, uint32_t now)
{
    DiagnosticsPrintTiming(out, "dual", &state.timing);
    DiagnosticsPrintTiming(out, "imu", &imu.timing);
    TextConsolePrint(out, "[timing_age] control_ms=%lu imu_raw_ms=%lu; snapshots may be old even when last fault=0",
        (unsigned long)(now - state.control.sample_ms), (unsigned long)(now - imu.sensor_sample.timestamp_ms));
    TextConsolePrint(out, "[hint TIMING] over_limit/same_ms是调用间隔计数，不是执行耗时；USB低优先级，积压跳过周期报告。");
}

static void ImuTelemetry(TextConsole_s *out)
{
    const AttitudeOutput_s *a = &imu.attitude;
    if (!BENCH_ATTITUDE_ACTIVE)
    {
        TextConsolePrint(out, "[imu_telem] DISABLED");
        return;
    }
    /* GimbalImuGetStatus checks the acquisition timestamp when taking the snapshot. */
    if (!a->valid || a->state != ATTITUDE_TRACKING || a->fault || !imu.port_ready ||
        imu.sensor_state != BMI088_SENSOR_READY || imu.sensor_fault)
    {
        TextConsolePrint(out, "[imu_telem] valid=0 sample_ms=%lu sensor_stage=%s attitude_stage=%u sensor_fault=0x%lx attitude_fault=0x%lx",
            (unsigned long)a->sample_ms, SensorStage(imu.sensor_state), (unsigned)a->state,
            (unsigned long)imu.sensor_fault, (unsigned long)a->fault);
        return;
    }
    char yaw[16] = "NA";
    if (a->heading_valid && a->yaw_continuous)
    {
        snprintf(yaw, sizeof(yaw), "%ld", Milli(a->yaw_unwrapped_rad));
    }
    TextConsolePrint(out, "[imu_telem] valid=1 sample_ms=%lu ref=%lu roll_mrad=%ld pitch_mrad=%ld yaw_mrad=%s gyro_xyz_mrad_s=%ld,%ld,%ld",
        (unsigned long)a->sample_ms, (unsigned long)imu.reference_id, Milli(a->roll_rad), Milli(a->pitch_rad), yaw,
        Milli(a->gyro_rad_s[0]), Milli(a->gyro_rad_s[1]), Milli(a->gyro_rad_s[2]));
}

void DualDiagnosticsReport(TextConsole_s *out, uint32_t now)
{
    Snapshot();
    Summary(out, now);
    ImuTelemetry(out);
    DiagnosticsPrintTiming(out, "dual", &state.timing);
}

#if defined(GIMBAL_LQR_REPLAY_BUILT) && BENCH_ENABLE_USB
static void LqrReplay(TextConsole_s *out, uint32_t now)
{
    (void)now;
    const GimbalLqrReplayResult_s replay = GimbalLqrReplayRun();
    if (replay.samples_checked == 0U)
    {
        TextConsolePrint(out, "[lqr] source=fixed result=INIT_FAILED samples=0");
        return;
    }
    TextConsolePrint(out, "[lqr] source=fixed result=%s samples=%u yaw_matched=%u pitch_matched=%u first_mismatch=%u",
        replay.first_mismatch == 0U ? "PASS" : "FAIL", replay.samples_checked,
        replay.yaw_matched, replay.pitch_matched, replay.first_mismatch);
}

static void LqrImu(TextConsole_s *out, uint32_t now)
{
    (void)now;
#if !BENCH_ATTITUDE_ACTIVE || !BENCH_ENABLE_USB
    TextConsolePrint(out, "[lqr_imu] source=BMI088 result=DISABLED");
#else
    static GimbalImuWindow_s window; /* Only the USB task reads the recording. */
    GimbalImuWindowState_e state = GimbalImuReadWindow(&window);
    if (state != GIMBAL_IMU_WINDOW_READY)
    {
        const char *reason = "WAITING";
        if (state == GIMBAL_IMU_WINDOW_INVALID)
        {
            reason = "INVALID";
        }
        else if (state == GIMBAL_IMU_WINDOW_STALE)
        {
            reason = "STALE";
        }
        TextConsolePrint(out, "[lqr_imu] source=BMI088 result=%s samples=%u/%u",
                         reason, window.count, GIMBAL_IMU_WINDOW_SAMPLES);
        return;
    }
    GimbalLqrAxisSummary_s axes[2];
    GimbalLqrAnalyzeImu(&window, axes);
    unsigned expected = window.count - 1U;
    bool complete = axes[0].intervals == expected && axes[1].intervals == expected;
    TextConsolePrint(out, "[lqr_imu] source=BMI088 frame=board result=%s samples=%u ref=%lu first_ms=%lu last_ms=%lu",
                     complete ? "COMPLETE" : "MODEL_REJECTED", window.count, (unsigned long)window.reference_id,
                     (unsigned long)window.samples[0].sample_ms, (unsigned long)window.samples[expected].sample_ms);
    for (unsigned i = 0U; i < 2U; ++i)
    {
        const char *axis = i == 0U ? "yaw" : "pitch";
        if (axes[i].intervals != expected)
        {
            TextConsolePrint(out, "[lqr_imu_axis] %s status=%s failed_interval=%u",
                             axis, axes[i].status, axes[i].intervals + 1U);
            continue;
        }
        TextConsolePrint(out, "[lqr_imu_axis] %s status=%s feedback_peak_mNm=%ld disturbance_peak_mNm=%ld",
                         axis, axes[i].status, Milli(axes[i].feedback_peak_nm), Milli(axes[i].disturbance_peak_nm));
    }
#endif
}
#endif

bool DualDiagnosticsCommand(TextConsole_s *out, const char *line, uint32_t now)
{
#if BENCH_GIMBAL_BT_ACTIVE
    if (strcmp(line, "bt status") == 0)
    {
        BtConsoleStats_s bt;
        BtConsolePortGetStats(&bt);
        TextConsolePrint(out,
                         "[bt] USART10 started=%u baud=%lu rx_B=%lu rx_pending=%u tx_acc_B=%lu tx_done_B=%lu tx_busy=%lu drop_B=%lu ovf=%lu err=%lu rearm=%lu",
                         bt.started, (unsigned long)bt.baudrate, (unsigned long)bt.rx_bytes,
                         bt.rx_pending, (unsigned long)bt.tx_accepted_bytes,
                         (unsigned long)bt.tx_completed_bytes, (unsigned long)bt.tx_busy,
                         (unsigned long)bt.rx_dropped, (unsigned long)bt.rx_overflows,
                         (unsigned long)bt.uart_errors, (unsigned long)bt.rx_rearms);
        return true;
    }
#endif
    if (GimbalParameterCommand(out,line,now)) return true;
    if (RecordDiagnosticsCommand(out, line)) return true;
    if (strcmp(line, "help") == 0)
    {
        TextConsolePrint(out, "[gimbal USB] check | rc | imu | can | motors | host_track (alias: vision) | faults | timing; all read-only");
#if defined(GIMBAL_LQR_REPLAY_BUILT) && BENCH_ENABLE_USB
        TextConsolePrint(out, "[gimbal USB] lqr: replay fixed Yaw/Pitch LQR+ESO samples and check against the host trace");
        TextConsolePrint(out, "[gimbal USB] lqr imu: analyze the latest BMI088 board-angle window with the simulation model");
#endif
        TextConsolePrint(out, "[gimbal USB] param info/read/begin/field/commit/state/abort: six gains, stopped RAM transactions, never enable or commission");
        TextConsolePrint(out, "[gimbal USB] record | record <sequence>: schema 1, four samples/page, read-only; reboot clears history");
        TextConsolePrint(out, "[gimbal USB] 云台与摩擦轮独立固件、独立调试；本固件无摩擦轮运行命令。");
        return true;
    }
    static const struct { const char *name; DiagnosticsReport_f report; bool needs_snapshot; } queries[] = {
        {"check", Check, true}, {"rc", Remote, true}, {"imu", Imu, true}, {"can", Can, true},
        {"motors", Motors, true}, {"host_track", HostTrack, true}, {"vision", Vision, true},
        {"faults", Faults, true}, {"timing", Timing, true},
#if defined(GIMBAL_LQR_REPLAY_BUILT) && BENCH_ENABLE_USB
        {"lqr", LqrReplay, false},
        {"lqr imu", LqrImu, false},
#endif
    };
    for (unsigned i = 0U; i < sizeof(queries) / sizeof(*queries); ++i)
    {
        if (strcmp(line, queries[i].name) != 0)
        {
            continue;
        }
        if (TextConsolePending(out) != 0U)
        {
            TextConsolePrint(out, "[BUSY] previous output draining; retry %s", line);
            return true;
        }
        if (queries[i].needs_snapshot)
        {
            Snapshot();
        }
        uint32_t dropped = out->dropped_lines;
        TextConsolePrint(out, "=== gimbal %s t_ms=%lu ===", line, (unsigned long)now);
        queries[i].report(out, now);
        TextConsolePrint(out, "=== end gimbal %s complete=%u ===", line, dropped == out->dropped_lines);
        return true;
    }
    return false;
}

bool DualDiagnosticsInit(void)
{
    bool ok = DiagnosticsInitWithCommands(Profile(), DualDiagnosticsReport, DualDiagnosticsCommand);
    return ok && DiagnosticsSetStatusReport(DualDiagnosticsReport, 1000U);
}
