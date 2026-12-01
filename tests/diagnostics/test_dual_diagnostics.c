/* Real USB parser, report queue and gimbal-only commands. No actuator stub needed:
 * linking succeeds without ANY motor send/enable/calibrate/queue-pop function. */
#include "dual_diagnostics.h"
#include "control_recorder.h"
#include "diagnostics.h"
#include "dual_gimbal_port.h"
#include "gimbal_imu.h"
#include "gimbal_imu_window.h"
#include "hardware_config.h"
#include "control_platform.h"
#include "runtime_events.h"
#include "usb_console_port.h"
#include "board_status.h"
#include "bench_features.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static ControlRecorder_s recorder;
void GimbalRecordInfo(ControlRecordInfo_s *out) { *out = recorder.info; }
bool GimbalRecordRead(uint32_t seq, ControlRecordSample_s *out) { return ControlRecorderRead(&recorder, seq, out); }
static DualRuntimeStatus_s fixture;
static GimbalImuStatus_s imu;
static DualPortStats_s port;
static uint32_t now = 5000U, session = 1U;
static char output[32768], input[128];
static size_t used, pending;
static bool busy;
static unsigned control_snapshot_reads;

bool GimbalParameterRead(float values[6],uint32_t *revision,bool *pending)
{ memset(values,0,6U*sizeof(float)); *revision=0; *pending=false; return BENCH_ENABLE_USB && BENCH_ENABLE_PARAMETERS; }
const char *GimbalParameterAdmission(uint32_t stamp) { (void)stamp; return "BUSY"; }
const char *GimbalParameterQueue(const float values[6],uint32_t token,uint32_t revision,uint32_t stamp)
{ (void)values; (void)token; (void)revision; (void)stamp; return "BUSY"; }
void GimbalGetStatus(DualRuntimeStatus_s *out)
{
    ++control_snapshot_reads;
    *out = fixture;
}
void GimbalImuGetStatus(GimbalImuStatus_s *out)
{
    *out = imu;
}
#if defined(GIMBAL_LQR_REPLAY_BUILT) && BENCH_ATTITUDE_ACTIVE && BENCH_ENABLE_USB
static GimbalImuWindowState_e input_state = GIMBAL_IMU_WINDOW_WAITING;
static GimbalImuWindow_s input_window;
GimbalImuWindowState_e GimbalImuReadWindow(GimbalImuWindow_s *out)
{
    *out = input_window;
    return input_state;
}
#endif
void DualPortGetStats(DualPortStats_s *out)
{
    *out = port;
}
uint32_t ControlPlatformNowMs(void)
{
    return now;
}
uint32_t ControlPlatformEnter(void)
{
    return 0U;
}
void ControlPlatformExit(uint32_t previous)
{
    assert(previous == 0U);
}
void BoardStatusRead(BoardStatus_s *out)
{
    assert(BENCH_ENABLE_BOARD_DIAGNOSTICS);
    memset(out, 0, sizeof(*out));
    out->can[0].readable = true;
    out->can[0].bus_off = true;
}
void UsbConsolePortGetStats(UsbConsoleStats_s *out)
{
    memset(out, 0, sizeof(*out));
}
static uint32_t Session(void *context)
{
    (void)context;
    return session;
}
static size_t Read(void *context, uint8_t *data, size_t capacity, bool *lost)
{
    (void)context;
    *lost = false;
    size_t n = pending < capacity ? pending : capacity;
    memcpy(data, input, n);
    memmove(input, input + n, pending - n);
    pending -= n;
    return n;
}
static bool Write(void *context, const uint8_t *data, size_t n)
{
    (void)context;
    if (busy)
    {
        return false;
    }
    assert(used + n < sizeof(output));
    memcpy(output + used, data, n);
    used += n;
    output[used] = '\0';
    return true;
}
TextConsolePort_s UsbConsolePortInit(void)
{
    return (TextConsolePort_s){.session = Session, .read = Read, .write = Write};
}
static void Drain(void)
{
    for (unsigned i = 0U; i < 120U; ++i)
    {
        DiagnosticsPoll(now);
    }
}
static void Query(const char *query)
{
    used = 0U;
    output[0] = '\0';
    pending = (size_t)snprintf(input, sizeof(input), "%s\n", query);
    assert(pending < sizeof(input));
    DualRuntimeStatus_s before = fixture;
    GimbalImuStatus_s before_imu = imu;
    DualPortStats_s before_port = port;
    Drain();
    assert(memcmp(&before, &fixture, sizeof(before)) == 0);
    assert(memcmp(&before_imu, &imu, sizeof(imu)) == 0);
    assert(memcmp(&before_port, &port, sizeof(port)) == 0);
}

int main(void)
{
    ControlRecorderInit(&recorder);
    fixture.configuration = GimbalHardwareConfig();
    fixture.configuration_valid = false;
    fixture.control.fault = DUAL_FAULT_CONFIG;
    assert(DualDiagnosticsInit());
    Drain();
#if !BENCH_ENABLE_USB
    assert(used == 0U);
    return 0;
#endif
    assert(strstr(output, "profile=gimbal_observe"));
    assert(strstr(output, "GIMBAL_ONLY") && strstr(output, "friction=SEPARATE_FIRMWARE"));
    Query("stream off");
    const unsigned snapshots_before_replay = control_snapshot_reads;
    Query("lqr");
#ifdef GIMBAL_LQR_REPLAY_BUILT
    const char *lqr_result = "source=fixed result=PASS samples=12 yaw_matched=12 pitch_matched=12 first_mismatch=0";
#else
    const char *lqr_result = "source=fixed result=UNAVAILABLE";
#endif
    assert(strstr(output, lqr_result) && strstr(output, "end gimbal lqr complete=1"));
    Query("lqr 1");
    assert(strstr(output, "unknown command"));
    Query("lqr");
    assert(strstr(output, lqr_result));
    Query("lqr imu");
#if !BENCH_ATTITUDE_ACTIVE
    assert(strstr(output, "source=BMI088 result=DISABLED"));
#elif !defined(GIMBAL_LQR_REPLAY_BUILT)
    assert(strstr(output, "source=BMI088 result=UNAVAILABLE"));
#elif BENCH_ENABLE_USB
    assert(strstr(output, "source=BMI088 result=WAITING samples=0/32"));
    input_window.count = GIMBAL_IMU_WINDOW_SAMPLES;
    input_window.reference_id = 7U;
    for (unsigned i = 0U; i < input_window.count; ++i)
    {
        input_window.samples[i].sample_ms = 100U + 2U * i;
    }
    input_state = GIMBAL_IMU_WINDOW_READY;
    Query("lqr imu");
    assert(strstr(output, "frame=board result=COMPLETE samples=32 ref=7 first_ms=100 last_ms=162"));
    assert(strstr(output, "yaw status=ok feedback_peak_mNm=0 disturbance_peak_mNm=0"));
    assert(strstr(output, "pitch status=ok feedback_peak_mNm=0 disturbance_peak_mNm=0"));
    assert(strstr(output, "end gimbal lqr imu complete=1"));
    input_window.samples[7].sample_ms += 1U;
    Query("lqr imu");
    assert(strstr(output, "result=MODEL_REJECTED") && strstr(output, "status=bad_timing failed_interval=7"));
    assert(!strstr(output, "feedback_peak_mNm="));
    input_state = GIMBAL_IMU_WINDOW_STALE;
    Query("lqr imu");
    assert(strstr(output, "result=STALE") && !strstr(output, "status=ok"));
    input_state = GIMBAL_IMU_WINDOW_INVALID;
    Query("lqr imu");
    assert(strstr(output, "result=INVALID") && !strstr(output, "feedback_peak_mNm="));
#endif
    Query("lqr imu extra");
    assert(strstr(output, "unknown command"));
    assert(control_snapshot_reads == snapshots_before_replay);
    Query("record");
    assert(strstr(output, "schema=1 first=1 next=1"));
    ControlRecordSample_s sample = {.time_ms = 10U, .flags = CONTROL_RECORD_VALID};
    ControlRecorderPush(&recorder, &sample, 0U);
    Query("record 1");
    assert(strstr(output, "[rec_axis] seq=1 axis=1") && strstr(output, "flags=7"));
    assert(strstr(output, "start=1 complete=1"));
    Query("record 4294967296");
    assert(strstr(output, "unknown command"));
    Query("check");
    assert(strstr(output, "OUTPUT_BUILD") && strstr(output, "UNCOMMISSIONED") && strstr(output, "IMU_MOUNT"));
    assert(strstr(output, "end gimbal check complete=1"));
    Query("motors");
    assert(strstr(output, "esc=0xffff") && strstr(output, "master=0xffff"));
    Query("vision");
    assert(strstr(output, BENCH_ENABLE_VISION ? "UNBOUND" : "DISABLED"));
    Query("rc");
    assert(strstr(output, BENCH_ENABLE_REMOTE ? "NO_DATA" : "DISABLED"));
    Query("imu");
    assert(strstr(output, BENCH_ENABLE_IMU ? "NO_DATA" : "DISABLED"));
    Query("status raw");
    assert(strstr(output, "complete=1") && !strstr(output, "pitch motor") && !strstr(output, "[F1]"));
    if (BENCH_ATTITUDE_ACTIVE)
    {
        assert(strstr(output, "[imu_telem] valid=0") && !strstr(output, "gyro_xyz_mrad_s="));
        imu.port_ready = true;
        imu.sensor_state = BMI088_SENSOR_READY;
        imu.reference_id = 8U;
        imu.attitude = (AttitudeOutput_s){.state = ATTITUDE_TRACKING, .valid = true,
            .heading_valid = true, .yaw_continuous = true, .sample_ms = 4998U, .roll_rad = 0.125f,
            .pitch_rad = -0.25f, .yaw_unwrapped_rad = 0.5, .gyro_rad_s = {0.0f, -0.125f, 0.25f}};
        Query("status");
        assert(strstr(output, "[imu_telem] valid=1 sample_ms=4998 ref=8 roll_mrad=125 pitch_mrad=-250 yaw_mrad=500 gyro_xyz_mrad_s=0,-125,250"));
        imu.attitude.yaw_continuous = false;
        Query("status raw");
        assert(strstr(output, "yaw_mrad=NA gyro_xyz_mrad_s=0,-125,250") && strstr(output, "complete=1"));
        imu.attitude.valid = false;
        imu.attitude.state = ATTITUDE_LOST;
        imu.attitude.fault = ATTITUDE_FAULT_TIMING;
        Query("status");
        assert(strstr(output, "[imu_telem] valid=0") && strstr(output, "attitude_fault=0x2") && !strstr(output, "gyro_xyz_mrad_s="));
    }
    else
    {
        assert(strstr(output, "[imu_telem] DISABLED") && !strstr(output, "gyro_xyz_mrad_s="));
    }

    fixture.cycles = UINT32_MAX;
    fixture.control.sample_ms = now;
    fixture.configuration_valid = true;
    fixture.configuration.control.max_step_ms = 10U;
    fixture.configuration.control.remote_timeout_ms = 100U;
    fixture.configuration.control.vision_timeout_ms = 80U;
    fixture.control.fault = 0x7FFU;
    fixture.control.needs_off = true;
    fixture.motor_configured[0] = fixture.motor_configured[1] = true;
    fixture.motor_seen[0] = true;
    fixture.configuration.drive[0].feedback_timeout_ms = 100U;
    fixture.motor[0].received_ms = now - 101U;
    fixture.motor[0].on = true;
    fixture.drive_fault[0] = DM_DRIVE_POSITION;
    fixture.motor_on_mask = 1U;
    fixture.control.axis[0].torque_nm = NAN;
    fixture.control.reference[0].angle_rad = INFINITY;
    fixture.mechanical_rad[0] = NAN;
    fixture.dbus = (DbusInput_s){.valid = true, .sequence = 10U, .received_ms = now - 101U,
        .channel = {0.5f, -0.5f, 0.0f, 1.0f}, .s1 = 2U, .s2 = 3U};
    fixture.remote.received_ms = fixture.dbus.received_ms;
    fixture.remote.mode = DUAL_GIMBAL_AUTO;
    port.remote_bytes = UINT32_MAX;
    port.vision_bound = true;
    port.monitor[0] = (DualPortMonitor_s){.seen = true, .frames = 99U,
        .latest = {.received_ms = now - 42U, .frame = {.id = 0x123U, .length = 8U, .data = {1,2,3,4,5,6,7,8}}}};
    fixture.vision_configured = true;
    fixture.vision_loss_latched = true;
    fixture.vision_updates = 12U;
    fixture.vision.received_ms = now;
    fixture.vision.valid = false;
    const char *queries[] = {"check", "rc", "imu", "can", "motors", "vision", "faults", "timing"};
    for (unsigned i = 0U; i < sizeof(queries) / sizeof(*queries); ++i)
    {
        Query(queries[i]);
        assert(strstr(output, "complete=1") && !strstr(output, "complete=0"));
        assert(used < 6500U);
    }
    Query("faults");
    assert(strstr(output, "TRANSPORT:") && strstr(output, "REFERENCE:") && strstr(output, "POSITION"));
    Query("can");
    assert(strstr(output, "id=0x123") && strstr(output, "01 02 03 04 05 06 07 08"));
    Query("motors");
    if (BENCH_ENABLE_YAW && BENCH_ENABLE_PITCH)
    {
        assert(strstr(output, "YAW] STALE") && strstr(output, "PITCH] NO_DATA"));
    }
    Query("rc");
    assert(strstr(output, "ch_milli=500,-500,0,1000"));
    /* Worst printable numbers and a full passive cache must fit whole lines and
     * the bounded queue. This checks formatter behavior, not physical validity. */
    for (unsigned i = 0U; i < DUAL_PORT_MONITOR_IDS; ++i)
    {
        port.monitor[i] = port.monitor[0];
        port.monitor[i].frames = UINT32_MAX;
        port.monitor[i].latest.frame.id = (uint16_t)(0x7F0U + i);
        port.monitor[i].latest.received_ms = now + 1U;
    }
    fixture.remote_bytes = fixture.vision_bytes = fixture.vision_updates = UINT32_MAX;
    fixture.transport_history = port.fault_history = UINT32_MAX;
    port.can_received = port.sent = port.rejected = port.aborted = port.overflow = UINT32_MAX;
    port.vision_bytes = port.monitor_replaced = UINT32_MAX;
    imu.sample_count = imu.sensor_fault = imu.attitude.fault = imu.reference_id = UINT32_MAX;
    imu.attitude.calibration_count = UINT32_MAX;
    imu.attitude.roll_rad = imu.attitude.pitch_rad = imu.attitude.yaw_unwrapped_rad = -1e30f;
    for (unsigned i = 0U; i < 3U; ++i)
    {
        imu.sensor_sample.gyro_rad_s[i] = imu.sensor_sample.accel_m_s2[i] = -1e30f;
    }
    for (unsigned i = 0U; i < 2U; ++i)
    {
        fixture.control.axis[i].torque_nm = fixture.control.axis[i].integral_nm = -1e30f;
        fixture.mechanical_rad[i] = fixture.control.reference[i].angle_rad = -1e30f;
        fixture.feedback_count[i] = fixture.drive_fault[i] = UINT32_MAX;
        fixture.motor[i].received_ms = now + 1U;
        fixture.motor[i].mos_temperature_c = fixture.motor[i].rotor_temperature_c = UINT8_MAX;
    }
    for (unsigned i = 0U; i < sizeof(queries) / sizeof(*queries); ++i)
    {
        Query(queries[i]);
        assert(strstr(output, "complete=1") && !strstr(output, "complete=0"));
        assert(used < 6500U);
    }
    now += 100U;
    Query("status");
    assert(strstr(output, "task=STALE"));
    const char *bad[] = {"enable", "reset", "calibrate", "run 1", "set 7 100 100 100", "check extra"};
    for (unsigned i = 0U; i < sizeof(bad) / sizeof(*bad); ++i)
    {
        Query(bad[i]);
        assert(strstr(output, "unknown command"));
    }
    busy = true;
    Query("can\nmotors");
    busy = false;
    Drain();
    assert(strstr(output, "[BUSY]") && !strstr(output, "complete=0"));
    ++session;
    used = 0U;
    Drain();
    assert(strstr(output, "profile=gimbal_observe"));
    puts("PASS: independent gimbal USB diagnosis, truthful stale/unconfigured states, bounded output, no control mutation");
    return 0;
}
