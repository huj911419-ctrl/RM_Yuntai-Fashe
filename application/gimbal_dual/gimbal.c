#include "gimbal.h"
#include "hardware_config.h"
#include "dual_gimbal_port.h"
#include "gimbal_imu.h"
#include "control_platform.h"
#include "runtime_events.h"
#include "bench_features.h"
#include <string.h>

static DualRuntime_s runtime;
static DualRuntimeStatus_s published;
static float pending_gains[6];
static bool gains_pending;
static uint32_t gains_revision;
static uint32_t gains_base;
static bool application_initialized;
#if BENCH_ENABLE_USB
static ControlRecorder_s recorder;
static bool recorder_armed;
#endif

bool GimbalInit(uint32_t now)
{
#if BENCH_ENABLE_USB
    ControlRecorderInit(&recorder);
    recorder_armed = false;
#endif
    DualRuntimeConfig_s config = GimbalHardwareConfig();
    config.send_ht = DualPortSendHt;
    bool commissioned = DualRuntimeInit(&runtime, &config, DualPortSendBatch, NULL, now);
    bool port = DualPortInit(BENCH_ENABLE_YAW || BENCH_ENABLE_PITCH, BENCH_ENABLE_REMOTE,
                            commissioned && runtime.status.output_gate);
    if (!port)
    {
        DualRuntimeTransportFault(&runtime, DUAL_PORT_CAN);
    }
    runtime.status.control = runtime.control.status;
    application_initialized = true;
    published = runtime.status; /* Before scheduler/USB startup; no control sample claimed. */
    /* A valid observation application can run while deliberately uncommissioned. */
    return port;
}

static void TransportFaults(void)
{
    uint32_t faults = DualPortTakeFaults();
#if BENCH_ENABLE_HOST_TRACK
    if (faults == DUAL_PORT_HOST_TRACK || faults == (DUAL_PORT_HOST_TRACK | DUAL_PORT_OVERFLOW))
    {
        DualRuntimeHostTrackFault(&runtime, faults);
        return;
    }
#endif
    if (faults)
    {
        DualRuntimeTransportFault(&runtime, faults);
    }
}

void GimbalTask(void)
{
    TransportFaults();
    DualPortCan_s can;
    for (unsigned budget = 0U; budget < 64U && DualPortPopCan(&can); ++budget)
    {
        DualRuntimeCan(&runtime, &can.frame, can.received_ms, ControlPlatformNowMs());
    }
    DualPortHtCan_s ht_can;
    for (unsigned budget = 0U; budget < 64U && DualPortPopHtCan(&ht_can); ++budget)
    {
        DualRuntimeHtCan(&runtime, &ht_can.frame, ht_can.received_ms, ControlPlatformNowMs());
    }
    DualPortByte_s byte;
    for (unsigned budget = 0U; budget < 128U && DualPortPopRemote(&byte); ++budget)
    {
        DualRuntimeRemoteByte(&runtime, byte.byte, byte.received_ms);
    }
    GimbalImuStatus_s imu;
    GimbalImuGetStatus(&imu);
    DualRuntimeAttitude(&runtime, &imu.attitude, imu.reference_id, imu.valid_for_control);
#if BENCH_ENABLE_HOST_TRACK
    for (unsigned budget = 0U; budget < 128U && DualPortPopHostTrack(&byte); ++budget)
        DualRuntimeHostTrackByte(&runtime, byte.byte, byte.received_ms);
#endif
    TransportFaults();
    DualRuntimeStep(&runtime, ControlPlatformNowMs());
    /* Queue publication and consumption are short; all control changes stay here. */
    bool gains_applied = false;
    uint32_t gain_lock = ControlPlatformEnter();
    bool gains_consumed = gains_pending;
    if (gains_consumed)
    {
        if (gains_base == gains_revision && gains_revision != UINT32_MAX &&
            DualRuntimeApplyGains(&runtime, pending_gains, ControlPlatformNowMs()))
            gains_applied = true;
    }
    ControlPlatformExit(gain_lock);
#if BENCH_ENABLE_USB
    ControlRecordSample_s sample = {.time_ms = runtime.status.control.sample_ms,
                                    .reference_id = runtime.feedback.reference_id,
                                    .fault = runtime.status.control.fault,
                                    .mode = (uint8_t)runtime.status.control.mode,
                                    .enabled_mask = runtime.status.control.enabled_mask,
                                    .running_mask = runtime.status.motor_running_mask};
    if (runtime.status.attitude_valid_for_control &&
        sample.time_ms - runtime.feedback.attitude_ms <= runtime.config.control.imu_timeout_ms)
        sample.flags |= CONTROL_RECORD_VALID;
    for (unsigned i = 0U; i < 2U; ++i)
    {
        sample.axis[i] = (ControlRecordAxis_s){
            .target_rad = (float)runtime.status.control.reference[i].angle_rad,
            .measured_rad = (float)runtime.feedback.angle_rad[i],
            .reference_rate_rad_s = runtime.status.control.reference[i].rate_rad_s,
            .measured_rate_rad_s = runtime.feedback.rate_rad_s[i],
            .torque_nm = runtime.status.control.axis[i].torque_nm,
            .integral_nm = runtime.status.control.axis[i].integral_nm,
            .saturated = runtime.status.control.axis[i].saturated};
    }
#endif
    uint32_t lock = ControlPlatformEnter();
    published = runtime.status;
    if (gains_consumed)
    {
        if (gains_applied)
            ++gains_revision;
        gains_pending = false;
    }
#if BENCH_ENABLE_USB
    /* Boot calibration/missing input must not consume the one-shot fault ring.
     * Arming is diagnostic only; it never changes actuator authorization. */
    if (sample.fault == 0U && runtime.status.attitude_valid_for_control && runtime.status.remote.valid)
        recorder_armed = true;
    ControlRecorderPush(&recorder, &sample, recorder_armed ? sample.fault & ~DUAL_FAULT_CONFIG : 0U);
#endif
    ControlPlatformExit(lock);
    RuntimeEventsObserve(RUNTIME_DUAL_CONFIG, runtime.status.configuration_valid);
    RuntimeEventsObserve(RUNTIME_DUAL_FAULT, runtime.status.control.fault);
    RuntimeEventsObserve(RUNTIME_DUAL_ENABLE, runtime.status.control.enabled_mask);
    RuntimeEventsObserve(RUNTIME_DUAL_ON, runtime.status.motor_on_mask);
    RuntimeEventsObserve(RUNTIME_DUAL_YAW_STAGE, runtime.status.drive_state[0]);
    RuntimeEventsObserve(RUNTIME_DUAL_PITCH_STAGE, runtime.status.drive_state[1]);
}

void GimbalRecordInfo(ControlRecordInfo_s *out)
{
    if (out == NULL) return;
#if BENCH_ENABLE_USB
    uint32_t lock = ControlPlatformEnter();
    *out = recorder.info;
    out->trigger_ready = recorder_armed;
    ControlPlatformExit(lock);
#else
    *out = (ControlRecordInfo_s){.first = 1U, .next = 1U};
#endif
}

bool GimbalRecordRead(uint32_t sequence, ControlRecordSample_s *out)
{
#if BENCH_ENABLE_USB
    uint32_t lock = ControlPlatformEnter();
    bool ok = ControlRecorderRead(&recorder, sequence, out);
    ControlPlatformExit(lock);
    return ok;
#else
    (void)sequence;
    (void)out;
    return false;
#endif
}

void GimbalGetStatus(DualRuntimeStatus_s *out)
{
    if (out != NULL)
    {
        uint32_t lock = ControlPlatformEnter();
        *out = published;
        ControlPlatformExit(lock);
    }
}

bool GimbalParameterRead(float values[6], uint32_t *revision, bool *pending)
{
    uint32_t lock = ControlPlatformEnter();
    for (unsigned i = 0; i < 2U; ++i)
    {
        if (i == GIMBAL_YAW &&
            published.configuration.control.yaw_control_mode == GIMBAL_YAW_CTRL_VELOCITY_CASCADE)
        {
            values[0] = published.configuration.control.yaw_velocity.kp_out_s;
            values[1] = 0.0f;
            values[2] = 0.0f;
            continue;
        }
        const YawConfig *c = &published.configuration.control.axis[i].lqr;
        values[i * 3U] = c->k_position;
        values[i * 3U + 1U] = c->k_velocity;
        values[i * 3U + 2U] = c->k_integral;
    }
    *revision = gains_revision;
    *pending = gains_pending;
    bool available = application_initialized && BENCH_ENABLE_USB && BENCH_ENABLE_PARAMETERS;
    ControlPlatformExit(lock);
    return available;
}
const char *GimbalParameterAdmission(uint32_t now)
{
    uint32_t lock = ControlPlatformEnter();
    const char *result = !application_initialized || !BENCH_ENABLE_USB || !BENCH_ENABLE_PARAMETERS
                             ? "UNAVAILABLE"
                         : gains_pending || !DualRuntimeTuningStopped(&published, now) ? "BUSY"
                                                                                       : NULL;
    ControlPlatformExit(lock);
    return result;
}
const char *GimbalParameterQueue(const float values[6], uint32_t token, uint32_t revision, uint32_t now)
{
    (void)token;
    if (!DualRuntimeGainsValid(values))
        return "RANGE";
    uint32_t lock = ControlPlatformEnter();
    const char *result = !application_initialized || !BENCH_ENABLE_USB || !BENCH_ENABLE_PARAMETERS
                             ? "UNAVAILABLE"
                         : gains_pending || !DualRuntimeTuningStopped(&published, now) ? "BUSY"
                         : revision != gains_revision || gains_revision == UINT32_MAX  ? "REVISION"
                                                                                       : NULL;
    if (result == NULL)
    {
        memcpy(pending_gains, values, sizeof(pending_gains));
        gains_base = revision;
        gains_pending = true;
    }
    ControlPlatformExit(lock);
    return result;
}
