#include "gimbal_imu.h"
#include "gimbal_imu_config.h"
#include "gimbal_imu_window.h"
#include "imu_pipeline.h"
#include "imu_port.h"
#include "control_platform.h"
#include "runtime_events.h"
#include <string.h>

static ImuPipeline_s pipeline;
static GimbalImuStatus_s published;
static uint32_t reference;
static bool port_ready;

#if defined(GIMBAL_LQR_REPLAY_BUILT) && BENCH_ATTITUDE_ACTIVE && BENCH_ENABLE_USB
static GimbalImuWindow_s angle_window;
static unsigned next_angle;

/* The IMU task appends under the same lock as its status publication. */
static void RecordAngles(const GimbalImuStatus_s *s)
{
    const AttitudeOutput_s *a = &s->attitude;
    bool valid = s->port_ready && s->sensor_state == BMI088_SENSOR_READY && s->sensor_fault == 0U &&
                 a->state == ATTITUDE_TRACKING && a->fault == 0U && a->valid && a->heading_valid && a->yaw_continuous;
    if (!valid || angle_window.reference_id != s->reference_id)
    {
        angle_window.count = 0U;
        next_angle = 0U;
        angle_window.reference_id = s->reference_id;
    }
    if (!valid || a->sample_ms != s->sensor_sample.timestamp_ms)
    {
        return;
    }
    unsigned previous = (next_angle + GIMBAL_IMU_WINDOW_SAMPLES - 1U) % GIMBAL_IMU_WINDOW_SAMPLES;
    if (angle_window.count && angle_window.samples[previous].sample_ms == a->sample_ms)
    {
        return;
    }
    angle_window.samples[next_angle] = (GimbalImuAngleSample_s){a->yaw_unwrapped_rad, a->pitch_rad, a->sample_ms};
    next_angle = (next_angle + 1U) % GIMBAL_IMU_WINDOW_SAMPLES;
    if (angle_window.count < GIMBAL_IMU_WINDOW_SAMPLES)
    {
        ++angle_window.count;
    }
}

GimbalImuWindowState_e GimbalImuReadWindow(GimbalImuWindow_s *out)
{
    if (out == NULL)
    {
        return GIMBAL_IMU_WINDOW_INVALID;
    }
    uint32_t lock = ControlPlatformEnter();
    out->count = angle_window.count;
    out->reference_id = angle_window.reference_id;
    unsigned first = out->count == GIMBAL_IMU_WINDOW_SAMPLES ? next_angle : 0U;
    unsigned tail = out->count - first;
    memcpy(out->samples, angle_window.samples + first, tail * sizeof(out->samples[0]));
    memcpy(out->samples + tail, angle_window.samples, first * sizeof(out->samples[0]));
    bool fault = (published.reference_id != 0U && !published.port_ready) ||
                 published.sensor_fault || published.attitude.fault ||
                 (published.attitude.valid && (!published.attitude.heading_valid || !published.attitude.yaw_continuous));
    uint32_t stale_ms = pipeline.config.attitude.stale_ms;
    ControlPlatformExit(lock);

    if (fault)
    {
        return GIMBAL_IMU_WINDOW_INVALID;
    }
    if (out->count && ControlPlatformNowMs() - out->samples[out->count - 1U].sample_ms > stale_ms)
    {
        return GIMBAL_IMU_WINDOW_STALE;
    }
    return out->count == GIMBAL_IMU_WINDOW_SAMPLES ? GIMBAL_IMU_WINDOW_READY : GIMBAL_IMU_WINDOW_WAITING;
}
#endif

static bool Transfer(void *context, Bmi088Device_e device, const uint8_t *tx, uint8_t *rx, size_t length)
{
    return port_ready && ImuPortTransfer(context, device, tx, rx, length);
}

static void Publish(uint32_t now)
{
    GimbalImuStatus_s s = {.attitude = pipeline.attitude.output, .timing = pipeline.timing,
        .sensor_sample = pipeline.sample, .sensor_state = pipeline.sensor.state, .sensor_fault = pipeline.sensor.fault,
        .sample_count = pipeline.sensor.sample_count, .reference_id = pipeline.reference_id, .port_ready = port_ready,
        .mounting_confirmed = pipeline.config.mounting_confirmed,
        .valid_for_control = port_ready && ImuPipelineControlValid(&pipeline, now)};
    uint32_t lock = ControlPlatformEnter();
    published = s;
#if defined(GIMBAL_LQR_REPLAY_BUILT) && BENCH_ATTITUDE_ACTIVE && BENCH_ENABLE_USB
    RecordAngles(&s);
#endif
    ControlPlatformExit(lock);
    RuntimeEventsObserve(RUNTIME_IMU_STAGE, s.sensor_state);
    RuntimeEventsObserve(RUNTIME_IMU_FAULT, s.sensor_fault);
    RuntimeEventsObserve(RUNTIME_ATTITUDE_STAGE, s.attitude.state);
    RuntimeEventsObserve(RUNTIME_ATTITUDE_FAULT, s.attitude.fault);
    RuntimeEventsObserve(RUNTIME_ATTITUDE_CONTROL_VALID, s.valid_for_control);
}

bool GimbalImuInit(uint32_t now)
{
    memset(&published, 0, sizeof(published));
    if (!BENCH_ENABLE_IMU)
    {
        return true;
    }
    if (++reference == 0U)
    {
        ++reference;
    }
    const ImuPipelineConfig_s c = {.attitude = GIMBAL_ATTITUDE_CONFIG,
        .attitude_enabled = BENCH_ATTITUDE_ACTIVE, .mounting_confirmed = GIMBAL_IMU_MOUNTING_CONFIRMED};
    port_ready = ImuPortInit();
    bool ready = ImuPipelineInit(&pipeline, &c, Transfer, NULL, reference, now);
    Publish(now);
    return ready && port_ready;
}

void GimbalImuTask(bool calibration_allowed)
{
    if (BENCH_ENABLE_IMU)
    {
        uint32_t now = ControlPlatformNowMs();
        ImuPipelineStep(&pipeline, now, calibration_allowed);
        Publish(now);
    }
}

void GimbalImuGetStatus(GimbalImuStatus_s *out)
{
    if (out == NULL)
    {
        return;
    }
    uint32_t lock = ControlPlatformEnter();
    *out = published;
    ControlPlatformExit(lock);
    if (out->attitude.valid && ControlPlatformNowMs() - out->attitude.sample_ms > pipeline.config.attitude.stale_ms)
    {
        out->valid_for_control = false;
        out->attitude.valid = false;
        out->attitude.heading_valid = false;
        out->attitude.yaw_continuous = false;
        out->attitude.accel_correction_used = false;
        out->attitude.state = ATTITUDE_LOST;
        out->attitude.fault |= ATTITUDE_FAULT_TIMING;
    }
}
