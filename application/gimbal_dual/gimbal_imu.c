#include "gimbal_imu.h"
#include "gimbal_imu_config.h"
#include "imu_pipeline.h"
#include "imu_port.h"
#include "control_platform.h"
#include "runtime_events.h"
#include <string.h>

static ImuPipeline_s pipeline;
static GimbalImuStatus_s published;
static uint32_t reference;
static bool port_ready;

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
