#include "gimbal.h"
#include "hardware_config.h"
#include "dual_gimbal_port.h"
#include "gimbal_imu.h"
#include "control_platform.h"
#include "runtime_events.h"
#include "bench_features.h"

static DualRuntime_s runtime;
static DualRuntimeStatus_s published;

bool GimbalInit(uint32_t now)
{
    DualRuntimeConfig_s config = GimbalHardwareConfig();
    bool commissioned = DualRuntimeInit(&runtime, &config, DualPortSendBatch, NULL, now);
    bool port = DualPortInit(BENCH_ENABLE_YAW || BENCH_ENABLE_PITCH, BENCH_ENABLE_REMOTE,
                            BENCH_ENABLE_VISION, commissioned && runtime.status.output_gate);
    if (!port)
    {
        DualRuntimeTransportFault(&runtime, DUAL_PORT_CAN);
    }
    runtime.status.control = runtime.control.status;
    published = runtime.status; /* Before scheduler/USB startup; no control sample claimed. */
    /* A valid observation application can run while deliberately uncommissioned. */
    return port;
}

static void TransportFaults(void)
{
    uint32_t faults = DualPortTakeFaults();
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
    DualPortByte_s byte;
    for (unsigned budget = 0U; budget < 128U && DualPortPopRemote(&byte); ++budget)
    {
        DualRuntimeRemoteByte(&runtime, byte.byte, byte.received_ms);
    }
    GimbalImuStatus_s imu;
    GimbalImuGetStatus(&imu);
    DualRuntimeAttitude(&runtime, &imu.attitude, imu.reference_id, imu.valid_for_control);
    for (unsigned budget = 0U; budget < 128U && DualPortPopVision(&byte); ++budget)
    {
        DualRuntimeVisionByte(&runtime, byte.byte, byte.received_ms);
    }
    TransportFaults();
    DualRuntimeStep(&runtime, ControlPlatformNowMs());
    uint32_t lock = ControlPlatformEnter();
    published = runtime.status;
    ControlPlatformExit(lock);
    RuntimeEventsObserve(RUNTIME_DUAL_CONFIG, runtime.status.configuration_valid);
    RuntimeEventsObserve(RUNTIME_DUAL_FAULT, runtime.status.control.fault);
    RuntimeEventsObserve(RUNTIME_DUAL_ENABLE, runtime.status.control.enabled_mask);
    RuntimeEventsObserve(RUNTIME_DUAL_ON, runtime.status.motor_on_mask);
    RuntimeEventsObserve(RUNTIME_DUAL_YAW_STAGE, runtime.status.drive_state[0]);
    RuntimeEventsObserve(RUNTIME_DUAL_PITCH_STAGE, runtime.status.drive_state[1]);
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
