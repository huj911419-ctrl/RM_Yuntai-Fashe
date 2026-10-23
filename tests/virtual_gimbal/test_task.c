/* Executes the REAL STM32 GimbalTask with queued mock board IO and real plant. */
#include "gimbal.h"
#include "bench_features.h"
#include "gimbal_imu.h"
#include "dual_gimbal_port.h"
#include "virtual_hardware.h"
#include "runtime_events.h"
#include "control_platform.h"
#include <assert.h>
#include <string.h>

static VirtualHardware_s v;
static DualPortCan_s can[64];
static DualPortByte_s remote[256], vision[256];
static unsigned can_head, can_tail, rc_head, rc_tail, vis_head, vis_tail;
static unsigned event_count;
static uint32_t faults;

DualRuntimeConfig_s GimbalHardwareConfig(void)
{
    return VirtualRuntimeConfig(); /* Only this HOST target replaces the commissioning profile. */
}

uint32_t ControlPlatformNowMs(void)
{
    return v.now_ms;
}

uint32_t ControlPlatformEnter(void)
{
    return 0U;
}

void ControlPlatformExit(uint32_t state)
{
    assert(state == 0U);
}

void RuntimeEventsObserve(RuntimeEventKey_e key, uint32_t value)
{
    (void)key;
    (void)value;
    ++event_count;
}

bool DualPortInit(bool use_can, bool use_remote, bool use_vision, bool output_allowed)
{
    assert(use_can && use_remote && use_vision && output_allowed);
    return true;
}

bool DualPortSendBatch(void *context, const DmMitFrame_s f[2], uint8_t mask, bool emergency)
{
    (void)context;
    return VirtualSend(&v, f, mask, emergency);
}

uint32_t DualPortTakeFaults(void)
{
    uint32_t pending = faults;
    faults = 0U;
    return pending;
}

bool DualPortPopCan(DualPortCan_s *f)
{
    if (can_head == can_tail)
    {
        return false;
    }
    *f = can[can_tail++ % 64U];
    return true;
}

bool DualPortPopRemote(DualPortByte_s *b)
{
    if (rc_head == rc_tail)
    {
        return false;
    }
    *b = remote[rc_tail++ % 256U];
    return true;
}

bool DualPortPopVision(DualPortByte_s *b)
{
    if (vis_head == vis_tail)
    {
        return false;
    }
    *b = vision[vis_tail++ % 256U];
    return true;
}

void GimbalImuGetStatus(GimbalImuStatus_s *s)
{
    *s = (GimbalImuStatus_s){.attitude = v.imu.attitude.output, .reference_id = v.imu.reference_id,
        .valid_for_control = ImuPipelineControlValid(&v.imu, v.now_ms)};
}

static void Receive(void *context, const VirtualEvent_s *e)
{
    (void)context;
    if (e->kind == VIRTUAL_RX)
    {
        assert(can_head - can_tail < 64U);
        DualPortCan_s *slot = &can[can_head++ % 64U];
        *slot = (DualPortCan_s){.received_ms = e->due_ms, .frame = {.id = e->id, .length = e->length}};
        memcpy(slot->frame.data, e->bytes, e->length);
    }
    else
    {
        for (unsigned i = 0U; i < e->length; ++i)
        {
            DualPortByte_s b = {.received_ms = e->due_ms, .byte = e->bytes[i]};
            if (e->kind == VIRTUAL_REMOTE)
            {
                assert(rc_head - rc_tail < 256U);
                remote[rc_head++ % 256U] = b;
            }
            else
            {
                assert(vis_head - vis_tail < 256U);
                vision[vis_head++ % 256U] = b;
            }
        }
    }
}

int main(void)
{
    DualRuntimeConfig_s c = VirtualRuntimeConfig();
    VirtualPlantConfig_s p = VirtualPlantConfig();
    assert(VirtualInit(&v, &c, &p));
    v.receive = Receive;
    assert(GimbalInit(0U));
    DualRuntimeStatus_s status;
    GimbalGetStatus(&status);
    assert(status.cycles == 0U && status.configuration_valid);
    assert(status.configuration.drive[0].protocol.esc_id == c.drive[0].protocol.esc_id);
    for (unsigned n = 0U; n < 5000U; ++n)
    {
        if (n % 10U == 0U)
        {
            VirtualRemote(&v, n < 3000U ? 2U : n < 3200U ? 1U : 3U, 2U, 0, 0);
            VirtualVision(&v, (uint8_t)(n / 10U), 0.2, 0.1, 0, true);
        }
        VirtualTick(&v);
        if (v.now_ms % 2U == 0U)
        {
            GimbalTask();
        }
    }
    GimbalGetStatus(&status);
    assert(status.cycles == 2500U && status.control.enabled_mask == 3U);
    assert(status.motor_on_mask == 3U && status.vision_updates > 100U);
    assert(status.dbus.valid && status.dbus.sequence > 100U);
    assert(status.vision_configured && !status.vision_loss_latched);
    assert(status.feedback_count[0] > 100U && status.feedback_count[1] > 100U);
    assert(v.motor[0].angle > 0.15 && v.motor[1].angle > 0.05 && v.torque_frames > 1000U);
    assert(event_count == 2500U * 6U);
    ControlRecordInfo_s info;
    GimbalRecordInfo(&info);
    ControlRecordSample_s last;
#if BENCH_ENABLE_USB
    assert(info.count == CONTROL_RECORD_CAPACITY && !info.frozen);
    assert(GimbalRecordRead(info.next - 1U, &last) && last.running_mask == 3U);
    assert(last.flags == (CONTROL_RECORD_VALID | CONTROL_RECORD_FINITE));
    assert(info.trigger_ready);
#else
    assert(info.count == 0U && !info.trigger_ready && !GimbalRecordRead(1U, &last));
#endif
    faults = DUAL_PORT_OVERFLOW;
    GimbalTask();
    GimbalGetStatus(&status);
    assert(status.control.enabled_mask == 0U && (status.control.fault & DUAL_FAULT_TRANSPORT));
    GimbalRecordInfo(&info);
#if BENCH_ENABLE_USB
    assert(info.triggered && (info.trigger_fault & DUAL_FAULT_TRANSPORT));
    assert(GimbalRecordRead(info.trigger_sequence, &last));
    assert(last.fault & DUAL_FAULT_TRANSPORT);
    for (unsigned n = 0U; n < 200U; ++n)
    {
        VirtualTick(&v);
        if (v.now_ms % 2U == 0U) GimbalTask();
    }
    GimbalRecordInfo(&info);
    assert(info.frozen);
#else
    assert(info.count == 0U && !info.triggered);
#endif
    return 0;
}
