/* Executes the REAL STM32 GimbalTask with queued mock board IO and real plant. */
#include "gimbal.h"
#include "gimbal_parameters.h"
#include "parameter_link.h"
#include <stdio.h>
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
static DualPortByte_s remote[256];
static unsigned can_head, can_tail, rc_head, rc_tail;
static unsigned event_count;
static uint32_t faults;

DualRuntimeConfig_s GimbalHardwareConfig(void)
{
    DualRuntimeConfig_s config = VirtualRuntimeConfig();
    config.remote.manual_only = true; /* Same command policy as the camera firmware. */
    return config;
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

bool DualPortInit(bool use_can, bool use_remote, bool output_allowed)
{
    assert(use_can && use_remote && output_allowed);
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
    else if (e->kind == VIRTUAL_REMOTE)
    {
        for (unsigned i = 0U; i < e->length; ++i)
        {
            DualPortByte_s b = {.received_ms = e->due_ms, .byte = e->bytes[i]};
            assert(rc_head - rc_tail < 256U);
            remote[rc_head++ % 256U] = b;
        }
    }
}

#if BENCH_ENABLE_USB && BENCH_ENABLE_PARAMETERS
static TextConsole_s parameters;
static void Param(const char *command,const char *expected)
{
    parameters.tx_count=0;parameters.tx_head=0;parameters.session=1;
    assert(GimbalParameterCommand(&parameters,command,v.now_ms));
    char text[2048];assert(parameters.tx_count<sizeof(text));
    memcpy(text,parameters.tx,parameters.tx_count);text[parameters.tx_count]=0;
    if(!strstr(text,expected)) fprintf(stderr,"%s: expected %s, got %s",command,expected,text);
    assert(strstr(text,expected));
}
static void TestParameters(void)
{
    /* Recover through genuine new remote OFF frames and real mock driver feedback. */
    for(unsigned n=0;n<300U;++n) {
        if(n%10U==0U) VirtualRemote(&v,2U,2U,0,0);
        VirtualTick(&v);if(v.now_ms%2U==0U) GimbalTask();
    }
    DualRuntimeStatus_s before;GimbalGetStatus(&before);
    assert(DualRuntimeTuningStopped(&before,v.now_ms));
    float values[6];uint32_t revision;bool pending;
    assert(GimbalParameterRead(values,&revision,&pending));assert(!pending&&revision==0);
    values[0]*=0.9f; values[4]*=0.9f;
    char line[80];snprintf(line,sizeof(line),"param begin 51 0 %08lx",(unsigned long)ParameterLinkChecksum(values,6));
    Param("param info","profile=gimbal_lqr count=6");Param(line,"STAGING");
    for(unsigned i=0;i<6U;++i) {uint32_t bits;memcpy(&bits,&values[i],4);
        snprintf(line,sizeof(line),"param field 51 %u %08lx",i,(unsigned long)bits);Param(line,"result=OK");}
    Param("param commit 51","QUEUED");Param("param state 51","QUEUED");
    VirtualTick(&v);VirtualTick(&v);GimbalTask();Param("param state 51","APPLIED");
    DualRuntimeStatus_s after;GimbalGetStatus(&after);
    assert(after.control.needs_off && !after.control.enabled_mask && !after.motor_on_mask);
    assert(after.configuration.control.axis[0].lqr.k_position==values[0]);
    assert(after.output_gate==before.output_gate && after.configuration_valid==before.configuration_valid);
    assert(memcmp(after.configuration.drive,before.configuration.drive,sizeof(before.configuration.drive))==0);
    VirtualTick(&v);VirtualTick(&v);GimbalTask();GimbalGetStatus(&after);
    assert(after.control.needs_off); /* Cached OFF cannot authorize the new gains. */
    for(unsigned n=0;n<30U;++n) {if(n%10U==0U) VirtualRemote(&v,1U,2U,0,0);VirtualTick(&v);if(v.now_ms%2U==0U)GimbalTask();}
    GimbalGetStatus(&after);assert(after.control.needs_off && !after.control.enabled_mask);
    for(unsigned n=0;n<100U;++n) {if(n%10U==0U)VirtualRemote(&v,n<50U?2U:1U,2U,0,0);VirtualTick(&v);if(v.now_ms%2U==0U)GimbalTask();}
    GimbalGetStatus(&after);assert(after.control.enabled_mask==3U);
    snprintf(line,sizeof(line),"param begin 52 1 %08lx",(unsigned long)ParameterLinkChecksum(values,6));Param(line,"BUSY");
}
#endif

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
            VirtualRemote(&v, n < 3000U ? 2U : 1U, 2U, 0, 0);
        }
        VirtualTick(&v);
        if (v.now_ms % 2U == 0U)
        {
            GimbalTask();
        }
    }
    GimbalGetStatus(&status);
    assert(status.cycles == 2500U && status.control.enabled_mask == 3U);
    assert(status.motor_on_mask == 3U && status.vision_updates == 0U && status.vision_bytes == 0U);
    assert(status.dbus.valid && status.dbus.sequence > 100U);
    assert(status.configuration.remote.manual_only && !status.vision_configured);
    assert(status.feedback_count[0] > 100U && status.feedback_count[1] > 100U);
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
#if BENCH_ENABLE_USB && BENCH_ENABLE_PARAMETERS
    TestParameters();
#else
    float gains[6]; uint32_t revision; bool pending;
    assert(!GimbalParameterRead(gains,&revision,&pending));
#endif
    /* An unsupported middle selection cannot substitute for the physical OFF.
     * Switching directly back to MANUAL stays inhibited. */
    const uint8_t positions[] = {3U, 1U, 2U, 1U};
    for (unsigned phase = 0U; phase < sizeof(positions); ++phase)
    {
        for (unsigned n = 0U; n < 60U; ++n)
        {
            if (n % 10U == 0U)
                VirtualRemote(&v, positions[phase], 2U, 0, 0);
            VirtualTick(&v);
            if (v.now_ms % 2U == 0U)
                GimbalTask();
        }
        GimbalGetStatus(&status);
        if (phase < 2U)
            assert(status.control.needs_off && !status.control.enabled_mask);
        else if (phase == 2U)
            assert(!status.control.needs_off && !status.control.enabled_mask);
        else
            assert(status.control.enabled_mask == 3U);
    }
    return 0;
}
