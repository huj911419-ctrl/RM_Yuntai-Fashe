/* Production driver/composition contracts; assumed host fixture only. */
#include "virtual_hardware.h"
#include <assert.h>
#include <math.h>
#include <string.h>

static DmMitFrame_s Feedback(const DmMitDrive_s *d, unsigned state)
{
    DmMitFrame_s f = {.id = d->config.protocol.master_id, .length = 8U,
        .data = {0, 0x7F, 0xFF, 0x7F, 0xF7, 0xFF, 25, 25}};
    f.data[0] = (uint8_t)((state << 4) | d->config.protocol.esc_id);
    return f;
}

static void Handshake(DmMitDrive_s *d, bool wrong_mode)
{
    DmMitFrame_s out;
    assert(DmMitDriveStep(d, false, 0.0f, 0U, 0U, &out));
    assert(out.data[7] == 0xFDU);
    DmMitFrame_s f = Feedback(d, 0U);
    DmMitDriveReceive(d, &f, 2U, 2U);
    assert(d->state == DM_MIT_CHECK_MODE);
    assert(DmMitDriveStep(d, false, 0.0f, 2U, 2U, &out));
    assert(out.id == 0x7FFU && out.length == 4U && out.data[2] == 0x33U && out.data[3] == 0x0AU);
    f = (DmMitFrame_s){.id = d->config.protocol.master_id, .length = 8U,
        .data = {(uint8_t)d->config.protocol.esc_id, 0, 0x33, 0x0A, wrong_mode ? 2 : 1, 0, 0, 0}};
    DmMitDriveReceive(d, &f, 3U, 3U);
    assert(d->state == (wrong_mode ? DM_MIT_FAULT : DM_MIT_READY));
}

static void DriverContracts(void)
{
    DualRuntimeConfig_s c = VirtualRuntimeConfig();
    DmMitDrive_s d;
    DmMitFrame_s out;
    assert(DmMitDriveInit(&d, &c.drive[0], 0U));
    Handshake(&d, false);
    assert(DmMitDriveStep(&d, true, 0.4f, 4U, 4U, &out));
    DmMitFrame_s zero;
    assert(DmMitEncodeTorque(&c.drive[0].protocol, 0.0f, true, 4U, 4U, &zero));
    assert(d.state == DM_MIT_PRIMED && memcmp(out.data, zero.data, 8U) == 0);
    assert(DmMitDriveStep(&d, true, 0.4f, 6U, 6U, &out));
    assert(out.data[7] == 0xFCU && d.state == DM_MIT_STARTING);
    DmMitFrame_s f = Feedback(&d, 1U);
    DmMitDriveReceive(&d, &f, 5U, 6U); /* Feedback from before enable cannot acknowledge it. */
    assert(d.state == DM_MIT_STARTING);
    DmMitDriveReceive(&d, &f, 8U, 8U);
    assert(d.state == DM_MIT_RUNNING);
    assert(DmMitDriveStep(&d, true, 0.2f, 8U, 8U, &out));
    uint32_t count = d.feedback_count;
    f = Feedback(&d, 0U);
    DmMitDriveReceive(&d, &f, 7U, 9U);
    assert(d.feedback_count == count && d.feedback.on);
    assert(DmMitDriveStep(&d, true, 0.2f, 0U, 100U, &out));
    assert(d.state == DM_MIT_FAULT && out.data[7] == 0xFDU);
    assert(!DmMitDriveRecoverOff(&d, 100U));

    assert(DmMitDriveInit(&d, &c.drive[0], 0U));
    Handshake(&d, true);
    assert(d.fault & DM_DRIVE_MODE);
    f = Feedback(&d, 0U);
    DmMitDriveReceive(&d, &f, 4U, 4U);
    assert(!DmMitDriveRecoverOff(&d, 4U));

    assert(DmMitDriveInit(&d, &c.drive[0], 0U));
    Handshake(&d, false);
    DmMitDriveFault(&d, DM_DRIVE_TX);
    assert(DmMitDriveRecoverOff(&d, 4U));
    assert(d.state == DM_MIT_CHECK_MODE && !d.mode_confirmed);
    f = Feedback(&d, 0U);
    f.data[1] = 0xFFU; /* Physically impossible jump in 2 ms. */
    DmMitDriveReceive(&d, &f, 4U, 4U);
    assert(d.fault & DM_DRIVE_POSITION);
    assert(!DmMitDriveRecoverOff(&d, 4U));

    /* A wrapping clock is valid; old delayed frames still cannot renew it. */
    assert(DmMitDriveInit(&d, &c.drive[0], UINT32_MAX - 4U));
    assert(DmMitDriveStep(&d, false, 0.0f, UINT32_MAX - 4U, UINT32_MAX - 4U, &out));
    f = Feedback(&d, 0U);
    DmMitDriveReceive(&d, &f, UINT32_MAX - 2U, UINT32_MAX - 2U);
    assert(DmMitDriveStep(&d, false, 0.0f, 0U, 0U, &out));
    f = (DmMitFrame_s){.id = c.drive[0].protocol.master_id, .length = 8U,
        .data = {1, 0, 0x33, 0x0A, 1, 0, 0, 0}};
    DmMitDriveReceive(&d, &f, 1U, 1U);
    assert(DmMitDriveAvailable(&d, 1U));

    c.drive[0].protocol.protocol_confirmed = false;
    assert(!DmMitDriveInit(&d, &c.drive[0], 0U));
    assert(!DmMitDriveStep(&d, true, 0.1f, 2U, 2U, &out));
    assert(out.length == 0U);
}

static bool FailSecond(void *context, const DmMitFrame_s f[2], uint8_t mask, bool emergency)
{
    unsigned *calls = context;
    ++*calls;
    assert(mask == 3U);
    if (*calls == 1U)
    {
        assert(!emergency);
        return false; /* Includes a partially accepted pair. */
    }
    assert(emergency && f[0].data[7] == 0xFDU && f[1].data[7] == 0xFDU);
    return true;
}

static void CompositionContracts(void)
{
    DualRuntime_s r;
    DualRuntimeConfig_s c = VirtualRuntimeConfig();
    unsigned calls = 0U;
    assert(DualRuntimeInit(&r, &c, FailSecond, &calls, 0U));
    assert(r.status.configuration.output_enabled == c.output_enabled);
    assert(r.status.configuration.drive[1].protocol.master_id == c.drive[1].protocol.master_id);
    assert(r.status.motor_configured[0] && r.status.motor_configured[1]);
    DualRuntimeStep(&r, 0U);
    assert(calls == 2U && r.status.tx_failures == 1U);
    assert(r.status.control.enabled_mask == 0U);
    assert(r.drive[0].fault == DM_DRIVE_TX && r.drive[1].fault == DM_DRIVE_TX);
    assert(r.status.control.fault & DUAL_FAULT_TRANSPORT);
    c.output_enabled = false;
    calls = 0U;
    assert(DualRuntimeInit(&r, &c, FailSecond, &calls, 0U));
    for (uint32_t now = 0; now < 200U; now += 2U)
    {
        DualRuntimeStep(&r, now);
    }
    assert(calls == 0U && r.status.cycles == 100U);
    c.drive[1].protocol.esc_id = c.drive[0].protocol.master_id;
    assert(!DualRuntimeInit(&r, &c, FailSecond, &calls, 0U));
    assert(!r.status.output_gate);
    c = VirtualRuntimeConfig();
    c.control.axis[0].lqr.torque_limit_nm = c.drive[0].protocol.joint_torque_limit_nm + 1.0f;
    assert(!DualRuntimeInit(&r, &c, FailSecond, &calls, 0U));
}

static void StopAndReference(void)
{
    static VirtualHardware_s v;
    DualRuntimeConfig_s c = VirtualRuntimeConfig();
    VirtualPlantConfig_s p = VirtualPlantConfig();
    assert(VirtualInit(&v, &c, &p));
    for (unsigned n = 0U; n < 3400U; ++n)
    {
        if (n % 10U == 0U)
        {
            VirtualRemote(&v, n < 3000U ? 2U : 1U, 2U, 0, 0);
        }
        VirtualTick(&v);
        if (v.now_ms % 2U == 0U)
        {
            VirtualControl(&v, false);
        }
    }
    assert(v.runtime.status.control.enabled_mask == 3U);
    assert(v.runtime.status.dbus.valid && v.runtime.status.dbus.sequence != 0U);
    assert(v.runtime.status.dbus.received_ms == v.runtime.status.remote.received_ms);
    for (unsigned axis = 0U; axis < 2U; ++axis)
    {
        assert(v.runtime.status.motor_seen[axis] && v.runtime.status.mode_confirmed[axis]);
        assert(v.runtime.status.feedback_count[axis] == v.runtime.drive[axis].feedback_count);
    }
    VirtualRemote(&v, 2U, 2U, 0, 0);
    VirtualRemote(&v, 1U, 2U, 0, 0); /* Same batch STOP must survive following RUN. */
    VirtualTick(&v);
    VirtualTick(&v);
    VirtualControl(&v, false);
    assert(v.runtime.status.control.enabled_mask == 0U);
    GimbalVisionConfig_s session = c.vision;
    session.reference_id++;
    assert(!DualRuntimeVisionSession(&v.runtime, &session, v.now_ms));
    for (unsigned n = 0U; n < 100U; ++n)
    {
        if (n % 10U == 0U)
        {
            VirtualRemote(&v, 2U, 2U, 0, 0);
        }
        VirtualTick(&v);
        if (v.now_ms % 2U == 0U)
        {
            VirtualControl(&v, false);
        }
    }
    assert(!DualRuntimeVisionSession(&v.runtime, &session, v.now_ms));
    session.reference_id = v.imu.reference_id;
    assert(DualRuntimeVisionSession(&v.runtime, &session, v.now_ms));
    assert(v.runtime.status.configuration.vision.reference_id == session.reference_id);

    for (unsigned axis = 0U; axis < 2U; ++axis)
    {
        for (unsigned n = 0U; n < 400U; ++n)
        {
            if (n % 10U == 0U)
            {
                VirtualRemote(&v, n < 100U ? 2U : 1U, axis == 0U ? 1U : 3U, 0, 0);
            }
            VirtualTick(&v);
            if (v.now_ms % 2U == 0U)
            {
                VirtualControl(&v, false);
            }
        }
        assert(v.runtime.status.control.enabled_mask == (1U << axis));
        assert(v.motor[axis].enabled && !v.motor[1U - axis].enabled);
    }
}

static void EncoderVelocity(void)
{
    DualRuntime_s r;
    DualRuntimeConfig_s c = VirtualRuntimeConfig();
    c.output_enabled = false;
    c.drive[GIMBAL_PITCH].protocol.direction = -1;
    c.drive[GIMBAL_PITCH].protocol.motor_rad_per_joint_rad = 2.0f;
    unsigned calls = 0;
    assert(DualRuntimeInit(&r, &c, FailSecond, &calls, 0));
    DmMitFrame_s frame = Feedback(&r.drive[GIMBAL_PITCH], 0);
    frame.data[3] = 0xBF; /* Positive shaft speed on a reversed 2:1 drive. */
    DualRuntimeCan(&r, &frame, 2U, 2U);
    DualRuntimeStep(&r, 2U);
    float shaft_rate = r.drive[GIMBAL_PITCH].feedback.motor_velocity_rad_s;
    assert(shaft_rate > 10.0f && r.feedback.joint_velocity_rad_s[GIMBAL_PITCH] == -0.5f * shaft_rate);
    assert(calls == 0);
}

static void TuningContracts(void)
{
    DualRuntime_s r;DualRuntimeConfig_s c=VirtualRuntimeConfig();unsigned calls=0;
    c.output_enabled=false;c.installation_confirmed=false;c.control.hardware_confirmed=false;
    assert(!DualRuntimeInit(&r,&c,FailSecond,&calls,0));
    r.status.cycles=1;r.status.control.sample_ms=100;
    r.status.remote=(DualGimbalRequest_s){.valid=true,.centered=true,.mode=DUAL_GIMBAL_OFF,.received_ms=100};
    r.control.status.fault|=DUAL_FAULT_TRANSPORT;
    uint32_t faults=r.control.status.fault;
    float gains[6]={2,0.1f,0.01f,3,0.2f,0};
    float unstable[6] = {3.0f, 0.1f, 0.0f, 1.0f, 0.01f, 1000.0f};
    float old_position = r.control.yaw.config.k_position;
    assert(!DualRuntimeApplyGains(&r, unstable, 100));
    assert(r.control.yaw.config.k_position == old_position && !r.tuning_needs_off);
    assert(DualRuntimeApplyGains(&r,gains,100));
    assert(r.control.yaw.config.k_position == gains[0]);
    assert(r.control.pitch.core.config.k_velocity == gains[4]);
    assert(r.control.status.fault==faults && !r.status.configuration_valid && !r.status.output_gate && !r.control.configured);
    assert(!r.config.installation_confirmed && !r.config.control.hardware_confirmed && !r.config.output_enabled);
    assert(r.control.status.needs_off && r.tuning_needs_off && calls==0);
    gains[0]=NAN;assert(!DualRuntimeApplyGains(&r,gains,100));gains[0]=2;
    r.status.output_gate=true;assert(!DualRuntimeApplyGains(&r,gains,100));
    r.status.output_gate=false;r.status.remote.mode=DUAL_GIMBAL_MANUAL;assert(!DualRuntimeApplyGains(&r,gains,100));
    r.status.remote.mode=DUAL_GIMBAL_OFF;assert(!DualRuntimeApplyGains(&r,gains,1000));
    r.remote.decoder.input=(DbusInput_s){.valid=true,.s1=2,.s2=2,.received_ms=99,.sequence=1};
    DualRuntimeStep(&r,102);assert(calls==0 && !r.status.output_gate && r.tuning_needs_off);
    r.remote.decoder.input.received_ms=103;r.remote.decoder.input.sequence=2;
    DualRuntimeStep(&r,104);assert(!r.tuning_needs_off && !r.status.output_gate && calls==0);
}

int main(void)
{
    TuningContracts();
    DriverContracts();
    CompositionContracts();
    EncoderVelocity();
    StopAndReference();
    return 0;
}
