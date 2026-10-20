#include "fixtures.h"
#include "gimbal_dual_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static DualGimbalRequest_s Request(uint32_t now, DualGimbalMode_e mode)
{
    return (DualGimbalRequest_s){.received_ms = now, .sequence = now, .axes = 3U,
        .mode = mode, .valid = true, .centered = true};
}

static void Rearm(DualGimbal_s *g, uint32_t now)
{
    DualGimbalFeedback_s f = TestFeedback(now);
    DualGimbalRequest_s r = Request(now, DUAL_GIMBAL_OFF);
    assert(!DualGimbalStep(g, &r, NULL, &f, now));
    f = TestFeedback(now + 2U);
    r = Request(now + 2U, DUAL_GIMBAL_MANUAL);
    assert(DualGimbalStep(g, &r, NULL, &f, now + 2U));
}

static void FaultRecovery(unsigned scenario)
{
    DualGimbalConfig_s c = TestConfig();
    DualGimbal_s g;
    assert(DualGimbalInit(&g, &c));
    Rearm(&g, 0U);
    DualGimbalRequest_s r = Request(4U, DUAL_GIMBAL_MANUAL);
    DualGimbalFeedback_s f = TestFeedback(4U);
    uint32_t now = 4U;
    switch (scenario)
    {
        case 0: r.valid = false; break;
        case 1: f.attitude_ms -= 21U; break;
        case 2: f.motor_ms[1] -= 51U; break;
        case 3: f.temperature_c[1] = 70.0f; break;
        case 4: f.mechanical_rad[1] = 1.0f; break;
        case 5: f.angle_rad[0] = NAN; break;
        case 6: f.reference_id++; break;
        case 7: now = 30U; break;
        case 8: r.mode = DUAL_GIMBAL_AUTO; break;
        case 9: f.drive_ready_mask = 1U; break;
        case 10: f.installation_confirmed = false; break;
        case 11: f.rate_rad_s[1] = 11.0f; break;
        case 12: r.received_ms = now + 1U; break;
        case 13: f.angle_rad[0] = 4.0; break;
        default: assert(false);
    }
    assert(!DualGimbalStep(&g, &r, NULL, &f, now));
    assert(g.status.enabled_mask == 0U && g.status.needs_off && g.status.fault != 0U);
    assert(g.status.axis[0].torque_nm == 0.0f && g.status.axis[1].torque_nm == 0.0f);
    now += 2U;
    f = TestFeedback(now);
    r = Request(now, DUAL_GIMBAL_MANUAL);
    assert(!DualGimbalStep(&g, &r, NULL, &f, now));
    Rearm(&g, now + 2U);
    assert(g.status.fault == 0U);
}

int main(void)
{
    DualGimbalConfig_s uncommissioned = GimbalDualUncommissionedConfig();
    DualGimbal_s blocked;
    assert(!DualGimbalInit(&blocked, &uncommissioned));
    assert(blocked.status.fault == DUAL_FAULT_CONFIG && blocked.status.enabled_mask == 0U);
    for (unsigned i = 0U; i < 14U; ++i)
    {
        FaultRecovery(i);
    }
    DualGimbalConfig_s c = TestConfig();
    DualGimbal_s g;
    c.hardware_confirmed = false;
    assert(!DualGimbalInit(&g, &c));
    c.hardware_confirmed = true;
    c.axis[1].limit_enabled = false;
    assert(!DualGimbalInit(&g, &c));
    c = TestConfig();
    assert(DualGimbalInit(&g, &c));
    DualGimbalRequest_s r = Request(0U, DUAL_GIMBAL_MANUAL);
    DualGimbalFeedback_s f = TestFeedback(0U);
    assert(!DualGimbalStep(&g, &r, NULL, &f, 0U));
    Rearm(&g, 2U);
    r = Request(6U, DUAL_GIMBAL_MANUAL);
    r.centered = false;
    r.rate_rad_s[0] = 1.0f;
    r.rate_rad_s[1] = 1.0f;
    for (uint32_t now = 6U; now < 100U; now += 2U)
    {
        r.received_ms = now;
        f = TestFeedback(now);
        assert(DualGimbalStep(&g, &r, NULL, &f, now));
    }
    assert(g.status.axis[0].torque_nm > 0.0f && g.status.axis[1].torque_nm > 0.0f);
    r = Request(100U, DUAL_GIMBAL_AUTO);
    f = TestFeedback(100U);
    GimbalVisionTarget_s v = {.angle_rad = {0.5, 0.3}, .received_ms = 100U, .reference_id = 7U,
        .valid_for_ms = 80U, .frame = GIMBAL_FRAME_RELATIVE_INERTIAL, .valid = true};
    assert(DualGimbalStep(&g, &r, &v, &f, 100U));
    assert(g.status.reference[0].angle_rad == 0.0 && g.status.axis[0].torque_nm == 0.0f);
    for (uint32_t now = 102U; now <= 180U; now += 2U)
    {
        r.received_ms = now;
        f = TestFeedback(now);
        assert(DualGimbalStep(&g, &r, &v, &f, now));
    }
    assert(g.status.reference[0].angle_rad > 0.0 && g.status.reference[0].angle_rad < 0.5);
    r.received_ms = 182U;
    f = TestFeedback(182U);
    assert(!DualGimbalStep(&g, &r, &v, &f, 182U));
    assert(g.status.fault & DUAL_FAULT_VISION);
    Rearm(&g, 184U);
    r = Request(188U, DUAL_GIMBAL_MANUAL);
    r.axes = 1U;
    f = TestFeedback(188U);
    assert(!DualGimbalStep(&g, &r, NULL, &f, 188U)); /* Axis change needs new OFF. */
    assert(g.status.needs_off);
    Rearm(&g, 190U);
    r = Request(194U, DUAL_GIMBAL_MANUAL);
    r.stop_requested = true;
    f = TestFeedback(194U);
    assert(!DualGimbalStep(&g, &r, NULL, &f, 194U));
    Rearm(&g, 196U);
    r = Request(200U, DUAL_GIMBAL_MANUAL);
    r.centered = false;
    r.rate_rad_s[1] = 2.0f;
    f = TestFeedback(200U);
    f.mechanical_rad[1] = 0.95f;
    assert(DualGimbalStep(&g, &r, NULL, &f, 200U));
    assert(g.status.axis[1].torque_nm <= 0.0f);
    assert(DualGimbalInit(&g, &c));
    Rearm(&g, UINT32_MAX - 3U);
    r = Request(0U, DUAL_GIMBAL_MANUAL);
    f = TestFeedback(0U);
    assert(DualGimbalStep(&g, &r, NULL, &f, 0U));

    AttitudeOutput_s a = {.state = ATTITUDE_TRACKING, .valid = true, .heading_valid = true,
        .yaw_continuous = true, .yaw_unwrapped_rad = 20.0, .pitch_rad = 0.6f,
        .roll_rad = 0.2f, .gyro_rad_s = {0.0f, 0.4f, 0.8f}, .sample_ms = 123U};
    assert(DualGimbalSetAttitude(&f, &a, 9U, 0.2f));
    assert(f.attitude_ms == 123U && f.reference_id == 9U && f.angle_rad[0] == 20.0);
    assert(fabsf(f.rate_rad_s[0] - (sinf(0.2f) * 0.4f + cosf(0.2f) * 0.8f) / cosf(0.6f)) < 0.00001f);
    a.pitch_rad = 1.5707963f;
    assert(!DualGimbalSetAttitude(&f, &a, 9U, 0.2f) && !f.attitude_valid);
    a.pitch_rad = 6.2831853f;
    assert(!DualGimbalSetAttitude(&f, &a, 9U, 0.2f));
    a.pitch_rad = 0.0f;
    a.gyro_rad_s[0] = NAN;
    assert(!DualGimbalSetAttitude(&f, &a, 9U, 0.2f));
    puts("PASS dual: startup/modes/limits/leases/reference/fault recovery and IMU coordinates");
    return 0;
}
