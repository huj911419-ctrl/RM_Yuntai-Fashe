#include "dm_mit.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    /* Explicit SYNTHETIC protocol fixture, not a physical motor profile. */
    DmMitConfig_s c = {.esc_id = 1U, .master_id = 17U, .pmax_rad = 12.5f, .vmax_rad_s = 30.0f,
        .tmax_nm = 10.0f, .motor_torque_limit_nm = 0.5f, .joint_torque_limit_nm = 0.8f,
        .motor_rad_per_joint_rad = 2.0f, .direction = 1, .command_timeout_ms = 10U, .protocol_confirmed = true};
    DmMitFrame_s frame;
    assert(DmMitConfigValid(&c));
    assert(DmMitEncodeTorque(&c, 0.0f, true, 1U, 1U, &frame));
    const uint8_t zero[] = {0x7f, 0xff, 0x7f, 0xf0, 0x00, 0x00, 0x07, 0xff};
    assert(frame.id == 1U && frame.length == 8U && memcmp(frame.data, zero, 8U) == 0);
    for (int i = -200; i <= 200; ++i)
    {
        assert(DmMitEncodeTorque(&c, i * 0.01f, true, 100U, 100U, &frame));
        unsigned raw = ((frame.data[6] & 0xFU) << 8) | frame.data[7];
        double motor = ((2.0 * raw) / 4095.0 - 1.0) * c.tmax_nm;
        assert(fabs(motor) <= 0.4 + 0.000001);
        assert(frame.data[4] == 0U && frame.data[5] == 0U && (frame.data[3] & 0xFU) == 0U);
    }
    c.direction = -1;
    assert(DmMitEncodeTorque(&c, 0.4f, true, UINT32_MAX - 3U, 0U, &frame));
    assert((((unsigned)frame.data[6] << 8) | frame.data[7]) < 2047U);
    assert(!DmMitEncodeTorque(&c, NAN, true, 1U, 1U, &frame) && frame.length == 0U);
    assert(!DmMitEncodeTorque(&c, 0.1f, true, 1U, 12U, &frame));
    assert(!DmMitEncodeTorque(&c, 0.1f, true, 2U, 1U, &frame));
    assert(!DmMitEncodeTorque(&c, 0.1f, false, 1U, 1U, &frame));
    frame = (DmMitFrame_s){.id = 17U, .length = 8U, .data = {0x11U, 0xFFU, 0xFFU, 0xFFU, 0xF0U, 0U, 25U, 26U}};
    DmMitFeedback_s f;
    assert(DmMitDecode(&c, &frame, 123U, &f));
    assert(f.on && f.state == 1U && f.raw_motor_position_rad == 12.5f && f.motor_velocity_rad_s == 30.0f);
    assert(f.motor_torque_nm == -10.0f && f.received_ms == 123U);
    frame.data[0] = 0x81U;
    assert(DmMitDecode(&c, &frame, 125U, &f) && !f.on && f.state == 8U);
    frame.id = 18U;
    assert(!DmMitDecode(&c, &frame, 125U, &f));
    c.protocol_confirmed = false;
    assert(!DmMitConfigValid(&c));
    assert(!DmMitEncodeTorque(&c, 0.0f, true, 1U, 1U, &frame));
    puts("PASS MIT: bit layout, Kp/Kd zero, direction/ratio, quantified torque bounds and rejected stale requests");
    return 0;
}
