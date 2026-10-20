#include "fixtures.h"
#include "dual_remote.h"
#include "dm_mit.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void Remote(DualRemote_s *r, uint32_t now, uint8_t mode, uint16_t yaw)
{
    uint64_t bits = yaw | ((uint64_t)1024U << 11) | ((uint64_t)1024U << 22) |
        ((uint64_t)1024U << 33) | ((uint64_t)mode << 44) | ((uint64_t)2U << 46);
    for (unsigned i = 0; i < 18U; ++i)
    {
        DualRemoteReceiveByte(r, i < 6U ? (uint8_t)(bits >> (8U * i)) : 0U, now);
    }
}

int main(int argc, char **argv)
{
    /* 2 ms deterministic synthetic plant: J=0.02, B=0.05, Pitch load=0.05*cos(theta).
     * These are NOT identified DM4310 or actual gimbal parameters. */
    bool gravity = argc < 3 || atoi(argv[2]) != 0;
    bool feedforward = argc < 4 || atoi(argv[3]) != 0;
    FILE *csv = argc >= 2 ? fopen(argv[1], "w") : NULL;
    assert(argc < 2 || csv != NULL);
    if (csv)
    {
        fputs("time_s,phase,axis,target_rad,reference_rad,measured_rad,target_rate_rad_s,measured_rate_rad_s,torque_nm,saturated,temperature_c,fault,enabled,integral_nm,gravity_nm,control_interval_ms,feedback_sequence\n", csv);
    }
    DualGimbalConfig_s c = TestConfig();
    c.velocity_feedforward = feedforward;
    c.axis[1].servo.gravity = (GimbalGravityConfig_s){.enabled = gravity,
        .gain_nm = 0.05f, .offset_rad = 1.5707963f, .limit_nm = 0.1f};
    DualGimbal_s g;
    assert(DualGimbalInit(&g, &c));
    DualRemoteConfig_s rc = {.deadband = 80.0f / 660.0f, .expo = 0.5f,
        .max_rate_rad_s = {2.0f, 2.0f}, .direction = {1, 1}, .channel = {0, 1}, .timeout_ms = 100U};
    DualRemote_s remote;
    assert(DualRemoteInit(&remote, &rc));
    DmMitConfig_s motor = {.esc_id = 1U, .master_id = 17U, .pmax_rad = 12.5f, .vmax_rad_s = 30.0f,
        .tmax_nm = 10.0f, .motor_torque_limit_nm = 0.5f, .joint_torque_limit_nm = 0.5f,
        .motor_rad_per_joint_rad = 1.0f, .direction = 1, .command_timeout_ms = 10U, .protocol_confirmed = true};
    double angle[2] = {0};
    double rate[2] = {0};
    GimbalVisionTarget_s vision = {.frame = GIMBAL_FRAME_RELATIVE_INERTIAL, .reference_id = 7U,
        .valid_for_ms = 80U, .rate_valid_mask = 3U, .valid = true};
    unsigned running = 0U;
    unsigned outputs = 0U;
    for (uint32_t now = 0U; now <= 10000U; now += 2U)
    {
        double time = now * 0.001;
        uint8_t mode = now < 100U || now >= 9800U ? 2U : now < 2000U ? 1U : 3U;
        uint16_t stick = now >= 200U && now < 600U ? 1350U : now >= 800U && now < 1200U ? 700U : 1024U;
        if (now % 10U == 0U)
        {
            Remote(&remote, now, mode, stick);
            vision.angle_rad[0] = 0.25 * sin(2.0 * time);
            vision.angle_rad[1] = 0.15 * sin(1.5 * time);
            vision.rate_rad_s[0] = (float)(0.5 * cos(2.0 * time));
            vision.rate_rad_s[1] = (float)(0.225 * cos(1.5 * time));
            vision.received_ms = now;
            ++vision.sequence;
        }
        DualGimbalRequest_s request = DualRemoteTake(&remote, now);
        DualGimbalFeedback_s feedback = TestFeedback(now);
        /* Base yaw motion is a disturbance to spatial orientation, not a new target. */
        double base = now >= 4000U ? 0.12 * (1.0 - cos(time - 4.0)) : 0.0;
        double base_rate = now >= 4000U ? 0.12 * sin(time - 4.0) : 0.0;
        for (unsigned i = 0; i < 2U; ++i)
        {
            feedback.angle_rad[i] = angle[i] + (i == 0U ? base : 0.0);
            feedback.rate_rad_s[i] = (float)(rate[i] + (i == 0U ? base_rate : 0.0));
            feedback.mechanical_rad[i] = (float)angle[i];
        }
        bool enabled = DualGimbalStep(&g, &request, &vision, &feedback, now);
        if (now >= 110U && now < 9800U)
        {
            assert(enabled && g.status.fault == 0U);
            ++running;
        }
        if (now >= 9800U)
        {
            assert(!enabled);
        }
        for (unsigned i = 0; i < 2U; ++i)
        {
            motor.esc_id = (uint16_t)(i + 1U);
            motor.master_id = (uint16_t)(i + 17U);
            DmMitFrame_s frame;
            bool encoded = DmMitEncodeTorque(&motor, g.status.axis[i].torque_nm,
                (g.status.enabled_mask & (1U << i)) != 0U, g.status.sample_ms, now, &frame);
            double actual_torque = 0.0;
            if (encoded)
            {
                unsigned raw = ((frame.data[6] & 0xFU) << 8) | frame.data[7];
                actual_torque = ((2.0 * raw) / 4095.0 - 1.0) * motor.tmax_nm;
                assert(fabs(actual_torque) <= 0.5);
                ++outputs;
            }
            else
            {
                assert(frame.length == 0U && g.status.enabled_mask == 0U);
            }
            if (csv)
            {
                double target = mode == 3U ? vision.angle_rad[i] : g.status.reference[i].angle_rad;
                fprintf(csv, "%.3f,%s,%u,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%u,25,%u,%u,%.9f,%.9f,2,%u\n",
                    time, mode == 3U ? "auto" : mode == 1U ? "manual" : "off", i, target,
                    g.status.reference[i].angle_rad, feedback.angle_rad[i], g.status.axis[i].target_rate_rad_s,
                    feedback.rate_rad_s[i], actual_torque, g.status.axis[i].saturated,
                    g.status.fault, enabled, g.status.axis[i].integral_nm, g.status.axis[i].gravity_nm, now / 2U);
            }
            double load = i == 1U ? 0.05 * cos(angle[i]) : 0.0;
            double acceleration = (actual_torque - 0.05 * rate[i] - load) / 0.02;
            rate[i] += acceleration * 0.002;
            angle[i] += rate[i] * 0.002;
            assert(isfinite(angle[i]) && isfinite(rate[i]));
            assert(i != 1U || fabs(angle[i]) < 0.95);
        }
    }
    assert(running > 4000U && outputs > 8000U);
    if (csv)
    {
        assert(fclose(csv) == 0);
    }
    puts("PASS synthetic plant: real DBUS producer -> dual control -> MIT codec; no hardware IO");
    return 0;
}
