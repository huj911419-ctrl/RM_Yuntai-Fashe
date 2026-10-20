#include "fixtures.h"
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    DualGimbalConfig_s all = TestConfig();
    GimbalServoConfig_s c = all.axis[0].servo;
    c.rate_kp_nm_s = 0.3f; /* Force proportional saturation independently of integral steps. */
    GimbalServo_s s;
    assert(GimbalServoInit(&s, &c));
    GimbalServoInput_s in = {.target_rad = 1.0, .dt_s = 0.002f,
        .minimum_torque_nm = -0.5f, .maximum_torque_nm = 0.5f};
    for (unsigned i = 0; i < 1000U; ++i)
    {
        assert(GimbalServoStep(&s, &in));
        assert(fabsf(s.output.torque_nm) <= 0.5f && fabsf(s.output.integral_nm) <= 0.2f);
    }
    assert(s.output.saturated);
    float held_i = s.output.integral_nm;
    for (unsigned i = 0; i < 1000U; ++i)
    {
        assert(GimbalServoStep(&s, &in));
    }
    assert(s.output.integral_nm == held_i); /* Final saturation cannot keep winding up. */
    GimbalServoReset(&s);
    assert(s.output.integral_nm == 0.0f && s.output.torque_nm == 0.0f);
    c.gravity = (GimbalGravityConfig_s){.enabled = true, .gain_nm = 0.4f, .offset_rad = 1.5707963f, .limit_nm = 0.3f};
    assert(GimbalServoInit(&s, &c));
    in.target_rad = 0.0;
    assert(GimbalServoStep(&s, &in));
    assert(fabsf(s.output.torque_nm - 0.3f) < 0.00001f);
    in.maximum_torque_nm = 0.0f;
    in.target_rad = 0.1;
    for (unsigned i = 0; i < 200U; ++i)
    {
        assert(GimbalServoStep(&s, &in));
        assert(s.output.torque_nm == 0.0f && s.output.integral_nm == 0.0f);
    }
    in.target_rad = -1.0;
    assert(GimbalServoStep(&s, &in) && s.output.torque_nm < 0.0f);
    in.measured_rate_rad_s = NAN;
    assert(!GimbalServoStep(&s, &in) && s.output.torque_nm == 0.0f);
    c.gravity.enabled = false;
    c.feedback_cutoff_hz = 20.0f;
    assert(GimbalServoInit(&s, &c));
    in = (GimbalServoInput_s){.dt_s = 0.002f, .minimum_torque_nm = -0.5f, .maximum_torque_nm = 0.5f};
    assert(GimbalServoStep(&s, &in));
    in.measured_rate_rad_s = 1.0f;
    assert(GimbalServoStep(&s, &in));
    assert(s.output.filtered_rate_rad_s > 0.0f && s.output.filtered_rate_rad_s < 1.0f);
    c.angle_kp_s = NAN;
    assert(!GimbalServoInit(&s, &c));
    c = all.axis[0].servo;
    c.inertia_enabled = true;
    assert(!GimbalServoInit(&s, &c));
    c.inertia_kg_m2 = 0.02f;
    assert(GimbalServoInit(&s, &c));
    in.measured_rate_rad_s = 0.0f;
    in.acceleration_feedforward = true;
    in.reference_accel_rad_s2 = 5.0f;
    assert(GimbalServoStep(&s, &in) && fabsf(s.output.inertia_nm - 0.1f) < 0.00001f);
    in.target_rad = DBL_MAX;
    in.measured_rad = -DBL_MAX;
    assert(!GimbalServoStep(&s, &in) && s.output.torque_nm == 0.0f);

    float x;
    assert(GimbalStickCurve(1.0f, 80.0f / 660.0f, 0.6f, &x) && x == 1.0f);
    assert(GimbalStickCurve(80.0f / 660.0f, 80.0f / 660.0f, 0.6f, &x) && x == 0.0f);
    assert(GimbalStickCurve(0.5f, 0.1f, 1.0f, &x) && x > 0.0f && x < 0.1f);
    assert(!GimbalStickCurve(NAN, 0.1f, 0.0f, &x) && x == 0.0f);
    GimbalTrajectory_s t = {0};
    GimbalTrajectoryConfig_s tc = all.axis[0].trajectory;
    for (unsigned i = 0U; i < 300U; ++i)
    {
        float old = t.rate_rad_s;
        assert(GimbalTrajectoryManual(&t, &tc, 2.0f, t.angle_rad, 0.002f));
        assert(t.rate_rad_s <= 2.0f && t.rate_rad_s - old <= 0.010001f);
    }
    for (unsigned i = 0U; i < 150U; ++i)
    {
        float old = t.rate_rad_s;
        assert(GimbalTrajectoryManual(&t, &tc, 0.0f, t.angle_rad, 0.002f));
        assert(old - t.rate_rad_s <= 0.020001f);
    }
    assert(t.rate_rad_s == 0.0f);
    double held = t.angle_rad;
    assert(GimbalTrajectoryManual(&t, &tc, 0.0f, held - 1.0, 0.002f));
    assert(t.angle_rad == held); /* A disturbance must not move a hold target. */
    for (unsigned i = 0U; i < 400U; ++i)
    {
        assert(GimbalTrajectoryManual(&t, &tc, -2.0f, t.angle_rad, 0.002f));
    }
    assert(t.rate_rad_s == -2.0f);
    puts("PASS servo: final-envelope anti-windup, gravity/inertia, filter, curve, braking and hold");
    return 0;
}
