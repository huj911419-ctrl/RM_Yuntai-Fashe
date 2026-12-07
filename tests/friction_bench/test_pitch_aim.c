#include "pitch_aim_config.h"
#include "pitch_aim_core.h"
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static PitchAimCoreConfig_s ValidConfig(bool output_enabled)
{
    PitchAimCoreConfig_s c = {
        .controller = {
            .control = {
                .inertia_kg_m2 = PITCH_AIM_INERTIA_KG_M2,
                .damping_nm_s_rad = PITCH_AIM_DAMPING_NM_S_RAD,
                .k_position = PITCH_AIM_K_POSITION,
                .k_velocity = PITCH_AIM_K_VELOCITY,
                .k_integral = PITCH_AIM_K_INTEGRAL,
                .integral_limit_nm = PITCH_AIM_INTEGRAL_LIMIT_NM,
                .antiwindup_rate_s = PITCH_AIM_ANTIWINDUP_RATE_S,
                .coulomb_nm = PITCH_AIM_COULOMB_NM,
                .coulomb_velocity_rad_s = PITCH_AIM_COULOMB_VELOCITY_RAD_S,
                .eso_bandwidth_rad_s = PITCH_AIM_ESO_BANDWIDTH_RAD_S,
                .eso_gain = PITCH_AIM_ESO_GAIN,
                .disturbance_limit_nm = PITCH_AIM_DISTURBANCE_LIMIT_NM,
                .compensation_limit_nm = PITCH_AIM_COMPENSATION_LIMIT_NM,
                .compensation_slew_nm_s = PITCH_AIM_COMPENSATION_SLEW_NM_S,
                .torque_limit_nm = PITCH_AIM_TORQUE_LIMIT_NM,
                .torque_slew_nm_s = PITCH_AIM_TORQUE_SLEW_NM_S,
                .dt_min_s = 0.0005f,
                .dt_max_s = (float)PITCH_AIM_MAX_STEP_MS / 1000.0f,
                .feedback_timeout_s = (float)PITCH_AIM_FEEDBACK_TIMEOUT_MS / 1000.0f,
                .reference_timeout_s = 0.10f,
                .position_min_rad = -FLT_MAX,
                .position_max_rad = FLT_MAX,
                .velocity_limit_rad_s = PITCH_AIM_MAX_MEASURED_RATE_RAD_S,
                .tracking_error_limit_rad = PITCH_AIM_MAX_TRACKING_ERROR_RAD,
                .velocity_error_filter_tau_s = 0.0f,
            },
            .pitch_enabled = true,
            .gravity_cos_nm = 0.0f,
            .gravity_sin_nm = 0.0f,
            .joint_min_rad = -0.50f,
            .joint_max_rad = 0.50f,
            .joint_margin_rad = 0.03f,
        },
        .trajectory = {
            .max_rate_rad_s = PITCH_AIM_MAX_RATE_RAD_S,
            .acceleration_rad_s2 = PITCH_AIM_ACCEL_RAD_S2,
            .deceleration_rad_s2 = PITCH_AIM_DECEL_RAD_S2,
            .tracking_window_rad = PITCH_AIM_TRACKING_WINDOW_RAD,
        },
        .stick_deadband = PITCH_AIM_STICK_DEADBAND,
        .stick_expo = PITCH_AIM_STICK_EXPO,
        .stick_direction = PITCH_AIM_STICK_DIRECTION,
        .max_measured_rate_rad_s = PITCH_AIM_MAX_MEASURED_RATE_RAD_S,
        .max_temperature_c = PITCH_AIM_TEMPERATURE_C,
        .max_tracking_error_rad = PITCH_AIM_MAX_TRACKING_ERROR_RAD,
        .arm_dwell_ms = 300U,
        .max_step_ms = 10U,
        .feedback_timeout_ms = 100U,
        .output_enabled = output_enabled,
    };
    return c;
}

static PitchAimInput_s HealthyStopInput(uint32_t now_ms, float joint_rad, bool running)
{
    PitchAimInput_s in = {
        .joint_rad = joint_rad,
        .joint_rate_rad_s = 0.0f,
        .temperature_c = 35.0f,
        .motor_ms = now_ms,
        .feedback_valid = true,
        .drive_available = true,
        .drive_running = running,
        .stick_raw = 0.0f,
        .remote_online = true,
        .s1_is_stop = true,
    };
    return in;
}

static void ArmWithDwell(PitchAimCore_s *core, uint32_t *t, float joint_rad)
{
    PitchAimOutput_s out = {0};
    for (unsigned step = 0U; step < 310U; ++step)
    {
        *t += 1U;
        PitchAimInput_s in = HealthyStopInput(*t, joint_rad, false);
        PitchAimCoreStep(core, &in, *t, &out);
        if (out.enable)
        {
            break;
        }
    }
    assert(out.enable);
    assert(out.state == PITCH_AIM_STARTING);
    assert(out.torque_nm == 0.0f);
}

static void TestObservationDisabled(void)
{
    PitchAimCore_s core;
    PitchAimCoreConfig_s cfg = ValidConfig(false);
    assert(PitchAimCoreInit(&core, &cfg));
    uint32_t t = 100U;
    PitchAimOutput_s out = {0};
    for (unsigned i = 0U; i < 400U; ++i)
    {
        t += 1U;
        PitchAimInput_s in = HealthyStopInput(t, 0.0f, true);
        PitchAimCoreStep(&core, &in, t, &out);
        assert(!out.enable);
        assert(out.torque_nm == 0.0f);
        assert(out.state == PITCH_AIM_DISARMED);
    }
}

static void TestPlaceholderLimitsFailClosed(void)
{
    PitchAimCore_s core;
    PitchAimCoreConfig_s cfg = ValidConfig(true);
    cfg.controller.joint_min_rad = 0.0f;
    cfg.controller.joint_max_rad = 0.0f;
    assert(!PitchAimCoreInit(&core, &cfg));
    uint32_t t = 100U;
    PitchAimOutput_s out = {0};
    for (unsigned i = 0U; i < 400U; ++i)
    {
        t += 1U;
        PitchAimInput_s in = HealthyStopInput(t, 0.0f, true);
        PitchAimCoreStep(&core, &in, t, &out);
        assert(!out.enable);
        assert(out.torque_nm == 0.0f);
        assert((out.fault & PITCH_AIM_FAULT_CONFIG) != 0U);
    }
}

static void TestArmingDwellAndInterruption(void)
{
    PitchAimCore_s core;
    PitchAimCoreConfig_s cfg = ValidConfig(true);
    assert(PitchAimCoreInit(&core, &cfg));
    uint32_t t = 100U;
    PitchAimOutput_s out = {0};

    for (unsigned i = 0U; i < 200U; ++i)
    {
        t += 1U;
        PitchAimInput_s in = HealthyStopInput(t, 0.0f, false);
        PitchAimCoreStep(&core, &in, t, &out);
        assert(!out.enable);
        if (i > 0U)
        {
            assert(out.arm_dwell_ms > 0U);
        }
    }
    /* Moving stick off center must reset dwell. */
    t += 1U;
    PitchAimInput_s moved = HealthyStopInput(t, 0.0f, false);
    moved.stick_raw = 0.5f;
    PitchAimCoreStep(&core, &moved, t, &out);
    assert(!out.enable);
    assert(out.arm_dwell_ms == 0U);
    assert(!out.stick_centered);

    /* Leaving S1 STOP must also keep dwell at 0. */
    t += 1U;
    PitchAimInput_s not_stop = HealthyStopInput(t, 0.0f, false);
    not_stop.s1_is_stop = false;
    PitchAimCoreStep(&core, &not_stop, t, &out);
    assert(!out.enable);
    assert(out.arm_dwell_ms == 0U);

    /* Fresh 300 ms centered S1 STOP arms cleanly. */
    ArmWithDwell(&core, &t, 0.0f);
}

static void TestTrackHoldAndFrictionGearIndependence(void)
{
    PitchAimCore_s core;
    PitchAimCoreConfig_s cfg = ValidConfig(true);
    assert(PitchAimCoreInit(&core, &cfg));
    uint32_t t = 1000U;
    ArmWithDwell(&core, &t, 0.0f);

    /* Handshake still STARTING: zero torque. */
    PitchAimOutput_s out = {0};
    t += 1U;
    PitchAimInput_s in = HealthyStopInput(t, 0.0f, false);
    PitchAimCoreStep(&core, &in, t, &out);
    assert(out.enable);
    assert(out.state == PITCH_AIM_STARTING);
    assert(out.torque_nm == 0.0f);

    /* First drive_running step is YAW_WARMUP -> zero torque. */
    t += 1U;
    in = HealthyStopInput(t, 0.0f, true);
    PitchAimCoreStep(&core, &in, t, &out);
    assert(out.enable);
    assert(out.state == PITCH_AIM_ACTIVE);
    assert(out.torque_nm == 0.0f);

    /* S1 moves to friction run (s1_is_stop=false) and CH1 pushes up: Pitch stays armed and drives upward. */
    float pos = 0.0f;
    float vel = 0.0f;
    for (unsigned i = 0U; i < 200U; ++i)
    {
        t += 1U;
        in = HealthyStopInput(t, pos, true);
        in.s1_is_stop = false;
        in.stick_raw = 0.8f;
        in.joint_rate_rad_s = vel;
        PitchAimCoreStep(&core, &in, t, &out);
        assert(out.enable);
        assert(out.state == PITCH_AIM_ACTIVE);
        float acc = (out.torque_nm - 0.02f * vel) / 0.02f;
        vel += acc * 0.001f;
        pos += vel * 0.001f;
    }
    assert(out.target_rad > 0.05f);
    assert(pos > 0.02f);

    /* Release CH1 back to center: Pitch settles and holds near the achieved target. */
    for (unsigned i = 0U; i < 800U; ++i)
    {
        t += 1U;
        in = HealthyStopInput(t, pos, true);
        in.s1_is_stop = false;
        in.stick_raw = 0.0f;
        in.joint_rate_rad_s = vel;
        PitchAimCoreStep(&core, &in, t, &out);
        assert(out.enable);
        float acc = (out.torque_nm - 0.02f * vel) / 0.02f;
        vel += acc * 0.001f;
        pos += vel * 0.001f;
    }
    assert(fabsf(out.target_rad - pos) < 0.02f);
    assert(fabsf(vel) < 0.05f);
}

static void TestSoftMarginAndHardLimits(void)
{
    PitchAimCore_s core;
    PitchAimCoreConfig_s cfg = ValidConfig(true);
    assert(PitchAimCoreInit(&core, &cfg));
    uint32_t t = 500U;

    /* Barrel resting in lower soft margin (-0.48 rad inside (-0.50, -0.47]) must arm cleanly. */
    ArmWithDwell(&core, &t, -0.48f);

    PitchAimOutput_s out = {0};
    t += 1U;
    PitchAimInput_s in = HealthyStopInput(t, -0.48f, true);
    PitchAimCoreStep(&core, &in, t, &out);
    assert(out.enable);
    assert(out.torque_nm == 0.0f); /* Warmup */
    assert(out.target_rad >= -0.47f - 1e-5f);

    /* Next step: positive lifting torque allowed, pushing down clamps out negative torque. */
    t += 1U;
    in = HealthyStopInput(t, -0.48f, true);
    PitchAimCoreStep(&core, &in, t, &out);
    assert(out.enable);
    assert(out.torque_nm > 0.0f);

    /* Pushing stick downward while inside lower soft margin produces >= 0 torque. */
    t += 1U;
    in = HealthyStopInput(t, -0.48f, true);
    in.stick_raw = -1.0f;
    PitchAimCoreStep(&core, &in, t, &out);
    assert(out.enable);
    assert(out.torque_nm >= 0.0f);

    /* Exceeding hard mechanical limit latches PITCH_AIM_FAULT_LIMIT and disarms. */
    t += 1U;
    in = HealthyStopInput(t, -0.501f, true);
    PitchAimCoreStep(&core, &in, t, &out);
    assert(!out.enable);
    assert(out.state == PITCH_AIM_FAULT);
    assert((out.fault & PITCH_AIM_FAULT_LIMIT) != 0U);
}

static void TestFaultsAndUsbInhibit(void)
{
    PitchAimCore_s core;
    PitchAimCoreConfig_s cfg = ValidConfig(true);
    assert(PitchAimCoreInit(&core, &cfg));
    uint32_t t = 200U;
    ArmWithDwell(&core, &t, 0.0f);

    PitchAimOutput_s out = {0};
    t += 1U;
    PitchAimInput_s in = HealthyStopInput(t, 0.0f, true);
    PitchAimCoreStep(&core, &in, t, &out);
    assert(out.enable);

    /* Remote drop disarms and latches PITCH_AIM_FAULT_REMOTE. */
    t += 1U;
    in = HealthyStopInput(t, 0.0f, true);
    in.remote_online = false;
    PitchAimCoreStep(&core, &in, t, &out);
    assert(!out.enable);
    assert((out.fault & PITCH_AIM_FAULT_REMOTE) != 0U);

    /* Recovering remote without full dwell stays disarmed; full dwell re-arms. */
    t += 1U;
    in = HealthyStopInput(t, 0.0f, false);
    PitchAimCoreStep(&core, &in, t, &out);
    assert(!out.enable);
    ArmWithDwell(&core, &t, 0.0f);

    /* USB inhibit latches and blocks re-arm even under healthy S1 STOP + centered. */
    PitchAimCoreInhibit(&core, PITCH_AIM_FAULT_USB_OFF, true);
    for (unsigned i = 0U; i < 350U; ++i)
    {
        t += 1U;
        in = HealthyStopInput(t, 0.0f, false);
        PitchAimCoreStep(&core, &in, t, &out);
        assert(!out.enable);
        assert(out.usb_inhibited);
    }
    PitchAimCoreClearUsbInhibit(&core);
    t += 1U;
    in = HealthyStopInput(t, 0.0f, false);
    PitchAimCoreStep(&core, &in, t, &out);
    assert(!out.enable);
    ArmWithDwell(&core, &t, 0.0f);
}

static void TestGainValidation(void)
{
    PitchAimCore_s core;
    PitchAimCoreConfig_s cfg = ValidConfig(true);
    assert(PitchAimCoreInit(&core, &cfg));
    uint32_t t = 100U;

    /* Valid gain update while disarmed succeeds. */
    PitchAimGains_s good = {.k_position = 2.5f, .k_velocity = 0.25f, .k_integral = 0.1f, .gravity_cos_nm = 0.2f, .gravity_sin_nm = 0.0f};
    assert(PitchAimCoreSetGains(&core, &good));

    /* Unstable integral (damping + kv)*kp <= J*ki is rejected. */
    PitchAimGains_s unstable = {.k_position = 0.5f, .k_velocity = 0.0f, .k_integral = 10.0f, .gravity_cos_nm = 0.0f, .gravity_sin_nm = 0.0f};
    assert(!PitchAimCoreSetGains(&core, &unstable));

    /* Armed gain change is rejected. */
    ArmWithDwell(&core, &t, 0.0f);
    assert(!PitchAimCoreSetGains(&core, &good));
}

static void TestUsbTargetLease(void)
{
    PitchAimCore_s core;
    PitchAimCoreConfig_s cfg = ValidConfig(true);
    assert(PitchAimCoreInit(&core, &cfg));
    uint32_t t = 100U;
    PitchAimOutput_s out = {0};

    /* Out-of-bounds USB target faults without enabling. */
    t += 1U;
    PitchAimInput_s oob = HealthyStopInput(t, 0.0f, false);
    oob.remote_online = false;
    oob.s1_is_stop = false;
    oob.usb_target_active = true;
    oob.usb_target_rad = 0.60f; /* outside [-0.47, 0.47] */
    PitchAimCoreStep(&core, &oob, t, &out);
    assert(!out.enable);
    assert((out.active_fault & PITCH_AIM_FAULT_LIMIT) != 0U);

    /* Valid USB target arms immediately without remote. */
    t += 1U;
    PitchAimInput_s in = HealthyStopInput(t, -0.30f, false);
    in.remote_online = false;
    in.s1_is_stop = false;
    in.usb_target_active = true;
    in.usb_target_rad = 0.10f;
    PitchAimCoreStep(&core, &in, t, &out);
    assert(out.enable);
    assert(out.usb_mode);
    assert(out.state == PITCH_AIM_STARTING);

    /* First drive_running tick is warmup (0 Nm), subsequent ticks track toward 0.10 rad. */
    t += 1U;
    in = HealthyStopInput(t, -0.30f, true);
    in.remote_online = false;
    in.s1_is_stop = false;
    in.usb_target_active = true;
    in.usb_target_rad = 0.10f;
    PitchAimCoreStep(&core, &in, t, &out);
    assert(out.enable);
    assert(out.usb_mode);
    assert(out.torque_nm == 0.0f);

    float pos = -0.30f;
    float vel = 0.0f;
    for (unsigned i = 0U; i < 600U; ++i)
    {
        t += 1U;
        in = HealthyStopInput(t, pos, true);
        in.remote_online = false;
        in.s1_is_stop = false;
        in.usb_target_active = true;
        in.usb_target_rad = 0.10f;
        in.joint_rate_rad_s = vel;
        PitchAimCoreStep(&core, &in, t, &out);
        assert(out.enable);
        assert(out.usb_mode);
        float acc = (out.torque_nm - 0.02f * vel) / 0.02f;
        vel += acc * 0.001f;
        pos += vel * 0.001f;
    }
    assert(fabsf(pos - 0.10f) < 0.05f);

    /* Lease expiration cleanly disarms without latching a fault. */
    t += 1U;
    in = HealthyStopInput(t, pos, true);
    in.remote_online = false;
    in.s1_is_stop = false;
    in.usb_target_active = false;
    PitchAimCoreStep(&core, &in, t, &out);
    assert(!out.enable);
    assert(!out.usb_mode);
    assert(out.state == PITCH_AIM_DISARMED);
    assert(out.fault == 0U);

    /* Re-arm via USB then immediately disarm on PitchAimCoreInhibit (pitch off). */
    t += 1U;
    in.usb_target_active = true;
    in.usb_target_rad = 0.10f;
    PitchAimCoreStep(&core, &in, t, &out);
    assert(out.enable);
    PitchAimCoreInhibit(&core, PITCH_AIM_FAULT_USB_OFF, true);
    t += 1U;
    PitchAimCoreStep(&core, &in, t, &out);
    assert(!out.enable);
    assert(out.usb_inhibited);
}

int main(void)
{
    TestObservationDisabled();
    TestPlaceholderLimitsFailClosed();
    TestArmingDwellAndInterruption();
    TestTrackHoldAndFrictionGearIndependence();
    TestSoftMarginAndHardLimits();
    TestFaultsAndUsbInhibit();
    TestGainValidation();
    TestUsbTargetLease();
    printf("test_pitch_aim: all assertions passed\n");
    return 0;
}
