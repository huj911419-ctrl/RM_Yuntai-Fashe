#include "virtual_hardware.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static double Number(const char *text, double low, double high)
{
    char *end;
    double value = strtod(text, &end);
    if (*text == '\0' || *end != '\0' || !isfinite(value) || value < low || value > high)
    {
        fprintf(stderr, "Invalid numeric argument: %s\n", text);
        exit(2);
    }
    return value;
}

static bool Named(const char *name, const char *const *names, unsigned count)
{
    for (unsigned i = 0U; i < count; ++i)
    {
        if (strcmp(name, names[i]) == 0)
        {
            return true;
        }
    }
    return false;
}

static void Target(const char *scenario, double t, double frequency, double *yaw, double *pitch, double *rate)
{
    *yaw = *pitch = *rate = 0.0;
    double x = fmax(0.0, t - 4.0);
    if (!strcmp(scenario, "fixed") || (!strcmp(scenario, "step") && t >= 4.0))
    {
        *yaw = 0.3;
        *pitch = 0.2;
    }
    else if (!strcmp(scenario, "ramp"))
    {
        *yaw = fmin(0.6, 0.1 * x);
        *pitch = fmin(0.24, 0.04 * x);
        *rate = x < 6.0 && x > 0.0 ? 0.1 : 0.0;
    }
    else if (!strcmp(scenario, "reverse"))
    {
        *yaw = x < 2.0 ? x * 0.2 : fmax(-0.4, 0.4 - (x - 2.0) * 0.2);
        *pitch = *yaw * 0.5;
        *rate = x < 2.0 ? 0.2 : x < 6.0 ? -0.2 : 0.0;
    }
    else if (!strcmp(scenario, "sine") || !strcmp(scenario, "base") || !strcmp(scenario, "manual"))
    {
        double omega = 6.283185307179586 * frequency;
        double phase = fmax(0.0, t - 3.2);
        *yaw = 0.25 * sin(omega * phase);
        *pitch = 0.15 * sin(omega * phase);
        *rate = 0.25 * omega * cos(omega * phase);
    }
}

int main(int argc, char **argv)
{
    const char *scenario = "sine", *fault = "none", *csv_path = NULL, *summary_path = NULL;
    double frequency = 0.5;
    DualRuntimeConfig_s config = VirtualRuntimeConfig();
    VirtualPlantConfig_s plant = VirtualPlantConfig();
    bool uncommissioned = false;
    for (int i = 1; i < argc; i += 2)
    {
        if (i + 1 >= argc)
        {
            fprintf(stderr, "Usage: virtual_gimbal --scenario sine|fixed|step|ramp|reverse|manual|base --csv FILE --summary FILE [--fault NAME] [--gravity 0|1] [--velocity 0|1] [--acceleration 0|1] [--frequency Hz] [--load factor] [--noise amplitude] [--vision-delay ms] [--feedback-delay ms] [--drop-every N] [--expo 0..1] [--rate rad/s] [--accel rad/s2] [--decel rad/s2] [--seed N]\n");
            return 2;
        }
        const char *key = argv[i], *value = argv[i + 1];
        if (!strcmp(key, "--scenario"))
        {
            scenario = value;
        }
        else if (!strcmp(key, "--fault"))
        {
            fault = value;
        }
        else if (!strcmp(key, "--csv"))
        {
            csv_path = value;
        }
        else if (!strcmp(key, "--summary"))
        {
            summary_path = value;
        }
        else if (!strcmp(key, "--angle-kp"))
        {
            for (unsigned axis = 0U; axis < 2U; ++axis)
            {
                config.control.axis[axis].servo.angle_kp_s = (float)Number(value, 1.0, 20.0);
            }
        }
        else if (!strcmp(key, "--rate-kp") || !strcmp(key, "--rate-ki"))
        {
            for (unsigned axis = 0U; axis < 2U; ++axis)
            {
                if (!strcmp(key, "--rate-kp"))
                {
                    config.control.axis[axis].servo.rate_kp_nm_s = (float)Number(value, 0.01, 2.0);
                }
                else
                {
                    config.control.axis[axis].servo.rate_ki_nm = (float)Number(value, 0, 2.0);
                }
            }
        }
        else if (!strcmp(key, "--remote-delay"))
        {
            plant.remote_delay_ms = (unsigned)Number(value, 0, 100);
        }
        else if (!strcmp(key, "--frequency"))
        {
            frequency = Number(value, 0.05, 3.0);
        }
        else if (!strcmp(key, "--gravity"))
        {
            config.control.axis[1].servo.gravity.enabled = Number(value, 0, 1) != 0;
        }
        else if (!strcmp(key, "--velocity"))
        {
            config.control.velocity_feedforward = Number(value, 0, 1) != 0;
        }
        else if (!strcmp(key, "--acceleration"))
        {
            config.control.acceleration_feedforward = Number(value, 0, 1) != 0;
            config.control.axis[0].servo.inertia_enabled = config.control.acceleration_feedforward;
            config.control.axis[1].servo.inertia_enabled = config.control.acceleration_feedforward;
        }
        else if (!strcmp(key, "--load"))
        {
            double load = Number(value, 0.5, 3.0);
            for (unsigned axis = 0U; axis < 2U; ++axis)
            {
                plant.inertia[axis] *= load;
                plant.damping[axis] *= load;
                plant.coulomb[axis] *= load;
            }
            plant.gravity_nm *= load;
        }
        else if (!strcmp(key, "--noise"))
        {
            plant.gyro_noise_rad_s = Number(value, 0, 0.004);
            plant.accel_noise_m_s2 = plant.gyro_noise_rad_s * 10.0;
        }
        else if (!strcmp(key, "--vision-delay"))
        {
            plant.vision_delay_ms = (unsigned)Number(value, 0, 200);
        }
        else if (!strcmp(key, "--feedback-delay"))
        {
            plant.feedback_delay_ms = (unsigned)Number(value, 0, 100);
        }
        else if (!strcmp(key, "--imu-delay"))
        {
            plant.imu_delay_ms = (unsigned)Number(value, 0, 100);
        }
        else if (!strcmp(key, "--drop-every"))
        {
            plant.drop_every_feedback = plant.drop_every_vision = (unsigned)Number(value, 0, 100);
        }
        else if (!strcmp(key, "--expo"))
        {
            config.remote.expo = (float)Number(value, 0, 1);
        }
        else if (!strcmp(key, "--rate"))
        {
            for (unsigned axis = 0U; axis < 2U; ++axis)
            {
                config.remote.max_rate_rad_s[axis] = config.control.axis[axis].trajectory.max_rate_rad_s = (float)Number(value, 0.2, 3.0);
            }
        }
        else if (!strcmp(key, "--accel") || !strcmp(key, "--decel"))
        {
            for (unsigned axis = 0U; axis < 2U; ++axis)
            {
                float setting = (float)Number(value, 0.5, 20.0);
                if (!strcmp(key, "--accel"))
                {
                    config.control.axis[axis].trajectory.acceleration_rad_s2 = setting;
                }
                else
                {
                    config.control.axis[axis].trajectory.deceleration_rad_s2 = setting;
                }
            }
        }
        else if (!strcmp(key, "--seed"))
        {
            plant.seed = (uint32_t)Number(value, 1, 4294967295.0);
        }
        else if (!strcmp(key, "--observe"))
        {
            config.output_enabled = Number(value, 0, 1) == 0;
        }
        else if (!strcmp(key, "--uncommissioned"))
        {
            uncommissioned = Number(value, 0, 1) != 0;
        }
        else
        {
            fprintf(stderr, "Unknown option %s\n", key);
            return 2;
        }
    }
    const char *scenarios[] = {"fixed", "step", "ramp", "sine", "reverse", "manual", "base", "saturation"};
    const char *faults[] = {"none", "can", "feedback_yaw", "feedback_pitch", "imu", "imu_stale", "remote", "vision",
        "task", "nan", "limit", "motor_error", "hot", "vision_loss", "vision_crc", "reference"};
    if (!Named(scenario, scenarios, sizeof(scenarios) / sizeof(*scenarios)) || !Named(fault, faults, sizeof(faults) / sizeof(*faults)))
    {
        fputs("Unknown scenario/fault\n", stderr);
        return 2;
    }
    if (!strcmp(scenario, "saturation"))
    {
        config.control.axis[0].servo.rate_kp_nm_s = 0.5f;
        config.control.axis[0].servo.torque_limit_nm = 0.2f;
        config.control.axis[0].servo.integral_limit_nm = 0.1f;
    }
    if (!strcmp(fault, "limit"))
    {
        config.control.axis[1].mechanical_min_rad = -0.25f;
        config.control.axis[1].mechanical_max_rad = 0.25f;
        config.control.axis[1].soft_margin_rad = 0.02f;
    }
    if (uncommissioned)
    {
        config.control.hardware_confirmed = false;
        config.drive[0].protocol.protocol_confirmed = false;
    }
    static VirtualHardware_s v;
    bool initialized = VirtualInit(&v, &config, &plant);
    assert(initialized != uncommissioned);
    FILE *csv = csv_path ? fopen(csv_path, "w") : NULL;
    if (csv_path && !csv)
    {
        perror(csv_path);
        return 2;
    }
    if (csv)
    {
        fputs("time_s,phase,axis,target_rad,reference_rad,measured_rad,target_rate_rad_s,measured_rate_rad_s,torque_nm,saturated,temperature_c,fault,enabled,integral_nm,gravity_nm,control_interval_ms,feedback_sequence,estimated_rad,requested_rate_rad_s,motor_on,drive_fault,integral_saturated\n", csv);
    }
    uint8_t sequence = 0U;
    unsigned active = 0U, mode_switches = 0U, saturated = 0U;
    uint32_t first_safe = 0U, fault_union = 0U, drive_fault_union = 0U;
    uint32_t first_motors_off = 0U, operational_fault_union = 0U, no_rearm_samples = 0U;
    double max_torque = 0.0, max_integral = 0.0;
    bool fault_expected = strcmp(fault, "none") != 0;
    uint8_t previous_mode = 2U;
    for (unsigned tick = 0U; tick < 12000U; ++tick)
    {
        unsigned now = v.now_ms;
        double t = now * 0.001, yaw, pitch, yaw_rate;
        Target(scenario, t, frequency, &yaw, &pitch, &yaw_rate);
        uint8_t mode = now < 3000U || now >= 11500U ? 2U : now < 3200U ? 1U : 3U;
        float yaw_stick = 0.0f, pitch_stick = 0.0f;
        if (!strcmp(scenario, "manual"))
        {
            mode = now < 3000U || (now >= 9000U && now < 9500U) || now >= 11500U ? 2U :
                   now >= 7500U && now < 8500U ? 3U : 1U;
            if (now >= 3400U && now < 4000U)
            {
                yaw_stick = 0.18f;
                pitch_stick = 0.15f;
            }
            if (now >= 4500U && now < 5200U)
            {
                yaw_stick = 0.9f;
                pitch_stick = 0.5f;
            }
            if (now >= 5200U && now < 6200U)
            {
                yaw_stick = -0.9f;
                pitch_stick = -0.5f;
            }
            if (now >= 9700U && now < 10000U)
            {
                yaw_stick = -0.2f;
                pitch_stick = 0.2f;
            }
        }
        if (!strcmp(scenario, "saturation") && now >= 4000U)
        {
            yaw = 1.2;
            pitch = 0.0;
            yaw_rate = 0.0;
            v.jam[0] = now < 7000U;
        }
        if (!strcmp(scenario, "base") && now >= 4000U)
        {
            v.base_yaw = 0.3 * (1.0 - cos(t - 4.0));
            v.base_rate = 0.3 * sin(t - 4.0);
        }
        bool window = now >= 6000U && now < 6600U;
        v.tx_fail = window && !strcmp(fault, "can");
        v.feedback_loss[0] = window && !strcmp(fault, "feedback_yaw");
        v.feedback_loss[1] = window && !strcmp(fault, "feedback_pitch");
        v.bmi.fail_io = window && !strcmp(fault, "imu");
        v.imu_freeze = window && !strcmp(fault, "imu_stale");
        v.inject_motor_error = window && !strcmp(fault, "motor_error");
        v.inject_hot = window && !strcmp(fault, "hot");
        v.corrupt_vision = window && !strcmp(fault, "vision_crc");
        v.external_torque[1] = window && !strcmp(fault, "limit") ? 0.8 : 0.0;
        if (now == 6000U && !strcmp(fault, "reference"))
        {
            ++v.imu.reference_id;
        }
        if (fault_expected && now >= 7400U && now < 8200U)
        {
            mode = 2U;
        }
        if (fault_expected && now >= 8200U && now < 8500U)
        {
            mode = 1U;
        }
        if (now % 10U == 0U && !(window && !strcmp(fault, "remote")))
        {
            VirtualRemote(&v, mode, 2U, yaw_stick, pitch_stick);
        }
        if (now % 10U == 0U && !(window && !strcmp(fault, "vision")))
        {
            VirtualVision(&v, sequence++, yaw, pitch, yaw_rate, !(window && !strcmp(fault, "vision_loss")));
        }
        VirtualTick(&v);
        if (fault_expected && v.now_ms >= 6002U && !v.motor[0].enabled && !v.motor[1].enabled && first_motors_off == 0U)
        {
            first_motors_off = v.now_ms;
        }
        if (v.now_ms % 2U != 0U || (window && !strcmp(fault, "task")))
        {
            continue;
        }
        VirtualControl(&v, window && !strcmp(fault, "nan"));
        const DualRuntimeStatus_s *s = &v.runtime.status;
        if (config.output_enabled && !uncommissioned && !fault_expected && mode != 2U &&
            v.now_ms >= 3300U && !(now >= 9500U && now < 9550U))
        {
            operational_fault_union |= s->control.fault;
            assert(s->control.enabled_mask == 3U && s->control.fault == 0U);
        }
        if (mode != previous_mode)
        {
            ++mode_switches;
            previous_mode = mode;
        }
        if (v.now_ms >= 3500U && v.now_ms < 5800U)
        {
            active += s->control.enabled_mask == 3U;
        }
        if (fault_expected && v.now_ms >= 6002U && s->control.enabled_mask == 0U && first_safe == 0U)
        {
            first_safe = v.now_ms;
        }
        if (v.now_ms >= 6002U)
        {
            fault_union |= s->control.fault;
            drive_fault_union |= s->drive_fault[0] | s->drive_fault[1];
        }
        if (fault_expected && v.now_ms >= 6750U && v.now_ms < 7400U)
        {
            assert(s->control.enabled_mask == 0U); /* Restored data never grants enable. */
            assert(!v.motor[0].enabled && !v.motor[1].enabled);
            ++no_rearm_samples;
        }
        for (unsigned axis = 0U; axis < 2U; ++axis)
        {
            double actual_angle = v.motor[axis].angle + (axis == 0U ? v.base_yaw : 0.0);
            double actual_rate = v.motor[axis].rate + (axis == 0U ? v.base_rate : 0.0);
            max_torque = fmax(max_torque, fabs(s->control.axis[axis].torque_nm));
            max_integral = fmax(max_integral, fabs(s->control.axis[axis].integral_nm));
            bool sat = s->control.axis[axis].saturated || v.actuator_saturated[axis];
            saturated += sat;
            assert(isfinite(actual_angle) && fabs(s->control.axis[axis].torque_nm) <= config.control.axis[axis].servo.torque_limit_nm + 1e-6);
            assert(fabs(s->control.axis[axis].integral_nm) <= config.control.axis[axis].servo.integral_limit_nm + 1e-6);
            if (s->control.enabled_mask == 0U)
            {
                assert(s->control.axis[axis].torque_nm == 0.0f);
            }
            if (csv)
            {
                double target = mode == 3U ? (axis == 0U ? yaw : pitch) : s->control.reference[axis].angle_rad;
                fprintf(csv, "%.3f,%s,%u,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%u,%.3f,%u,%u,%.9f,%.9f,%u,%u,%.9f,%.9f,%u,%u,%u\n",
                    v.now_ms * 0.001, mode == 2U ? "off" : mode == 1U ? "manual" : "auto", axis, target,
                    s->control.reference[axis].angle_rad, actual_angle, s->control.axis[axis].target_rate_rad_s,
                    actual_rate, v.motor[axis].torque, sat, v.motor[axis].temperature, s->control.fault,
                    (s->control.enabled_mask & (1U << axis)) != 0U, s->control.axis[axis].integral_nm,
                    s->control.axis[axis].gravity_nm, s->timing.last_interval_ms, v.runtime.drive[axis].feedback_count,
                    axis == 0U ? s->attitude.yaw_unwrapped_rad : s->attitude.pitch_rad,
                    s->remote.rate_rad_s[axis], v.motor[axis].enabled, s->drive_fault[axis],
                    fabs(s->control.axis[axis].integral_nm) >= config.control.axis[axis].servo.integral_limit_nm - 1e-6);
            }
        }
    }
    if (csv)
    {
        assert(fclose(csv) == 0);
    }
    if (config.output_enabled && !uncommissioned)
    {
        if (active < 1000U)
        {
            fprintf(stderr, "Not active: samples=%u fault=%u drives=%u/%u df=%u/%u imu=%u/%u\n", active,
                v.runtime.status.control.fault, v.runtime.drive[0].state, v.runtime.drive[1].state,
                v.runtime.drive[0].fault, v.runtime.drive[1].fault, v.imu.sensor.state, v.imu.attitude.output.state);
            return 1;
        }
        assert(v.torque_frames > 1000U && v.enable_frames >= 2U && v.runtime.status.vision_updates > 100U);
        if (fault_expected)
        {
            assert(first_safe >= 6000U && first_safe <= (!strcmp(fault, "task") ? 6620U : 6500U));
        }
        if (!strcmp(scenario, "saturation"))
        {
            assert(saturated > 100U);
        }
    }
    else
    {
        assert(v.tx_frames == 0U && v.enable_frames == 0U && v.torque_frames == 0U);
    }
    FILE *summary = summary_path ? fopen(summary_path, "w") : stdout;
    assert(summary != NULL);
    fprintf(summary, "{\"kind\":\"simulation\",\"scenario\":\"%s\",\"fault\":\"%s\",\"seed\":%u,\"active_samples\":%u,\"tx_frames\":%u,\"enable_frames\":%u,\"disable_frames\":%u,\"torque_frames\":%u,\"vision_updates\":%u,\"mode_switches\":%u,\"first_safe_ms\":%u,\"fault_union\":%u,\"drive_fault_union\":%u,\"late_cycles\":%u,\"zero_cycles\":%u,\"peak_torque_nm\":%.9f,\"peak_integral_nm\":%.9f,\"saturated_samples\":%u,\"feedback_dropped\":[%u,%u],\"vision_dropped\":%u,\"first_motors_off_ms\":%u,\"operational_fault_union\":%u,\"no_rearm_samples\":%u,\"hardware_validated\":false}\n",
        scenario, fault, plant.seed, active, v.tx_frames, v.enable_frames, v.disable_frames, v.torque_frames,
        v.runtime.status.vision_updates, mode_switches, first_safe, fault_union, drive_fault_union,
        v.runtime.status.timing.late_count, v.runtime.status.timing.zero_interval_count, max_torque, max_integral,
        saturated, v.feedback_dropped[0], v.feedback_dropped[1], v.vision_dropped,
        first_motors_off, operational_fault_union, no_rearm_samples);
    /* Separate operational faults from OFF/initial handshake inhibits. */
    if (summary_path)
    {
        assert(fclose(summary) == 0);
    }
    return 0;
}
