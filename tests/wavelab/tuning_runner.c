/** @file tuning_runner.c
 * @brief Bounded, assumed-model experiments using production control kernels.
 * No HAL, device, CAN or serial IO. This is NOT the complete firmware runtime. */
#include "gimbal_servo.h"
#include "controller.h"
#include <errno.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static float step_s;

float DWT_GetDeltaT(uint32_t *last)
{
    ++*last;
    return step_s;
}

static double Number(const char *text, double low, double high)
{
    char *end;
    errno = 0;
    double value = strtod(text, &end);
    if (errno || end == text || *end || !isfinite(value) || value < low || value > high)
    {
        fputs("invalid bounded simulation argument\n", stderr);
        exit(2);
    }
    return value;
}

int main(int argc, char **argv)
{
    if (argc != 7 && argc != 8)
    {
        fputs("usage: tuning_runner friction|gimbal gain1 gain2 gain3 train|validation duration_s [new.csv]\n", stderr);
        return 2;
    }
    bool gimbal = strcmp(argv[1], "gimbal") == 0;
    if (!gimbal && strcmp(argv[1], "friction") != 0) return 2;
    bool validation = strcmp(argv[5], "validation") == 0;
    if (!validation && strcmp(argv[5], "train") != 0) return 2;
    double a = Number(argv[2], 0.001, gimbal ? 12.0 : 3.0);
    double b = Number(argv[3], gimbal ? 0.001 : 0.0, gimbal ? 1.0 : 3.0);
    double c = Number(argv[4], 0.0, gimbal ? 2.0 : 0.0);
    double duration = Number(argv[6], 8.0, 8.0); /* Fixed experiment; never indefinite. */
    step_s = gimbal ? .002f : .001f;
    unsigned steps = gimbal ? 4000U : 8000U;
    (void)duration;
    FILE *trace = argc == 8 ? fopen(argv[7], "wx") : NULL;
    if (argc == 8 && trace == NULL) return 2;
    if (trace) fputs("time_s,ref,feedback,output,p_term,i_term,d_term,inner_ref,inner_feedback,saturated\n", trace);

    PIDInstance pid;
    PID_Init_Config_s pc = {.Kp = (float)a, .Ki = (float)b, .Kd = 0.f,
        .MaxOut = 1500.f, .IntegralLimit = 1500.f,
        .Improve = PID_Continuous | PID_ConditionalIntegration | PID_Integral_Limit};
    GimbalServo_s servo;
    GimbalServoConfig_s gc = {.angle_kp_s = (float)a, .rate_kp_nm_s = (float)b,
        .rate_ki_nm = (float)c, .integral_limit_nm = .4f, .torque_limit_nm = 1.f,
        .rate_limit_rad_s = 1.f};
    if (gimbal) { if (!GimbalServoInit(&servo, &gc)) return 2; }
    else PIDInit(&pid, &pc);

    double position = 0., rate = 0., reference = 0.;
    double positions[8] = {0.}, rates[8] = {0.};
    double squared = 0., peak = 0., overshoot = 0., peak_output = 0.;
    double final_error_squared = 0.;
    unsigned samples = 0U, saturated = 0U, tail_samples = 0U;
    unsigned delay = validation ? (gimbal ? 2U : 5U) : 0U;
    for (unsigned i = 0U; i < steps; ++i)
    {
        double time = (double)i * (gimbal ? .002 : .001);
        double target, direction;
        if (time < .5) { target = 0.; direction = 1.; }
        else if (time < 3.) { target = gimbal ? .2 : 500.; direction = 1.; }
        else if (time < 5.5) { target = gimbal ? -.1 : 1000.; direction = gimbal ? -1. : 1.; }
        else { target = gimbal ? .1 : 500.; direction = gimbal ? 1. : -1.; }
        if (gimbal) reference = target;
        else
        {
            double change = 500. * step_s;
            reference += fmax(-change, fmin(change, target - reference));
        }
        positions[i % 8U] = position;
        rates[i % 8U] = rate;
        unsigned previous = i >= delay ? (i - delay) % 8U : 0U;
        double observed_position = positions[previous];
        double observed_rate = rates[previous];
        if (validation) observed_rate += (gimbal ? .003 : .08) * sin(time * 113.);
        double output, p, integral, feedback, inner_ref, inner_feedback;
        bool at_limit;
        if (gimbal)
        {
            GimbalServoInput_s in = {.target_rad = reference, .measured_rad = observed_position,
                .measured_rate_rad_s = (float)observed_rate, .dt_s = step_s,
                .minimum_torque_nm = -1.f, .maximum_torque_nm = 1.f};
            if (!GimbalServoStep(&servo, &in)) { if (trace) fclose(trace); return 3; }
            output = servo.output.torque_nm;
            integral = servo.output.integral_nm;
            p = servo.output.feedback_nm - integral;
            inner_ref = servo.output.target_rate_rad_s;
            inner_feedback = servo.output.filtered_rate_rad_s;
            feedback = observed_position;
            at_limit = servo.output.saturated;
        }
        else
        {
            feedback = observed_rate * 60. / 6.283185307179586;
            output = PIDCalculate(&pid, (float)(feedback * 6.), (float)(reference * 6.));
            p = pid.Pout;
            integral = pid.Iout;
            inner_ref = reference;
            inner_feedback = feedback;
            at_limit = fabs(output) >= 1499.999;
        }
        if (!isfinite(output) || !isfinite(feedback) || !isfinite(rate))
        { if (trace) fclose(trace); return 3; }
        double error = reference - feedback;
        if (time >= .5)
        {
            squared += error * error;
            peak = fmax(peak, fabs(error));
            overshoot = fmax(overshoot, (feedback - target) * direction);
            peak_output = fmax(peak_output, fabs(output));
            ++samples;
            saturated += at_limit;
            if ((time >= 2.5 && time < 3.) || (time >= 5. && time < 5.5) || time >= 7.5)
            { final_error_squared += error * error; ++tail_samples; }
        }
        if (trace) fprintf(trace, "%.6f,%.9g,%.9g,%.9g,%.9g,%.9g,0,%.9g,%.9g,%u\n",
            time, reference, feedback, output, p, integral, inner_ref, inner_feedback, at_limit ? 1U : 0U);
        /* Fixed assumed plants, not identified M3508/DM4310 models. */
        double inertia = (gimbal ? .02 : .0002) * (validation ? 1.8 : 1.);
        double damping = gimbal ? .08 : .00008;
        double coulomb = gimbal ? .008 : .004;
        double torque = gimbal ? output : output * .0001;
        double disturbance = validation && time >= 4. && time < 4.1 ? (gimbal ? .04 : .015) : 0.;
        double accel = (torque - damping * rate - coulomb * tanh(rate / .1) - disturbance) / inertia;
        rate += accel * step_s;
        position += rate * step_s;
    }
    if (trace && fclose(trace) != 0) return 2;
    if (!samples || !tail_samples) return 3;
    printf("{\"synthetic\":true,\"hardware_io\":false,\"profile\":\"%s\",\"scenario\":\"%s\","
        "\"samples\":%u,\"duration_s\":8,\"rmse\":%.12g,\"peak_error\":%.12g,"
        "\"overshoot\":%.12g,\"tail_rmse\":%.12g,\"saturation_ratio\":%.12g,\"peak_output\":%.12g}\n",
        argv[1], argv[5], samples, sqrt(squared / samples), peak, overshoot,
        sqrt(final_error_squared / tail_samples), (double)saturated / samples, peak_output);
    return 0;
}
