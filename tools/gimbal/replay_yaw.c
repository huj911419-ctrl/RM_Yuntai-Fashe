/* Host-only stdin driver for replay_yaw.py. Exercise the exact firmware C API. */
#include "yaw_velocity_cascade.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

int main(void)
{
    YawVelCascadeConfig_s cfg = YawVelCascadeDefaultBenchConfig();
    int base;
    if (scanf("%f%f%f%f%f%f%f%f%f%d", &cfg.kp_out_s, &cfg.velocity_slew_rad_s2,
              &cfg.notch_freq_hz, &cfg.notch_z_num, &cfg.notch_z_den,
              &cfg.accel_ff_s, &cfg.ref_lpf_tau_s, &cfg.ki_out_s2,
              &cfg.base_rate_lpf_tau_s, &base) != 10 || (base != 0 && base != 1))
    {
        return EXIT_FAILURE;
    }
    cfg.base_rate_feedforward = base != 0;
    YawVelCascade_s ctrl[2];
    for (unsigned i = 0; i < 2; ++i)
    {
        cfg.shape_accel_ff = i != 0;
        if (!YawVelCascadeInit(&ctrl[i], &cfg))
        {
            return EXIT_FAILURE;
        }
    }

    YawVelCascadeFeedback_s fb = {.valid = true};
    YawVelCascadeReference_s ref = {.valid = true};
    int n;
    while ((n = scanf("%lf%f%f%lf%f%f%f%f", &ref.position_rad, &ref.velocity_rad_s,
                      &ref.acceleration_rad_s2, &fb.world_angle_rad, &fb.world_rate_rad_s,
                      &fb.mechanical_rad, &fb.joint_velocity_rad_s, &fb.age_s)) == 8)
    {
        for (unsigned i = 0; i < 2; ++i)
        {
            YawVelCascadeOutput_s out;
            if (YawVelCascadeStep(&ctrl[i], &fb, &ref, 0.002f, &out) != YAW_VC_OK)
            {
                fprintf(stderr, "controller %u fault %d\n", i, (int)out.status);
                return EXIT_FAILURE;
            }
            /* Use the notch output after speed clipping to isolate slew alone. */
            const float raw = cfg.notch_freq_hz > 0.0f ? ctrl[i].notch_y1 : out.unconstrained_velocity_rad_s;
            const float limited = fminf(cfg.velocity_limit_rad_s, fmaxf(-cfg.velocity_limit_rad_s, raw));
            printf("%.9g %.9g %.9g %u%c", out.velocity_cmd_rad_s * 1000.0,
                   (out.feedforward_rad_s - ref.velocity_rad_s) * 1000.0,
                   (out.velocity_cmd_rad_s - limited) * 1000.0,
                   (out.flags & YAW_VC_SLEW_LIMITED) != 0U ? 1U : 0U, i == 0 ? ' ' : '\n');
        }
    }
    return n == EOF && !ferror(stdin) && !ferror(stdout) ? EXIT_SUCCESS : EXIT_FAILURE;
}
