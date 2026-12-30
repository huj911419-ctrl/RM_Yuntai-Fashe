/** @file gimbal_tune_core.h
 * @brief Bounded, bumpless, pure-C11 RAM parameter tuning for dual-axis gimbal.
 *
 * Strictly HAL/RTOS/vendor free. Only modifies control/trajectory/stick parameters;
 * never modifies torque limits, velocity limits, mechanical limits, output gates,
 * hardware confirmation flags, or drive configs.
 */
#ifndef GIMBAL_TUNE_CORE_H
#define GIMBAL_TUNE_CORE_H

#include "dual_runtime.h"
#include <stdbool.h>
#include <stddef.h>

typedef struct
{
    /* Pitch LQR / ESO / Gravity */
    float p_kp;    /* [1.0, 120.0] Nm/rad */
    float p_kv;    /* [0.05, 10.0] Nm*s/rad */
    float p_ki;    /* [0.0, 60.0] Nm/(rad*s) */
    float p_gcos;  /* [-3.0, 3.0] Nm */
    float p_gsin;  /* [-3.0, 3.0] Nm */
    float p_eso;   /* [0.0, 1.0] compensation gain */
    float p_esobw; /* [5.0, 100.0] rad/s observer bandwidth */
    float p_j;     /* [0.002, 0.50] kg*m^2 */
    float p_b;     /* [0.0, 2.0] Nm*s/rad */
    float p_coul;  /* [0.0, 1.0] Nm */
    float p_slew;  /* [10.0, 500.0] Nm/s */
    float p_cslew; /* [1.0, 80.0] Nm/s */
    float p_vtau;  /* [0.0, 0.05] s */
    bool p_aff;    /* acceleration feedforward enable (0/1) */

    /* Yaw Velocity Cascade */
    float y_kp;    /* [0.5, 30.0] 1/s */
    float y_slew;  /* [5.0, 250.0] rad/s^2 */
    float y_btau;  /* [0.0, 0.10] s base-rate LPF tau */
    bool y_bff;    /* base-rate feedforward enable (0/1) */
    float y_nf;    /* [0.0, 15.0] Hz biquad resonance damper freq (0 bypasses) */
    float y_nzn;   /* [0.05, 1.5] biquad numerator damping */
    float y_nzd;   /* [0.10, 2.5] biquad denominator damping */
    float y_aff;   /* [0.0, 0.20] s trajectory accel feedforward */
    float y_rtau;  /* [0.0, 0.15] s 2-DOF reference pos phase-align LPF tau */
    float y_ki;    /* [0.0, 20.0] 1/s^2 conditional anti-stiction outer integral */

    /* Manual Trajectory & Stick Feel */
    float p_rate;   /* [0.3, 5.0] rad/s */
    float p_acc;    /* [1.0, 80.0] rad/s^2 */
    float p_dec;    /* [1.0, 100.0] rad/s^2 */
    float y_rate;   /* [0.3, 5.2] rad/s */
    float y_acc;    /* [1.0, 80.0] rad/s^2 */
    float y_dec;    /* [1.0, 100.0] rad/s^2 */
    float deadband; /* [0.01, 0.25] normalized */
    float expo;     /* [0.0, 0.90] normalized */
} GimbalTuneParams_s;

/** Extracts currently active tunable parameters from a DualRuntimeConfig_s. */
void GimbalTuneExtract(const DualRuntimeConfig_s *cfg, GimbalTuneParams_s *out);

/** Parses either multiple space-separated `key=val` pairs or a single `key val` pair
 * starting from `base`. Rejects unknown keys, NaN/Inf, trailing garbage, or out-of-range
 * values with a concise message in `err_buf`. */
bool GimbalTuneParseLine(const char *args, const GimbalTuneParams_s *base,
                         GimbalTuneParams_s *out, char *err_buf, size_t err_size);

/** Validates and applies `p` onto a copy of `*cfg` without touching safety/hardware limits. */
bool GimbalTuneApplyToConfig(const GimbalTuneParams_s *p, DualRuntimeConfig_s *cfg,
                             char *err_buf, size_t err_size);

/** Validates and applies `p` in-place to a live DualRuntime_s without resetting
 * controller observer/ready/last_torque history (bumpless update).
 * Zeroes Pitch integral when `p_ki == 0` and ESO compensation when `p_eso == 0`. */
bool GimbalTuneApplyRuntimeBumpless(DualRuntime_s *rt, const GimbalTuneParams_s *p,
                                    char *err_buf, size_t err_size);

#endif /* GIMBAL_TUNE_CORE_H */
