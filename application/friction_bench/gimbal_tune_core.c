/** @file gimbal_tune_core.c
 * @brief Bounded, bumpless, pure-C11 RAM parameter tuning for dual-axis gimbal. */
#include "gimbal_tune_core.h"

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void SetErr(char *buf, size_t size, const char *fmt, ...)
{
    if (buf == NULL || size == 0U)
    {
        return;
    }
    va_list ap;
    va_start(ap, fmt);
    (void)vsnprintf(buf, size, fmt, ap);
    va_end(ap);
}

static bool InRange(float v, float lo, float hi)
{
    return isfinite(v) && v >= lo && v <= hi;
}

static bool ParseFloatToken(const char *s, float *out)
{
    if (s == NULL || *s == '\0')
    {
        return false;
    }
    errno = 0;
    char *end = NULL;
    double d = strtod(s, &end);
    if (end == s || *end != '\0' || errno == ERANGE || !isfinite(d))
    {
        return false;
    }
    float f = (float)d;
    if (!isfinite(f))
    {
        return false;
    }
    *out = f;
    return true;
}

static bool ParseBoolToken(const char *s, bool *out)
{
    if (s == NULL)
    {
        return false;
    }
    if (strcmp(s, "0") == 0)
    {
        *out = false;
        return true;
    }
    if (strcmp(s, "1") == 0)
    {
        *out = true;
        return true;
    }
    return false;
}

static bool SetField(GimbalTuneParams_s *p, const char *key, const char *val,
                     char *err_buf, size_t err_size)
{
    if (strcmp(key, "p_aff") == 0 || strcmp(key, "y_bff") == 0)
    {
        bool b = false;
        if (!ParseBoolToken(val, &b))
        {
            SetErr(err_buf, err_size, "%s expects 0 or 1", key);
            return false;
        }
        if (strcmp(key, "p_aff") == 0) p->p_aff = b;
        else p->y_bff = b;
        return true;
    }

    float v = 0.0f;
    if (!ParseFloatToken(val, &v))
    {
        SetErr(err_buf, err_size, "bad number for %s", key);
        return false;
    }

    typedef struct
    {
        const char *name;
        float *ptr;
        float lo;
        float hi;
    } FieldSpec_s;

    const FieldSpec_s specs[] = {
        {"p_kp",     &p->p_kp,     1.0f,   120.0f},
        {"p_kv",     &p->p_kv,     0.05f,  10.0f},
        {"p_ki",     &p->p_ki,     0.0f,   60.0f},
        {"p_gcos",   &p->p_gcos,   -3.0f,  3.0f},
        {"p_gsin",   &p->p_gsin,   -3.0f,  3.0f},
        {"p_eso",    &p->p_eso,    0.0f,   1.0f},
        {"p_esobw",  &p->p_esobw,  5.0f,   100.0f},
        {"p_j",      &p->p_j,      0.002f, 0.50f},
        {"p_b",      &p->p_b,      0.0f,   2.0f},
        {"p_coul",   &p->p_coul,   0.0f,   1.0f},
        {"p_slew",   &p->p_slew,   10.0f,  500.0f},
        {"p_cslew",  &p->p_cslew,  1.0f,   80.0f},
        {"p_vtau",   &p->p_vtau,   0.0f,   0.05f},
        {"y_kp",     &p->y_kp,     0.5f,   30.0f},
        {"y_slew",   &p->y_slew,   5.0f,   250.0f},
        {"y_btau",   &p->y_btau,   0.0f,   0.10f},
        {"y_nf",     &p->y_nf,     0.0f,   15.0f},
        {"y_nzn",    &p->y_nzn,    0.05f,  1.5f},
        {"y_nzd",    &p->y_nzd,    0.10f,  2.5f},
        {"y_aff",    &p->y_aff,    0.0f,   0.20f},
        {"y_rtau",   &p->y_rtau,   0.0f,   0.15f},
        {"y_ki",     &p->y_ki,     0.0f,   20.0f},
        {"p_rate",   &p->p_rate,   0.3f,   5.0f},
        {"p_acc",    &p->p_acc,    1.0f,   80.0f},
        {"p_dec",    &p->p_dec,    1.0f,   100.0f},
        {"y_rate",   &p->y_rate,   0.3f,   5.2f},
        {"y_acc",    &p->y_acc,    1.0f,   80.0f},
        {"y_dec",    &p->y_dec,    1.0f,   100.0f},
        {"deadband", &p->deadband, 0.01f,  0.25f},
        {"expo",     &p->expo,     0.0f,   0.90f},
    };

    for (size_t i = 0U; i < sizeof(specs) / sizeof(specs[0]); ++i)
    {
        if (strcmp(key, specs[i].name) == 0)
        {
            if (!InRange(v, specs[i].lo, specs[i].hi))
            {
                SetErr(err_buf, err_size, "%s out of range", key);
                return false;
            }
            *specs[i].ptr = v;
            return true;
        }
    }

    SetErr(err_buf, err_size, "unknown key %s", key);
    return false;
}

static bool ValidateParamBounds(const GimbalTuneParams_s *p, char *err_buf, size_t err_size)
{
    if (!InRange(p->p_kp, 1.0f, 120.0f) ||
        !InRange(p->p_kv, 0.05f, 10.0f) ||
        !InRange(p->p_ki, 0.0f, 60.0f) ||
        !InRange(p->p_gcos, -3.0f, 3.0f) ||
        !InRange(p->p_gsin, -3.0f, 3.0f) ||
        !InRange(p->p_eso, 0.0f, 1.0f) ||
        !InRange(p->p_esobw, 5.0f, 100.0f) ||
        !InRange(p->p_j, 0.002f, 0.50f) ||
        !InRange(p->p_b, 0.0f, 2.0f) ||
        !InRange(p->p_coul, 0.0f, 1.0f) ||
        !InRange(p->p_slew, 10.0f, 500.0f) ||
        !InRange(p->p_cslew, 1.0f, 80.0f) ||
        !InRange(p->p_vtau, 0.0f, 0.05f) ||
        !InRange(p->y_kp, 0.5f, 30.0f) ||
        !InRange(p->y_slew, 5.0f, 250.0f) ||
        !InRange(p->y_btau, 0.0f, 0.10f) ||
        !InRange(p->y_nf, 0.0f, 15.0f) ||
        !InRange(p->y_nzn, 0.05f, 1.5f) ||
        !InRange(p->y_nzd, 0.10f, 2.5f) ||
        !InRange(p->y_aff, 0.0f, 0.20f) ||
        !InRange(p->y_rtau, 0.0f, 0.15f) ||
        !InRange(p->y_ki, 0.0f, 20.0f) ||
        !InRange(p->p_rate, 0.3f, 5.0f) ||
        !InRange(p->p_acc, 1.0f, 80.0f) ||
        !InRange(p->p_dec, 1.0f, 100.0f) ||
        !InRange(p->y_rate, 0.3f, 5.2f) ||
        !InRange(p->y_acc, 1.0f, 80.0f) ||
        !InRange(p->y_dec, 1.0f, 100.0f) ||
        !InRange(p->deadband, 0.01f, 0.25f) ||
        !InRange(p->expo, 0.0f, 0.90f))
    {
        SetErr(err_buf, err_size, "parameter out of bounds");
        return false;
    }
    return true;
}

void GimbalTuneExtract(const DualRuntimeConfig_s *cfg, GimbalTuneParams_s *out)
{
    if (cfg == NULL || out == NULL)
    {
        return;
    }
    const DualGimbalAxisConfig_s *p = &cfg->control.axis[GIMBAL_PITCH];
    const DualGimbalAxisConfig_s *y = &cfg->control.axis[GIMBAL_YAW];
    const YawVelCascadeConfig_s *yc = &cfg->control.yaw_velocity;

    *out = (GimbalTuneParams_s){
        .p_kp = p->lqr.k_position,
        .p_kv = p->lqr.k_velocity,
        .p_ki = p->lqr.k_integral,
        .p_gcos = p->gravity_cos_nm,
        .p_gsin = p->gravity_sin_nm,
        .p_eso = p->lqr.eso_gain,
        .p_esobw = p->lqr.eso_bandwidth_rad_s,
        .p_j = p->lqr.inertia_kg_m2,
        .p_b = p->lqr.damping_nm_s_rad,
        .p_coul = p->lqr.coulomb_nm,
        .p_slew = p->lqr.torque_slew_nm_s,
        .p_cslew = p->lqr.compensation_slew_nm_s,
        .p_vtau = p->lqr.velocity_error_filter_tau_s,
        .p_aff = cfg->control.acceleration_feedforward,

        .y_kp = yc->kp_out_s,
        .y_slew = yc->velocity_slew_rad_s2,
        .y_btau = yc->base_rate_lpf_tau_s,
        .y_bff = yc->base_rate_feedforward,
        .y_nf = yc->notch_freq_hz,
        .y_nzn = yc->notch_z_num > 0.0f ? yc->notch_z_num : 0.25f,
        .y_nzd = yc->notch_z_den > 0.0f ? yc->notch_z_den : 0.95f,
        .y_aff = yc->accel_ff_s,
        .y_rtau = yc->ref_lpf_tau_s,
        .y_ki = yc->ki_out_s2,

        .p_rate = p->trajectory.max_rate_rad_s,
        .p_acc = p->trajectory.acceleration_rad_s2,
        .p_dec = p->trajectory.deceleration_rad_s2,
        .y_rate = y->trajectory.max_rate_rad_s,
        .y_acc = y->trajectory.acceleration_rad_s2,
        .y_dec = y->trajectory.deceleration_rad_s2,
        .deadband = cfg->remote.deadband,
        .expo = cfg->remote.expo,
    };
}

bool GimbalTuneParseLine(const char *args, const GimbalTuneParams_s *base,
                         GimbalTuneParams_s *out, char *err_buf, size_t err_size)
{
    if (err_buf != NULL && err_size > 0U)
    {
        err_buf[0] = '\0';
    }
    if (args == NULL || base == NULL || out == NULL)
    {
        SetErr(err_buf, err_size, "null argument");
        return false;
    }

    GimbalTuneParams_s cand = *base;
    const char *cur = args;
    while (*cur != '\0' && isspace((unsigned char)*cur))
    {
        ++cur;
    }
    if (*cur == '\0')
    {
        SetErr(err_buf, err_size, "empty args");
        return false;
    }

    /* Count tokens and support either `k1=v1 k2=v2 ...` or a single `key val`. */
    char buf[192];
    size_t len = strlen(cur);
    if (len >= sizeof(buf))
    {
        SetErr(err_buf, err_size, "line too long");
        return false;
    }
    memcpy(buf, cur, len + 1U);

    char *tokens[32];
    size_t ntok = 0U;
    char *p = buf;
    while (*p != '\0')
    {
        while (*p != '\0' && isspace((unsigned char)*p))
        {
            ++p;
        }
        if (*p == '\0')
        {
            break;
        }
        if (ntok >= sizeof(tokens) / sizeof(tokens[0]))
        {
            SetErr(err_buf, err_size, "too many tokens");
            return false;
        }
        tokens[ntok++] = p;
        while (*p != '\0' && !isspace((unsigned char)*p))
        {
            ++p;
        }
        if (*p != '\0')
        {
            *p++ = '\0';
        }
    }

    if (ntok == 0U)
    {
        SetErr(err_buf, err_size, "empty args");
        return false;
    }

    if (ntok == 2U && strchr(tokens[0], '=') == NULL && strchr(tokens[1], '=') == NULL)
    {
        if (!SetField(&cand, tokens[0], tokens[1], err_buf, err_size))
        {
            return false;
        }
    }
    else
    {
        for (size_t i = 0U; i < ntok; ++i)
        {
            char *eq = strchr(tokens[i], '=');
            if (eq == NULL || eq == tokens[i] || eq[1] == '\0' || strchr(eq + 1, '=') != NULL)
            {
                SetErr(err_buf, err_size, "expected key=val");
                return false;
            }
            *eq = '\0';
            if (!SetField(&cand, tokens[i], eq + 1, err_buf, err_size))
            {
                return false;
            }
        }
    }

    *out = cand;
    return true;
}

bool GimbalTuneApplyToConfig(const GimbalTuneParams_s *p, DualRuntimeConfig_s *cfg,
                             char *err_buf, size_t err_size)
{
    if (err_buf != NULL && err_size > 0U)
    {
        err_buf[0] = '\0';
    }
    if (p == NULL || cfg == NULL)
    {
        SetErr(err_buf, err_size, "null argument");
        return false;
    }
    if (!ValidateParamBounds(p, err_buf, err_size))
    {
        return false;
    }

    DualRuntimeConfig_s cand = *cfg;
    DualGimbalAxisConfig_s *pa = &cand.control.axis[GIMBAL_PITCH];
    DualGimbalAxisConfig_s *ya = &cand.control.axis[GIMBAL_YAW];

    pa->lqr.k_position = p->p_kp;
    pa->lqr.k_velocity = p->p_kv;
    pa->lqr.k_integral = p->p_ki;
    pa->gravity_cos_nm = p->p_gcos;
    pa->gravity_sin_nm = p->p_gsin;
    pa->lqr.eso_gain = p->p_eso;
    pa->lqr.eso_bandwidth_rad_s = p->p_esobw;
    pa->lqr.inertia_kg_m2 = p->p_j;
    pa->lqr.damping_nm_s_rad = p->p_b;
    pa->lqr.coulomb_nm = p->p_coul;
    pa->lqr.torque_slew_nm_s = p->p_slew;
    pa->lqr.compensation_slew_nm_s = p->p_cslew;
    pa->lqr.velocity_error_filter_tau_s = p->p_vtau;
    cand.control.acceleration_feedforward = p->p_aff;

    cand.control.yaw_velocity.kp_out_s = p->y_kp;
    cand.control.yaw_velocity.velocity_slew_rad_s2 = p->y_slew;
    cand.control.yaw_velocity.base_rate_lpf_tau_s = p->y_btau;
    cand.control.yaw_velocity.base_rate_feedforward = p->y_bff;
    cand.control.yaw_velocity.notch_freq_hz = p->y_nf;
    cand.control.yaw_velocity.notch_z_num = p->y_nzn;
    cand.control.yaw_velocity.notch_z_den = p->y_nzd;
    cand.control.yaw_velocity.accel_ff_s = p->y_aff;
    cand.control.yaw_velocity.ref_lpf_tau_s = p->y_rtau;
    cand.control.yaw_velocity.ki_out_s2 = p->y_ki;

    pa->trajectory.max_rate_rad_s = p->p_rate;
    pa->trajectory.acceleration_rad_s2 = p->p_acc;
    pa->trajectory.deceleration_rad_s2 = p->p_dec;
    ya->trajectory.max_rate_rad_s = p->y_rate;
    ya->trajectory.acceleration_rad_s2 = p->y_acc;
    ya->trajectory.deceleration_rad_s2 = p->y_dec;

    cand.remote.max_rate_rad_s[GIMBAL_PITCH] = p->p_rate;
    cand.remote.max_rate_rad_s[GIMBAL_YAW] = p->y_rate;
    cand.remote.deadband = p->deadband;
    cand.remote.expo = p->expo;

    GimbalConfig pitch_cfg = {
        .control = pa->lqr,
        .pitch_enabled = true,
        .gravity_cos_nm = pa->gravity_cos_nm,
        .gravity_sin_nm = pa->gravity_sin_nm,
        .joint_min_rad = pa->mechanical_min_rad,
        .joint_max_rad = pa->mechanical_max_rad,
        .joint_margin_rad = pa->soft_margin_rad
    };
    if (!gimbal_config_valid(&pitch_cfg))
    {
        SetErr(err_buf, err_size, "pitch config invalid (check Routh/ESO)");
        return false;
    }
    if (!YawVelCascadeConfigValid(&cand.control.yaw_velocity))
    {
        SetErr(err_buf, err_size, "yaw cascade config invalid");
        return false;
    }
    if (!GimbalTrajectoryConfigValid(&pa->trajectory) ||
        !GimbalTrajectoryConfigValid(&ya->trajectory))
    {
        SetErr(err_buf, err_size, "trajectory config invalid");
        return false;
    }
    if (p->p_rate > pa->lqr.velocity_limit_rad_s ||
        p->y_rate > cand.control.yaw_velocity.velocity_limit_rad_s)
    {
        SetErr(err_buf, err_size, "rate exceeds axis velocity limit");
        return false;
    }

    *cfg = cand;
    return true;
}

bool GimbalTuneApplyRuntimeBumpless(DualRuntime_s *rt, const GimbalTuneParams_s *p,
                                    char *err_buf, size_t err_size)
{
    if (rt == NULL || p == NULL)
    {
        SetErr(err_buf, err_size, "null argument");
        return false;
    }

    DualRuntimeConfig_s cand = rt->config;
    if (!GimbalTuneApplyToConfig(p, &cand, err_buf, err_size))
    {
        return false;
    }

    const DualGimbalAxisConfig_s *pa = &cand.control.axis[GIMBAL_PITCH];
    const DualGimbalAxisConfig_s *ya = &cand.control.axis[GIMBAL_YAW];

    /* Propagate only tunable fields without resetting observer/ready/torque history. */
    rt->config.control.axis[GIMBAL_PITCH].lqr = pa->lqr;
    rt->config.control.axis[GIMBAL_PITCH].gravity_cos_nm = pa->gravity_cos_nm;
    rt->config.control.axis[GIMBAL_PITCH].gravity_sin_nm = pa->gravity_sin_nm;
    rt->config.control.axis[GIMBAL_PITCH].trajectory = pa->trajectory;
    rt->config.control.axis[GIMBAL_YAW].trajectory = ya->trajectory;
    rt->config.control.acceleration_feedforward = cand.control.acceleration_feedforward;
    rt->config.control.yaw_velocity = cand.control.yaw_velocity;
    rt->config.remote.max_rate_rad_s[GIMBAL_PITCH] = cand.remote.max_rate_rad_s[GIMBAL_PITCH];
    rt->config.remote.max_rate_rad_s[GIMBAL_YAW] = cand.remote.max_rate_rad_s[GIMBAL_YAW];
    rt->config.remote.deadband = cand.remote.deadband;
    rt->config.remote.expo = cand.remote.expo;

    rt->status.configuration.control.axis[GIMBAL_PITCH].lqr = pa->lqr;
    rt->status.configuration.control.axis[GIMBAL_PITCH].gravity_cos_nm = pa->gravity_cos_nm;
    rt->status.configuration.control.axis[GIMBAL_PITCH].gravity_sin_nm = pa->gravity_sin_nm;
    rt->status.configuration.control.axis[GIMBAL_PITCH].trajectory = pa->trajectory;
    rt->status.configuration.control.axis[GIMBAL_YAW].trajectory = ya->trajectory;
    rt->status.configuration.control.acceleration_feedforward = cand.control.acceleration_feedforward;
    rt->status.configuration.control.yaw_velocity = cand.control.yaw_velocity;
    rt->status.configuration.remote.max_rate_rad_s[GIMBAL_PITCH] = cand.remote.max_rate_rad_s[GIMBAL_PITCH];
    rt->status.configuration.remote.max_rate_rad_s[GIMBAL_YAW] = cand.remote.max_rate_rad_s[GIMBAL_YAW];
    rt->status.configuration.remote.deadband = cand.remote.deadband;
    rt->status.configuration.remote.expo = cand.remote.expo;

    rt->control.config.axis[GIMBAL_PITCH].lqr = pa->lqr;
    rt->control.config.axis[GIMBAL_PITCH].gravity_cos_nm = pa->gravity_cos_nm;
    rt->control.config.axis[GIMBAL_PITCH].gravity_sin_nm = pa->gravity_sin_nm;
    rt->control.config.axis[GIMBAL_PITCH].trajectory = pa->trajectory;
    rt->control.config.axis[GIMBAL_YAW].trajectory = ya->trajectory;
    rt->control.config.acceleration_feedforward = cand.control.acceleration_feedforward;
    rt->control.config.yaw_velocity = cand.control.yaw_velocity;

    rt->remote.config.max_rate_rad_s[GIMBAL_PITCH] = cand.remote.max_rate_rad_s[GIMBAL_PITCH];
    rt->remote.config.max_rate_rad_s[GIMBAL_YAW] = cand.remote.max_rate_rad_s[GIMBAL_YAW];
    rt->remote.config.deadband = cand.remote.deadband;
    rt->remote.config.expo = cand.remote.expo;

    rt->control.pitch.config.control = pa->lqr;
    rt->control.pitch.config.gravity_cos_nm = pa->gravity_cos_nm;
    rt->control.pitch.config.gravity_sin_nm = pa->gravity_sin_nm;
    rt->control.pitch.core.config = pa->lqr;
    rt->control.yaw_cascade.config = cand.control.yaw_velocity;

    if (p->p_ki == 0.0f)
    {
        rt->control.pitch.core.integral_nm = 0.0f;
    }
    if (p->p_eso == 0.0f)
    {
        rt->control.pitch.core.compensation_nm = 0.0f;
    }
    if (p->y_nf == 0.0f)
    {
        rt->control.yaw_cascade.notch_seeded = false;
        rt->control.yaw_cascade.notch_x1 = 0.0f;
        rt->control.yaw_cascade.notch_x2 = 0.0f;
        rt->control.yaw_cascade.notch_y1 = 0.0f;
        rt->control.yaw_cascade.notch_y2 = 0.0f;
    }
    if (p->y_ki == 0.0f)
    {
        rt->control.yaw_cascade.integral_rad_s = 0.0f;
    }
    if (p->y_rtau == 0.0f)
    {
        rt->control.yaw_cascade.ref_pos_seeded = false;
    }
    return true;
}
