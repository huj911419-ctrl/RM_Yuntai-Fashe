#include "motor_telemetry_core.h"
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static long RoundScaled(double value, double scale)
{
    if (!isfinite(value) || !isfinite(scale))
    {
        return 0L;
    }
    double scaled = round(value * scale);
    if (!isfinite(scaled))
    {
        return 0L;
    }
    if (scaled >= (double)INT32_MAX)
    {
        return (long)INT32_MAX;
    }
    if (scaled <= (double)INT32_MIN)
    {
        return (long)INT32_MIN;
    }
    return (long)scaled;
}

static long AbsMilli(double value)
{
    if (!isfinite(value))
    {
        return 0L;
    }
    return RoundScaled(fabs(value), 1000.0);
}

static int32_t AbsI32Sat(int32_t v)
{
    if (v == INT32_MIN)
    {
        return INT32_MAX;
    }
    return v < 0 ? -v : v;
}

static float SafeFloat(float v)
{
    return isfinite(v) ? v : 0.0f;
}

static float SafeAbsFloat(float v)
{
    return isfinite(v) ? fabsf(v) : 0.0f;
}

static size_t CheckSnprintf(int n, char *buf, size_t size)
{
    if (n < 0 || (size_t)n >= size)
    {
        if (buf != NULL && size > 0U)
        {
            buf[0] = '\0';
        }
        return 0U;
    }
    return (size_t)n;
}

const char *MotorTelemModeName(BtTelemetryMode_e mode)
{
    switch (mode)
    {
        case BT_TELEM_HW:     return "hw";
        case BT_TELEM_MOTOR:  return "motor";
        case BT_TELEM_GIMBAL: return "gimbal";
        case BT_TELEM_PITCH:  return "pitch";
        case BT_TELEM_YAW:    return "yaw";
        case BT_TELEM_FRIC:   return "fric";
        case BT_TELEM_FEEDER: return "feeder";
        default:              return "hw";
    }
}

uint32_t MotorTelemDefaultPeriodMs(BtTelemetryMode_e mode)
{
    switch (mode)
    {
        case BT_TELEM_HW:     return 5000U;
        case BT_TELEM_MOTOR:  return 120U;
        case BT_TELEM_GIMBAL: return 80U;
        case BT_TELEM_PITCH:  return 50U;
        case BT_TELEM_YAW:    return 50U;
        case BT_TELEM_FRIC:   return 50U;
        case BT_TELEM_FEEDER: return 50U;
        default:              return 5000U;
    }
}

uint32_t MotorTelemMinPeriodMs(BtTelemetryMode_e mode)
{
    switch (mode)
    {
        case BT_TELEM_HW:     return 200U;
        case BT_TELEM_MOTOR:  return 80U;
        case BT_TELEM_GIMBAL: return 60U;
        case BT_TELEM_PITCH:  return 40U;
        case BT_TELEM_YAW:    return 40U;
        case BT_TELEM_FRIC:   return 40U;
        case BT_TELEM_FEEDER: return 40U;
        default:              return 200U;
    }
}

bool MotorTelemParseMode(const char *name, BtTelemetryMode_e *out_mode)
{
    if (name == NULL || out_mode == NULL)
    {
        return false;
    }
    if (strcmp(name, "hw") == 0 || strcmp(name, "health") == 0)
    {
        *out_mode = BT_TELEM_HW;
        return true;
    }
    if (strcmp(name, "motor") == 0 || strcmp(name, "all") == 0 ||
        strcmp(name, "tune") == 0 || strcmp(name, "live") == 0)
    {
        *out_mode = BT_TELEM_MOTOR;
        return true;
    }
    if (strcmp(name, "gimbal") == 0)
    {
        *out_mode = BT_TELEM_GIMBAL;
        return true;
    }
    if (strcmp(name, "pitch") == 0)
    {
        *out_mode = BT_TELEM_PITCH;
        return true;
    }
    if (strcmp(name, "yaw") == 0)
    {
        *out_mode = BT_TELEM_YAW;
        return true;
    }
    if (strcmp(name, "fric") == 0 || strcmp(name, "friction") == 0)
    {
        *out_mode = BT_TELEM_FRIC;
        return true;
    }
    if (strcmp(name, "feeder") == 0 || strcmp(name, "feed") == 0)
    {
        *out_mode = BT_TELEM_FEEDER;
        return true;
    }
    return false;
}

void MotorTelemWindowReset(MotorTelemWindow_s *win)
{
    if (win == NULL)
    {
        return;
    }
    memset(win, 0, sizeof(*win));
}

void MotorTelemWindowObserve(MotorTelemWindow_s *win, const MotorTelemSample_s *s)
{
    if (win == NULL || s == NULL)
    {
        return;
    }
    float tgt = SafeFloat(s->fric_target_rpm);
    float fd_rate = SafeAbsFloat(s->feeder_rate_rad_s);
    float fd_eff = SafeAbsFloat(s->feeder_effort);
    float p_err = SafeAbsFloat(s->pitch_err_rad);
    float p_rate = SafeAbsFloat(s->pitch_rate_rad_s);
    float p_trq = SafeAbsFloat(s->pitch_torque_nm);
    float y_err = SafeAbsFloat(s->yaw_err_rad);
    float y_vcmd = SafeAbsFloat(s->yaw_vcmd_rad_s);
    float y_trq = SafeAbsFloat(s->yaw_torque_nm);

    float dip = 0.0f;
    if (tgt >= 500.0f)
    {
        for (unsigned i = 0U; i < MOTOR_TELEM_FRIC_COUNT; ++i)
        {
            if (((s->fric_online_mask >> i) & 1U) == 0U || !isfinite(s->fric_rpm[i]))
            {
                continue;
            }
            float d = tgt - s->fric_rpm[i];
            if (d > dip)
            {
                dip = d;
            }
        }
    }

    if (win->samples == 0U)
    {
        for (unsigned i = 0U; i < MOTOR_TELEM_FRIC_COUNT; ++i)
        {
            win->fric_rpm_min[i] = SafeFloat(s->fric_rpm[i]);
            win->fric_iq_abs_max[i] = AbsI32Sat(s->fric_iq_raw[i]);
            win->fric_sat_ms[i] = ((s->fric_sat_mask >> i) & 1U) != 0U ? 1U : 0U;
        }
        win->fric_max_dip_rpm = dip;
        win->feeder_rate_abs_max = fd_rate;
        win->feeder_eff_abs_max = fd_eff;
        win->pitch_err_abs_max = p_err;
        win->pitch_rate_abs_max = p_rate;
        win->pitch_trq_abs_max = p_trq;
        win->yaw_err_abs_max = y_err;
        win->yaw_vcmd_abs_max = y_vcmd;
        win->yaw_trq_abs_max = y_trq;
    }
    else
    {
        for (unsigned i = 0U; i < MOTOR_TELEM_FRIC_COUNT; ++i)
        {
            float rpm = SafeFloat(s->fric_rpm[i]);
            int32_t iq = AbsI32Sat(s->fric_iq_raw[i]);
            if (rpm < win->fric_rpm_min[i])
            {
                win->fric_rpm_min[i] = rpm;
            }
            if (iq > win->fric_iq_abs_max[i])
            {
                win->fric_iq_abs_max[i] = iq;
            }
            if (((s->fric_sat_mask >> i) & 1U) != 0U)
            {
                ++win->fric_sat_ms[i];
            }
        }
        if (dip > win->fric_max_dip_rpm) win->fric_max_dip_rpm = dip;
        if (fd_rate > win->feeder_rate_abs_max) win->feeder_rate_abs_max = fd_rate;
        if (fd_eff > win->feeder_eff_abs_max) win->feeder_eff_abs_max = fd_eff;
        if (p_err > win->pitch_err_abs_max) win->pitch_err_abs_max = p_err;
        if (p_rate > win->pitch_rate_abs_max) win->pitch_rate_abs_max = p_rate;
        if (p_trq > win->pitch_trq_abs_max) win->pitch_trq_abs_max = p_trq;
        if (y_err > win->yaw_err_abs_max) win->yaw_err_abs_max = y_err;
        if (y_vcmd > win->yaw_vcmd_abs_max) win->yaw_vcmd_abs_max = y_vcmd;
        if (y_trq > win->yaw_trq_abs_max) win->yaw_trq_abs_max = y_trq;
    }
    ++win->samples;
}

const char *MotorTelemColumnsForTag(const char *tag)
{
    if (tag == NULL)
    {
        return "";
    }
    if (strcmp(tag, "MT1") == 0)
    {
        return "seq,t_ms,win,rc_on,s1,s2,ch0,ch1,whl,f_on,f_en,f_rdy,f_flt,tgt,r1,r2,r3,min1,min2,min3,iq1,iq2,iq3,sat,fd_st,fd_flt,fd_idx,fd_ang,fd_vel,fd_epk,fd_t";
    }
    if (strcmp(tag, "MT2") == 0)
    {
        return "seq,t_ms,win,ch0,ch1,g_en,g_run,g_flt,imu_ok,p_ref,p_imu,p_err,p_epk,p_mech,p_rate,p_rpk,p_trq,p_tpk,p_grav,p_t,y_ref,y_imu,y_err,y_epk,y_mech,y_wrate,y_jvel,y_base,y_vcmd,y_vpk,y_trq,y_tpk,y_mode,y_fc";
    }
    if (strcmp(tag, "MTP") == 0)
    {
        return "seq,t_ms,win,ch1,g_en,g_flt,p_ref,p_imu,p_err,p_epk,p_mech,p_rate,p_rpk,p_trq,p_tpk,p_grav,p_t";
    }
    if (strcmp(tag, "MTY") == 0)
    {
        return "seq,t_ms,win,ch0,g_en,g_flt,y_ref,y_imu,y_err,y_epk,y_mech,y_wrate,y_jvel,y_base,y_vcmd,y_vpk,y_trq,y_tpk,y_mode,y_fc";
    }
    if (strcmp(tag, "MTF") == 0)
    {
        return "seq,t_ms,win,s1,s2,whl,f_en,f_rdy,f_flt,tgt,r1,r2,r3,min1,min2,min3,iq1,iq2,iq3,sat1,sat2,sat3,t1,t2,t3";
    }
    if (strcmp(tag, "MTD") == 0)
    {
        return "seq,t_ms,win,whl,fd_st,fd_flt,fd_pre,fd_jog,fd_rev,fd_jam,fd_idx,fd_ang,fd_vel,fd_vpk,fd_eff,fd_epk,fd_t,f_rdy,max_dip";
    }
    return "";
}

static void EffectiveWindow(const MotorTelemSample_s *s, const MotorTelemWindow_s *w,
                            MotorTelemWindow_s *out)
{
    if (w != NULL && w->samples != 0U)
    {
        *out = *w;
        return;
    }
    MotorTelemWindowReset(out);
    if (s != NULL)
    {
        MotorTelemWindowObserve(out, s);
        out->samples = 0U;
    }
}

size_t MotorTelemFormatMT1(char *buf, size_t size, uint32_t seq, uint32_t now_ms,
                           const MotorTelemSample_s *s, const MotorTelemWindow_s *w)
{
    if (buf == NULL || size == 0U || s == NULL)
    {
        return 0U;
    }
    MotorTelemWindow_s ew;
    EffectiveWindow(s, w, &ew);
    unsigned sat_total = (unsigned)(ew.fric_sat_ms[0] + ew.fric_sat_ms[1] + ew.fric_sat_ms[2]);
    int n = snprintf(
        buf, size,
        "MT1,%lu,%lu,%lu,%u,%u,%u,%ld,%ld,%ld,%u,%u,%u,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u,%u,%lu,%lu,%ld,%ld,%ld,%ld",
        (unsigned long)seq,
        (unsigned long)now_ms,
        (unsigned long)ew.samples,
        s->rc_online ? 1U : 0U,
        (unsigned)s->s1,
        (unsigned)s->s2,
        RoundScaled(s->ch0, 1000.0),
        RoundScaled(s->ch1, 1000.0),
        RoundScaled(s->wheel, 1000.0),
        (unsigned)s->fric_online_mask,
        (unsigned)s->fric_enabled_mask,
        (unsigned)s->fric_ready_mask,
        (unsigned long)s->fric_fault,
        RoundScaled(s->fric_target_rpm, 1.0),
        RoundScaled(s->fric_rpm[0], 1.0),
        RoundScaled(s->fric_rpm[1], 1.0),
        RoundScaled(s->fric_rpm[2], 1.0),
        RoundScaled(ew.fric_rpm_min[0], 1.0),
        RoundScaled(ew.fric_rpm_min[1], 1.0),
        RoundScaled(ew.fric_rpm_min[2], 1.0),
        (long)ew.fric_iq_abs_max[0],
        (long)ew.fric_iq_abs_max[1],
        (long)ew.fric_iq_abs_max[2],
        sat_total,
        (unsigned)s->feeder_state,
        (unsigned long)s->feeder_fault,
        (unsigned long)s->feeder_indexes,
        RoundScaled(s->feeder_angle_rad, 1000.0),
        RoundScaled(s->feeder_rate_rad_s, 1000.0),
        AbsMilli(ew.feeder_eff_abs_max),
        RoundScaled(s->feeder_temp_c, 1.0));
    return CheckSnprintf(n, buf, size);
}

size_t MotorTelemFormatMT2(char *buf, size_t size, uint32_t seq, uint32_t now_ms,
                           const MotorTelemSample_s *s, const MotorTelemWindow_s *w)
{
    if (buf == NULL || size == 0U || s == NULL)
    {
        return 0U;
    }
    MotorTelemWindow_s ew;
    EffectiveWindow(s, w, &ew);
    int n = snprintf(
        buf, size,
        "MT2,%lu,%lu,%lu,%ld,%ld,%u,%u,%lu,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u,%u",
        (unsigned long)seq,
        (unsigned long)now_ms,
        (unsigned long)ew.samples,
        RoundScaled(s->ch0, 1000.0),
        RoundScaled(s->ch1, 1000.0),
        (unsigned)s->gimbal_en_mask,
        (unsigned)s->gimbal_run_mask,
        (unsigned long)s->gimbal_fault,
        s->imu_ok ? 1U : 0U,
        RoundScaled(s->pitch_ref_rad, 1000.0),
        RoundScaled(s->pitch_imu_rad, 1000.0),
        RoundScaled(s->pitch_err_rad, 1000.0),
        AbsMilli(ew.pitch_err_abs_max),
        RoundScaled(s->pitch_mech_rad, 1000.0),
        RoundScaled(s->pitch_rate_rad_s, 1000.0),
        AbsMilli(ew.pitch_rate_abs_max),
        RoundScaled(s->pitch_torque_nm, 1000.0),
        AbsMilli(ew.pitch_trq_abs_max),
        RoundScaled(s->pitch_grav_nm, 1000.0),
        (unsigned)s->pitch_temp_c,
        RoundScaled(s->yaw_ref_rad, 1000.0),
        RoundScaled(s->yaw_imu_rad, 1000.0),
        RoundScaled(s->yaw_err_rad, 1000.0),
        AbsMilli(ew.yaw_err_abs_max),
        RoundScaled(s->yaw_mech_rad, 1000.0),
        RoundScaled(s->yaw_world_rate_rad_s, 1000.0),
        RoundScaled(s->yaw_joint_vel_rad_s, 1000.0),
        RoundScaled(s->yaw_base_rate_rad_s, 1000.0),
        RoundScaled(s->yaw_vcmd_rad_s, 1000.0),
        AbsMilli(ew.yaw_vcmd_abs_max),
        RoundScaled(s->yaw_torque_nm, 1000.0),
        AbsMilli(ew.yaw_trq_abs_max),
        (unsigned)s->yaw_mode,
        (unsigned)s->yaw_fault_code);
    return CheckSnprintf(n, buf, size);
}

size_t MotorTelemFormatMTP(char *buf, size_t size, uint32_t seq, uint32_t now_ms,
                           const MotorTelemSample_s *s, const MotorTelemWindow_s *w)
{
    if (buf == NULL || size == 0U || s == NULL)
    {
        return 0U;
    }
    MotorTelemWindow_s ew;
    EffectiveWindow(s, w, &ew);
    int n = snprintf(
        buf, size,
        "MTP,%lu,%lu,%lu,%ld,%u,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u",
        (unsigned long)seq,
        (unsigned long)now_ms,
        (unsigned long)ew.samples,
        RoundScaled(s->ch1, 1000.0),
        (unsigned)s->gimbal_en_mask,
        (unsigned long)s->gimbal_fault,
        RoundScaled(s->pitch_ref_rad, 1000.0),
        RoundScaled(s->pitch_imu_rad, 1000.0),
        RoundScaled(s->pitch_err_rad, 1000.0),
        AbsMilli(ew.pitch_err_abs_max),
        RoundScaled(s->pitch_mech_rad, 1000.0),
        RoundScaled(s->pitch_rate_rad_s, 1000.0),
        AbsMilli(ew.pitch_rate_abs_max),
        RoundScaled(s->pitch_torque_nm, 1000.0),
        AbsMilli(ew.pitch_trq_abs_max),
        RoundScaled(s->pitch_grav_nm, 1000.0),
        (unsigned)s->pitch_temp_c);
    return CheckSnprintf(n, buf, size);
}

size_t MotorTelemFormatMTY(char *buf, size_t size, uint32_t seq, uint32_t now_ms,
                           const MotorTelemSample_s *s, const MotorTelemWindow_s *w)
{
    if (buf == NULL || size == 0U || s == NULL)
    {
        return 0U;
    }
    MotorTelemWindow_s ew;
    EffectiveWindow(s, w, &ew);
    int n = snprintf(
        buf, size,
        "MTY,%lu,%lu,%lu,%ld,%u,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u,%u",
        (unsigned long)seq,
        (unsigned long)now_ms,
        (unsigned long)ew.samples,
        RoundScaled(s->ch0, 1000.0),
        (unsigned)s->gimbal_en_mask,
        (unsigned long)s->gimbal_fault,
        RoundScaled(s->yaw_ref_rad, 1000.0),
        RoundScaled(s->yaw_imu_rad, 1000.0),
        RoundScaled(s->yaw_err_rad, 1000.0),
        AbsMilli(ew.yaw_err_abs_max),
        RoundScaled(s->yaw_mech_rad, 1000.0),
        RoundScaled(s->yaw_world_rate_rad_s, 1000.0),
        RoundScaled(s->yaw_joint_vel_rad_s, 1000.0),
        RoundScaled(s->yaw_base_rate_rad_s, 1000.0),
        RoundScaled(s->yaw_vcmd_rad_s, 1000.0),
        AbsMilli(ew.yaw_vcmd_abs_max),
        RoundScaled(s->yaw_torque_nm, 1000.0),
        AbsMilli(ew.yaw_trq_abs_max),
        (unsigned)s->yaw_mode,
        (unsigned)s->yaw_fault_code);
    return CheckSnprintf(n, buf, size);
}

size_t MotorTelemFormatMTF(char *buf, size_t size, uint32_t seq, uint32_t now_ms,
                           const MotorTelemSample_s *s, const MotorTelemWindow_s *w)
{
    if (buf == NULL || size == 0U || s == NULL)
    {
        return 0U;
    }
    MotorTelemWindow_s ew;
    EffectiveWindow(s, w, &ew);
    int n = snprintf(
        buf, size,
        "MTF,%lu,%lu,%lu,%u,%u,%ld,%u,%u,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%lu,%lu,%u,%u,%u",
        (unsigned long)seq,
        (unsigned long)now_ms,
        (unsigned long)ew.samples,
        (unsigned)s->s1,
        (unsigned)s->s2,
        RoundScaled(s->wheel, 1000.0),
        (unsigned)s->fric_enabled_mask,
        (unsigned)s->fric_ready_mask,
        (unsigned long)s->fric_fault,
        RoundScaled(s->fric_target_rpm, 1.0),
        RoundScaled(s->fric_rpm[0], 1.0),
        RoundScaled(s->fric_rpm[1], 1.0),
        RoundScaled(s->fric_rpm[2], 1.0),
        RoundScaled(ew.fric_rpm_min[0], 1.0),
        RoundScaled(ew.fric_rpm_min[1], 1.0),
        RoundScaled(ew.fric_rpm_min[2], 1.0),
        (long)ew.fric_iq_abs_max[0],
        (long)ew.fric_iq_abs_max[1],
        (long)ew.fric_iq_abs_max[2],
        (unsigned long)ew.fric_sat_ms[0],
        (unsigned long)ew.fric_sat_ms[1],
        (unsigned long)ew.fric_sat_ms[2],
        (unsigned)s->fric_temp_c[0],
        (unsigned)s->fric_temp_c[1],
        (unsigned)s->fric_temp_c[2]);
    return CheckSnprintf(n, buf, size);
}

size_t MotorTelemFormatMTD(char *buf, size_t size, uint32_t seq, uint32_t now_ms,
                           const MotorTelemSample_s *s, const MotorTelemWindow_s *w)
{
    if (buf == NULL || size == 0U || s == NULL)
    {
        return 0U;
    }
    MotorTelemWindow_s ew;
    EffectiveWindow(s, w, &ew);
    int n = snprintf(
        buf, size,
        "MTD,%lu,%lu,%lu,%ld,%u,%lu,%u,%u,%u,%u,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%u,%ld",
        (unsigned long)seq,
        (unsigned long)now_ms,
        (unsigned long)ew.samples,
        RoundScaled(s->wheel, 1000.0),
        (unsigned)s->feeder_state,
        (unsigned long)s->feeder_fault,
        s->feeder_prestage ? 1U : 0U,
        s->feeder_jog ? 1U : 0U,
        s->feeder_jog_rev ? 1U : 0U,
        s->feeder_jog_jam ? 1U : 0U,
        (unsigned long)s->feeder_indexes,
        RoundScaled(s->feeder_angle_rad, 1000.0),
        RoundScaled(s->feeder_rate_rad_s, 1000.0),
        AbsMilli(ew.feeder_rate_abs_max),
        RoundScaled(s->feeder_effort, 1000.0),
        AbsMilli(ew.feeder_eff_abs_max),
        RoundScaled(s->feeder_temp_c, 1.0),
        (unsigned)s->fric_ready_mask,
        RoundScaled(ew.fric_max_dip_rpm, 1.0));
    return CheckSnprintf(n, buf, size);
}
