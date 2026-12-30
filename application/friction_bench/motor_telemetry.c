#include "../bench_features.h"
#include "motor_telemetry.h"
#include "motor_telemetry_core.h"
#include "control_platform.h"
#include "diagnostics.h"
#include "feeder_bench.h"
#include "friction.h"
#include "friction_remote_bench.h"
#include "friction_remote_config.h"
#include "gimbal_bench.h"
#include "gimbal_bench_config.h"
#include "pitch_aim.h"
#include "yaw_velocity_cascade.h"
#include <math.h>
#include <string.h>

/* All large snapshots and format buffers live in static BSS, never on task stacks. */
static volatile BtTelemetryMode_e active_mode;
static uint32_t active_period_ms;
static uint32_t tx_seq;
static uint32_t tx_frames;
static MotorTelemWindow_s win_acc;
static MotorTelemSample_s latest_sample;

static Friction_Telemetry_s step_ft;
static FrictionRemoteBenchStatus_s step_rc;
static FeederBenchStatus_s step_fb;
static GimbalBenchStatus_s step_gb;
static PitchAimStatus_s step_pa;
static MotorTelemSample_s step_sample;

static Friction_Telemetry_s rep_ft;
static FrictionRemoteBenchStatus_s rep_rc;
static FeederBenchStatus_s rep_fb;
static GimbalBenchStatus_s rep_gb;
static PitchAimStatus_s rep_pa;
static MotorTelemSample_s rep_sample;
static MotorTelemWindow_s rep_win;
static char line_buf[TEXT_CONSOLE_LINE_SIZE];

static bool IsRemoteFresh(const FrictionRemoteBenchStatus_s *rc, uint32_t now_ms)
{
    return BENCH_FRICTION_REMOTE_ACTIVE && rc->initialized && rc->port.started &&
           rc->remote.online && rc->remote.input.valid &&
           (uint32_t)(now_ms - rc->remote.input.received_ms) <= FRICTION_REMOTE_TIMEOUT_MS;
}

static void CollectSample(uint32_t now_ms,
                          Friction_Telemetry_s *ft,
                          FrictionRemoteBenchStatus_s *rc,
                          FeederBenchStatus_s *fb,
                          GimbalBenchStatus_s *gb,
                          PitchAimStatus_s *pa,
                          MotorTelemSample_s *out)
{
    memset(ft, 0, sizeof(*ft));
    memset(rc, 0, sizeof(*rc));
    memset(fb, 0, sizeof(*fb));
    memset(gb, 0, sizeof(*gb));
    memset(pa, 0, sizeof(*pa));
    memset(out, 0, sizeof(*out));

    if (BENCH_FRICTION_ACTIVE)        FrictionGetTelemetry(ft);
    if (BENCH_FRICTION_REMOTE_ACTIVE) FrictionRemoteBenchGetStatus(rc);
    if (BENCH_FEEDER_ACTIVE)          FeederBenchGetStatus(fb);
    if (BENCH_FRICTION_GIMBAL_ACTIVE) GimbalBenchGetStatus(gb);
    else if (BENCH_FRICTION_PITCH_ACTIVE) PitchAimGetStatus(pa);

    out->rc_online = IsRemoteFresh(rc, now_ms);
    if (rc->initialized)
    {
        out->s1 = rc->observed_input.s1;
        out->s2 = rc->observed_input.s2;
        out->ch0 = rc->observed_input.channel[0];
        out->ch1 = rc->observed_input.channel[1];
        out->wheel = rc->observed_input.wheel_valid ? rc->observed_input.wheel : 0.0f;
    }

    if (BENCH_FRICTION_ACTIVE)
    {
        out->fric_online_mask = ft->status.online_mask;
        out->fric_enabled_mask = ft->status.enabled_mask;
        out->fric_ready_mask = ft->readiness.ready_mask;
        out->fric_fault = ft->status.fault;
        out->fric_target_rpm = out->rc_online ? rc->remote.target_rpm : ft->status.requested_rpm[0];
        for (unsigned i = 0U; i < MOTOR_TELEM_FRIC_COUNT; ++i)
        {
            out->fric_rpm[i] = ft->status.feedback[i].rpm;
            out->fric_iq_raw[i] = ft->status.feedback[i].current_raw;
            out->fric_temp_c[i] = ft->status.feedback[i].temperature_c;
            bool sat = ((ft->status.enabled_mask >> i) & 1U) != 0U &&
                       ft->tuning.motor[i].current_limit > 0.0f &&
                       fabsf(ft->output[i]) >= ft->tuning.motor[i].current_limit - 1.0f;
            if (sat)
            {
                out->fric_sat_mask |= (uint8_t)(1U << i);
            }
        }
    }

    if (BENCH_FEEDER_ACTIVE && fb->initialized)
    {
        out->feeder_state = (uint8_t)fb->feeder.state;
        out->feeder_fault = fb->feeder.fault;
        out->feeder_indexes = fb->feeder.completed_indexes;
        out->feeder_angle_rad = fb->disk_angle_rad;
        out->feeder_rate_rad_s = fb->disk_rate_rad_s;
        out->feeder_effort = fb->jog_active ? fb->jog_effort : fb->feeder.effort;
        out->feeder_temp_c = fb->temperature_c;
        out->feeder_prestage = fb->prestage_active;
        out->feeder_jog = fb->jog_active;
        out->feeder_jog_rev = fb->jog_reversing;
        out->feeder_jog_jam = fb->jog_jam_latched;
    }

    if (BENCH_FRICTION_GIMBAL_ACTIVE && gb->initialized)
    {
        const DualRuntimeStatus_s *r = &gb->runtime;
        const AttitudeOutput_s *att = &gb->imu.attitude;
        out->gimbal_en_mask = r->control.enabled_mask;
        out->gimbal_run_mask = r->motor_running_mask;
        out->gimbal_fault = r->control.fault;
        out->imu_ok = gb->imu.valid_for_control;

        out->pitch_ref_rad = (float)r->control.reference[GIMBAL_PITCH].angle_rad;
        out->pitch_imu_rad = att->pitch_rad;
        out->pitch_err_rad = r->control.axis[GIMBAL_PITCH].error_rad;
        out->pitch_mech_rad = r->mechanical_rad[GIMBAL_PITCH];
        out->pitch_rate_rad_s = (float)(cos((double)att->roll_rad) * (double)att->gyro_rad_s[1] -
                                        sin((double)att->roll_rad) * (double)att->gyro_rad_s[2]);
        out->pitch_torque_nm = r->control.axis[GIMBAL_PITCH].torque_nm;
        out->pitch_grav_nm = r->control.axis[GIMBAL_PITCH].gravity_nm;
        uint8_t tm = r->motor[GIMBAL_PITCH].mos_temperature_c;
        uint8_t tr = r->motor[GIMBAL_PITCH].rotor_temperature_c;
        out->pitch_temp_c = tr > tm ? tr : tm;

        out->yaw_ref_rad = (float)r->control.reference[GIMBAL_YAW].angle_rad;
        out->yaw_imu_rad = (float)att->yaw_unwrapped_rad;
        out->yaw_err_rad = r->control.axis[GIMBAL_YAW].error_rad;
        out->yaw_mech_rad = r->mechanical_rad[GIMBAL_YAW];
        float wrate = 0.0f;
        if (YawVelCascadeEstimateWorldRate3D(att->roll_rad, att->pitch_rad, att->gyro_rad_s, &wrate))
        {
            out->yaw_world_rate_rad_s = wrate;
        }
        out->yaw_joint_vel_rad_s = r->yaw_ht_motor.velocity_rad_s;
        out->yaw_base_rate_rad_s = r->control.axis[GIMBAL_YAW].base_rate_est_rad_s;
        out->yaw_vcmd_rad_s = r->control.axis[GIMBAL_YAW].velocity_cmd_rad_s;
        out->yaw_torque_nm = r->yaw_ht_torque_valid ? r->yaw_ht_motor.torque_nm : 0.0f;
        out->yaw_mode = r->yaw_ht_motor.mode;
        out->yaw_fault_code = r->yaw_ht_motor.fault_code;
    }
    else if (BENCH_FRICTION_PITCH_ACTIVE && pa->initialized)
    {
        out->gimbal_en_mask = pa->core_output.enable ? (1U << 1) : 0U;
        out->gimbal_fault = pa->core_output.fault;
        out->pitch_ref_rad = pa->core_output.target_rad;
        out->pitch_imu_rad = pa->joint_rad;
        out->pitch_err_rad = pa->core_output.target_rad - pa->joint_rad;
        out->pitch_mech_rad = pa->joint_rad;
        out->pitch_torque_nm = pa->core_output.torque_nm;
        out->pitch_temp_c = pa->temp_rotor_c > pa->temp_mos_c ? pa->temp_rotor_c : pa->temp_mos_c;
    }
}

static void EmitTag(TextConsole_s *console, const char *tag, uint32_t seq, uint32_t now_ms,
                    const MotorTelemSample_s *s, const MotorTelemWindow_s *w)
{
    size_t n = 0U;
    if (strcmp(tag, "MT1") == 0)      n = MotorTelemFormatMT1(line_buf, sizeof(line_buf), seq, now_ms, s, w);
    else if (strcmp(tag, "MT2") == 0) n = MotorTelemFormatMT2(line_buf, sizeof(line_buf), seq, now_ms, s, w);
    else if (strcmp(tag, "MTP") == 0) n = MotorTelemFormatMTP(line_buf, sizeof(line_buf), seq, now_ms, s, w);
    else if (strcmp(tag, "MTY") == 0) n = MotorTelemFormatMTY(line_buf, sizeof(line_buf), seq, now_ms, s, w);
    else if (strcmp(tag, "MTF") == 0) n = MotorTelemFormatMTF(line_buf, sizeof(line_buf), seq, now_ms, s, w);
    else if (strcmp(tag, "MTD") == 0) n = MotorTelemFormatMTD(line_buf, sizeof(line_buf), seq, now_ms, s, w);
    if (n > 0U)
    {
        TextConsolePrint(console, "%s", line_buf);
    }
}

static void EmitHeader(TextConsole_s *console, BtTelemetryMode_e mode, uint32_t period_ms)
{
    TextConsolePrint(console, "MTHDR,ver=1,mode=%s,period_ms=%lu,units=mrad/mrad_s/mNm/milli/rpm/iq_raw/C",
                     MotorTelemModeName(mode), (unsigned long)period_ms);
    if (mode == BT_TELEM_MOTOR)
    {
        TextConsolePrint(console, "MTCOLS,MT1,%s", MotorTelemColumnsForTag("MT1"));
        TextConsolePrint(console, "MTCOLS,MT2,%s", MotorTelemColumnsForTag("MT2"));
    }
    else if (mode == BT_TELEM_GIMBAL)
    {
        TextConsolePrint(console, "MTCOLS,MT2,%s", MotorTelemColumnsForTag("MT2"));
    }
    else if (mode == BT_TELEM_PITCH)
    {
        TextConsolePrint(console, "MTCOLS,MTP,%s", MotorTelemColumnsForTag("MTP"));
    }
    else if (mode == BT_TELEM_YAW)
    {
        TextConsolePrint(console, "MTCOLS,MTY,%s", MotorTelemColumnsForTag("MTY"));
    }
    else if (mode == BT_TELEM_FRIC)
    {
        TextConsolePrint(console, "MTCOLS,MTF,%s", MotorTelemColumnsForTag("MTF"));
    }
    else if (mode == BT_TELEM_FEEDER)
    {
        TextConsolePrint(console, "MTCOLS,MTD,%s", MotorTelemColumnsForTag("MTD"));
    }

    if (BENCH_FRICTION_ACTIVE)
    {
        FrictionGetTelemetry(&rep_ft);
        TextConsolePrint(console,
            "MTPARAM_FRIC,kp_m=%ld,ki_m=%ld,kd_u=%ld,ilim=%ld,ramp=%ld",
            (long)TextConsoleScaled((double)rep_ft.tuning.motor[0].kp, 1000.0),
            (long)TextConsoleScaled((double)rep_ft.tuning.motor[0].ki, 1000.0),
            (long)TextConsoleScaled((double)rep_ft.tuning.motor[0].kd, 1000000.0),
            (long)TextConsoleScaled((double)rep_ft.tuning.motor[0].current_limit, 1.0),
            (long)TextConsoleScaled((double)rep_ft.tuning.ramp_rpm_s, 1.0));
    }
    if (BENCH_FRICTION_GIMBAL_ACTIVE)
    {
        GimbalBenchGetStatus(&rep_gb);
        if (rep_gb.initialized)
        {
            const DualRuntimeConfig_s *gc = &rep_gb.runtime.configuration;
            const DualGimbalAxisConfig_s *pc = &gc->control.axis[GIMBAL_PITCH];
            const YawVelCascadeConfig_s *yc = &gc->control.yaw_velocity;
            TextConsolePrint(console,
                "MTPARAM_GIMBAL,p_kp_m=%ld,p_kv_m=%ld,p_ki_m=%ld,p_eso_m=%ld,p_gcos_m=%ld,p_gsin_m=%ld,p_tlim_m=%ld,y_kp_m=%ld,y_slew_m=%ld,y_vlim_m=%ld,y_tlim_m=%ld,y_btau_ms=%ld,p_esobw_m=%ld,p_rate_m=%ld,y_rate_m=%ld",
                (long)TextConsoleScaled(pc->lqr.k_position, 1000.0),
                (long)TextConsoleScaled(pc->lqr.k_velocity, 1000.0),
                (long)TextConsoleScaled(pc->lqr.k_integral, 1000.0),
                (long)TextConsoleScaled(pc->lqr.eso_gain, 1000.0),
                (long)TextConsoleScaled(pc->gravity_cos_nm, 1000.0),
                (long)TextConsoleScaled(pc->gravity_sin_nm, 1000.0),
                (long)TextConsoleScaled(pc->lqr.torque_limit_nm, 1000.0),
                (long)TextConsoleScaled(yc->kp_out_s, 1000.0),
                (long)TextConsoleScaled(yc->velocity_slew_rad_s2, 1000.0),
                (long)TextConsoleScaled(yc->velocity_limit_rad_s, 1000.0),
                (long)TextConsoleScaled(gc->yaw_ht_drive.run_torque_limit_nm, 1000.0),
                (long)TextConsoleScaled(yc->base_rate_lpf_tau_s, 1000.0),
                (long)TextConsoleScaled(pc->lqr.eso_bandwidth_rad_s, 1000.0),
                (long)TextConsoleScaled(pc->trajectory.max_rate_rad_s, 1000.0),
                (long)TextConsoleScaled(gc->control.axis[GIMBAL_YAW].trajectory.max_rate_rad_s, 1000.0));
        }
        else
        {
            TextConsolePrint(console,
                "MTPARAM_GIMBAL,p_kp_m=%ld,p_kv_m=%ld,p_ki_m=%ld,p_eso_m=%ld,p_gcos_m=%ld,p_gsin_m=%ld,p_tlim_m=%ld,y_kp_m=%ld,y_slew_m=%ld,y_vlim_m=%ld,y_tlim_m=%ld",
                (long)TextConsoleScaled(GIMBAL_BENCH_PITCH_K_POSITION, 1000.0),
                (long)TextConsoleScaled(GIMBAL_BENCH_PITCH_K_VELOCITY, 1000.0),
                (long)TextConsoleScaled(GIMBAL_BENCH_PITCH_K_INTEGRAL, 1000.0),
                (long)TextConsoleScaled(GIMBAL_BENCH_PITCH_ESO_GAIN, 1000.0),
                (long)TextConsoleScaled(GIMBAL_BENCH_PITCH_GRAVITY_COS_NM, 1000.0),
                (long)TextConsoleScaled(GIMBAL_BENCH_PITCH_GRAVITY_SIN_NM, 1000.0),
                (long)TextConsoleScaled(GIMBAL_BENCH_PITCH_TORQUE_LIMIT_NM, 1000.0),
                (long)TextConsoleScaled(GIMBAL_BENCH_YAW_VEL_KP_OUT_S, 1000.0),
                (long)TextConsoleScaled(GIMBAL_BENCH_YAW_VEL_SLEW_RAD_S2, 1000.0),
                (long)TextConsoleScaled(GIMBAL_BENCH_YAW_VEL_LIMIT_RAD_S, 1000.0),
                (long)TextConsoleScaled(GIMBAL_BENCH_YAW_HT_TORQUE_LIMIT_NM, 1000.0));
        }
    }
}

static void MotorTelemetryEmit(TextConsole_s *console, uint32_t now_ms)
{
    BtTelemetryMode_e mode = active_mode;
    if (mode == BT_TELEM_HW)
    {
        return;
    }

    uint32_t lock = ControlPlatformEnter();
    rep_win = win_acc;
    rep_sample = latest_sample;
    MotorTelemWindowReset(&win_acc);
    ControlPlatformExit(lock);

    if (rep_win.samples == 0U)
    {
        CollectSample(now_ms, &rep_ft, &rep_rc, &rep_fb, &rep_gb, &rep_pa, &rep_sample);
    }

    uint32_t seq = ++tx_seq;
    ++tx_frames;
    switch (mode)
    {
        case BT_TELEM_MOTOR:
            EmitTag(console, "MT1", seq, now_ms, &rep_sample, &rep_win);
            EmitTag(console, "MT2", seq, now_ms, &rep_sample, &rep_win);
            break;
        case BT_TELEM_GIMBAL:
            EmitTag(console, "MT2", seq, now_ms, &rep_sample, &rep_win);
            break;
        case BT_TELEM_PITCH:
            EmitTag(console, "MTP", seq, now_ms, &rep_sample, &rep_win);
            break;
        case BT_TELEM_YAW:
            EmitTag(console, "MTY", seq, now_ms, &rep_sample, &rep_win);
            break;
        case BT_TELEM_FRIC:
            EmitTag(console, "MTF", seq, now_ms, &rep_sample, &rep_win);
            break;
        case BT_TELEM_FEEDER:
            EmitTag(console, "MTD", seq, now_ms, &rep_sample, &rep_win);
            break;
        default:
            break;
    }
}

void MotorTelemetryInit(void)
{
    uint32_t lock = ControlPlatformEnter();
    active_mode = BT_TELEM_HW;
    active_period_ms = MotorTelemDefaultPeriodMs(BT_TELEM_HW);
    tx_seq = 0U;
    tx_frames = 0U;
    MotorTelemWindowReset(&win_acc);
    memset(&latest_sample, 0, sizeof(latest_sample));
    ControlPlatformExit(lock);
    DiagnosticsSetSecondaryPeriodicReport(NULL, 0U);
}

void MotorTelemetryStep(uint32_t now_ms)
{
    if (active_mode == BT_TELEM_HW)
    {
        return;
    }
    CollectSample(now_ms, &step_ft, &step_rc, &step_fb, &step_gb, &step_pa, &step_sample);
    uint32_t lock = ControlPlatformEnter();
    if (active_mode != BT_TELEM_HW)
    {
        latest_sample = step_sample;
        MotorTelemWindowObserve(&win_acc, &step_sample);
    }
    ControlPlatformExit(lock);
}

static bool ParseUint(const char *s, uint32_t *out)
{
    if (s == NULL || *s == '\0')
    {
        return false;
    }
    uint32_t v = 0U;
    while (*s != '\0')
    {
        if (*s < '0' || *s > '9' || v > 2000U)
        {
            return false;
        }
        v = v * 10U + (uint32_t)(*s - '0');
        ++s;
    }
    *out = v;
    return true;
}

bool MotorTelemetryConsoleCommand(TextConsole_s *console, const char *line, uint32_t now_ms)
{
    if (console == NULL || line == NULL)
    {
        return false;
    }

    if (strcmp(line, "mstat") == 0 || strcmp(line, "motor status") == 0)
    {
        CollectSample(now_ms, &rep_ft, &rep_rc, &rep_fb, &rep_gb, &rep_pa, &rep_sample);
        MotorTelemWindow_s empty;
        MotorTelemWindowReset(&empty);
        uint32_t seq = ++tx_seq;
        EmitTag(console, "MT1", seq, now_ms, &rep_sample, &empty);
        EmitTag(console, "MT2", seq, now_ms, &rep_sample, &empty);
        return true;
    }

    if (strcmp(line, "bt hdr") == 0 || strcmp(line, "bt param") == 0)
    {
        BtTelemetryMode_e show = active_mode == BT_TELEM_HW ? BT_TELEM_MOTOR : active_mode;
        EmitHeader(console, show, active_period_ms);
        return true;
    }

    if (strcmp(line, "bt mode") == 0 || strcmp(line, "bt mode ?") == 0)
    {
        TextConsolePrint(console,
            "[bt2] mode=%s period_ms=%lu frames=%lu skipped=%lu | modes: hw | motor | gimbal | pitch | yaw | fric | feeder",
            MotorTelemModeName(active_mode),
            (unsigned long)active_period_ms,
            (unsigned long)tx_frames,
            (unsigned long)DiagnosticsSecondarySkippedReports());
        return true;
    }

    if (strncmp(line, "bt mode ", 8U) == 0)
    {
        BtTelemetryMode_e next;
        if (!MotorTelemParseMode(line + 8U, &next))
        {
            TextConsolePrint(console, "[ERR] bt mode: hw | motor | gimbal | pitch | yaw | fric | feeder");
            return true;
        }
        uint32_t period = MotorTelemDefaultPeriodMs(next);
        uint32_t lock = ControlPlatformEnter();
        active_mode = next;
        active_period_ms = period;
        MotorTelemWindowReset(&win_acc);
        ControlPlatformExit(lock);

        if (next == BT_TELEM_HW)
        {
            DiagnosticsSetSecondaryPeriodicReport(NULL, 0U);
            TextConsolePrint(console, "[OK] bt mode=hw (第一套蓝牙: 硬件故障体检)");
        }
        else
        {
            DiagnosticsSetSecondaryPeriodicReport(MotorTelemetryEmit, period);
            TextConsolePrint(console, "[OK] bt mode=%s period_ms=%lu (第二套蓝牙: 全电机实时遥测)",
                             MotorTelemModeName(next), (unsigned long)period);
            EmitHeader(console, next, period);
        }
        return true;
    }

    if (strncmp(line, "bt period ", 10U) == 0 || strncmp(line, "bt rate ", 8U) == 0)
    {
        const char *arg = (line[3] == 'p') ? (line + 10U) : (line + 8U);
        uint32_t value = 0U;
        uint32_t min_ms = MotorTelemMinPeriodMs(active_mode);
        if (!ParseUint(arg, &value) || value < min_ms || value > 2000U)
        {
            TextConsolePrint(console, "[ERR] bt period requires %lu..2000 ms for mode=%s",
                             (unsigned long)min_ms, MotorTelemModeName(active_mode));
            return true;
        }
        active_period_ms = value;
        if (active_mode != BT_TELEM_HW)
        {
            DiagnosticsSetSecondaryPeriodicReport(MotorTelemetryEmit, value);
        }
        TextConsolePrint(console, "[OK] bt period_ms=%lu (mode=%s)",
                         (unsigned long)value, MotorTelemModeName(active_mode));
        return true;
    }

    return false;
}
