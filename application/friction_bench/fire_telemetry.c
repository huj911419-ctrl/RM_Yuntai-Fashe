#include "../bench_features.h"
#include "fire_telemetry.h"
#include "shot_event_log.h"
#include "friction.h"
#include "friction_remote_bench.h"
#include "friction_remote_config.h"
#include "feeder_bench.h"
#include "gimbal_bench.h"
#include "pitch_aim.h"
#include "control_platform.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct
{
    uint32_t samples;
    float rpm_min[FRICTION_MOTOR_COUNT];
    float rpm_max[FRICTION_MOTOR_COUNT];
    int32_t iq_abs_max[FRICTION_MOTOR_COUNT];
    uint32_t sat_ms[FRICTION_MOTOR_COUNT];
    float feed_eff_abs_max;
    float feed_rate_abs_max;
    float pitch_ang_min;
    float pitch_ang_max;
    float pitch_err_abs_max;
    float pitch_trq_abs_max;
} FireWindow_s;

static FireWindow_s window_acc;
static ShotEventLog_s shot_log;
static uint32_t flog_seq;

/* Task-private scratch buffers keep large telemetry structs off task stacks. */
static Friction_Telemetry_s step_ft;
static FeederBenchStatus_s step_fb;
static PitchAimStatus_s step_pa;
static GimbalBenchStatus_s step_gb;

static Friction_Telemetry_s cmd_ft;
static FrictionRemoteBenchStatus_s cmd_rc;
static FeederBenchStatus_s cmd_fb;
static PitchAimStatus_s cmd_pa;
static GimbalBenchStatus_s cmd_gb;
static ShotEventRecord_s cmd_shot_buf[SHOT_EVENT_CAPACITY];

static long RoundInt(double value)
{
    return (long)TextConsoleScaled(round(value), 1.0);
}

static long MilliInt(double value)
{
    return (long)TextConsoleScaled(round(value * 1000.0), 1.0);
}

static void PrintShotRecord(TextConsole_s *console, const ShotEventRecord_s *r)
{
    long t_start = r->has_start ? (long)r->start_ms : -1L;
    long t_done = r->has_done ? (long)r->done_ms : -1L;
    long t_bite = r->has_bite ? (long)r->bite_ms : -1L;
    long dt_done_bite = (r->has_done && r->has_bite)
                            ? (long)((int32_t)r->bite_ms - (int32_t)r->done_ms)
                            : -9999L;
    long park_mrad = MilliInt((double)r->park_angle_rad);
    long park_mod_mrad = MilliInt(ShotEventModIndexRad((double)r->park_angle_rad));
    long step_mrad = MilliInt((double)r->end_angle_rad - (double)r->park_angle_rad);
    long over_mrad = r->max_angle_rad > r->end_angle_rad
                         ? MilliInt((double)r->max_angle_rad - (double)r->end_angle_rad)
                         : 0L;
    long bite_mod_mrad = r->has_bite ? MilliInt(ShotEventModIndexRad((double)r->bite_angle_rad)) : -1L;
    long bite2_dt_ms = (r->has_bite && r->has_bite2)
                           ? (long)((int32_t)r->bite2_ms - (int32_t)r->bite_ms)
                           : -1L;

    TextConsolePrint(
        console,
        "SHOT,%lu,%lu,%lu,%ld,%ld,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u,%ld,%ld,%u,%lu,%lu,%ld,%ld",
        (unsigned long)r->shot_seq,
        (unsigned long)r->tx_id,
        (unsigned long)r->cmd_ms,
        t_start,
        t_done,
        (unsigned)r->bite_count,
        t_bite,
        dt_done_bite,
        park_mrad,
        park_mod_mrad,
        step_mrad,
        over_mrad,
        MilliInt((double)r->eff_pk),
        (unsigned)r->retries,
        RoundInt((double)r->max_drop_rpm),
        (long)r->iq_pk_max,
        (unsigned)r->end_state,
        (unsigned long)r->feeder_fault,
        (unsigned long)r->friction_fault,
        bite_mod_mrad,
        bite2_dt_ms);
}

void FireTelemetryInit(void)
{
    uint32_t lock = ControlPlatformEnter();
    memset(&window_acc, 0, sizeof(window_acc));
    ShotEventLogInit(&shot_log);
    flog_seq = 0U;
    ControlPlatformExit(lock);
}

bool FireTelemetryHasBiteSince(uint32_t since_ms)
{
    uint32_t lock = ControlPlatformEnter();
    bool hit = ShotEventLogHasBiteSince(&shot_log, since_ms);
    ControlPlatformExit(lock);
    return hit;
}

void FireTelemetryStep(uint32_t now_ms)
{
    memset(&step_ft, 0, sizeof(step_ft));
    memset(&step_fb, 0, sizeof(step_fb));
    memset(&step_pa, 0, sizeof(step_pa));

    if (BENCH_FRICTION_ACTIVE)
    {
        FrictionGetTelemetry(&step_ft);
    }
    if (BENCH_FEEDER_ACTIVE)
    {
        FeederBenchGetStatus(&step_fb);
    }
    float pitch_ang = 0.0f;
    float pitch_target = 0.0f;
    float pitch_err = 0.0f;
    float pitch_trq = 0.0f;
    if (BENCH_FRICTION_GIMBAL_ACTIVE)
    {
        GimbalBenchGetStatus(&step_gb);
        pitch_ang = step_gb.runtime.mechanical_rad[GIMBAL_PITCH];
        pitch_target = (float)step_gb.runtime.control.reference[GIMBAL_PITCH].angle_rad;
        pitch_err = fabsf(step_gb.runtime.control.axis[GIMBAL_PITCH].error_rad);
        pitch_trq = fabsf(step_gb.runtime.control.axis[GIMBAL_PITCH].torque_nm);
        (void)pitch_target;
    }
    else if (BENCH_FRICTION_PITCH_ACTIVE)
    {
        PitchAimGetStatus(&step_pa);
        pitch_ang = step_pa.joint_rad;
        pitch_target = step_pa.core_output.target_rad;
        pitch_err = fabsf(pitch_target - pitch_ang);
        pitch_trq = fabsf(step_pa.core_output.torque_nm);
    }

    float feed_eff = step_fb.jog_active ? fabsf(step_fb.jog_effort) : fabsf(step_fb.feeder.effort);
    float feed_rate = fabsf(step_fb.disk_rate_rad_s);

    ShotEventSample_s sample = {0};
    sample.now_ms = now_ms;
    for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
    {
        sample.ref_rpm[i] = step_ft.status.reference_rpm[i];
        sample.rpm[i] = step_ft.status.feedback[i].rpm;
        sample.current_raw[i] = step_ft.status.feedback[i].current_raw;
    }
    sample.enabled_mask = step_ft.status.enabled_mask;
    sample.online_mask = step_ft.status.online_mask;
    sample.friction_fault = step_ft.status.fault;
    if (step_fb.initialized)
    {
        sample.tx_id = step_fb.transaction_id;
        sample.command_mode = (uint8_t)step_fb.command_mode;
        sample.have_command = step_fb.have_command;
        sample.command_ms = step_fb.command_ms;
        sample.feeder_state = (uint8_t)step_fb.feeder.state;
        sample.feeder_fault = step_fb.feeder.fault;
        sample.completed_indexes = step_fb.feeder.completed_indexes;
        sample.disk_angle_rad = step_fb.disk_angle_rad;
        sample.disk_rate_rad_s = step_fb.disk_rate_rad_s;
        sample.effort = step_fb.feeder.effort;
        sample.jog_active = step_fb.jog_active;
        sample.prestage_active = step_fb.prestage_active;
    }

    uint32_t lock = ControlPlatformEnter();
    if (window_acc.samples == 0U)
    {
        for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
        {
            float rpm = step_ft.status.feedback[i].rpm;
            int32_t iq_abs = abs((int)step_ft.status.feedback[i].current_raw);
            bool sat = (step_ft.status.enabled_mask & (1U << i)) != 0U &&
                       step_ft.tuning.motor[i].current_limit > 0.0f &&
                       fabsf(step_ft.output[i]) >= step_ft.tuning.motor[i].current_limit - 1.0f;
            window_acc.rpm_min[i] = rpm;
            window_acc.rpm_max[i] = rpm;
            window_acc.iq_abs_max[i] = iq_abs;
            window_acc.sat_ms[i] = sat ? 1U : 0U;
        }
        window_acc.feed_eff_abs_max = feed_eff;
        window_acc.feed_rate_abs_max = feed_rate;
        window_acc.pitch_ang_min = pitch_ang;
        window_acc.pitch_ang_max = pitch_ang;
        window_acc.pitch_err_abs_max = pitch_err;
        window_acc.pitch_trq_abs_max = pitch_trq;
    }
    else
    {
        for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
        {
            float rpm = step_ft.status.feedback[i].rpm;
            int32_t iq_abs = abs((int)step_ft.status.feedback[i].current_raw);
            bool sat = (step_ft.status.enabled_mask & (1U << i)) != 0U &&
                       step_ft.tuning.motor[i].current_limit > 0.0f &&
                       fabsf(step_ft.output[i]) >= step_ft.tuning.motor[i].current_limit - 1.0f;
            if (rpm < window_acc.rpm_min[i]) window_acc.rpm_min[i] = rpm;
            if (rpm > window_acc.rpm_max[i]) window_acc.rpm_max[i] = rpm;
            if (iq_abs > window_acc.iq_abs_max[i]) window_acc.iq_abs_max[i] = iq_abs;
            if (sat) ++window_acc.sat_ms[i];
        }
        if (feed_eff > window_acc.feed_eff_abs_max) window_acc.feed_eff_abs_max = feed_eff;
        if (feed_rate > window_acc.feed_rate_abs_max) window_acc.feed_rate_abs_max = feed_rate;
        if (pitch_ang < window_acc.pitch_ang_min) window_acc.pitch_ang_min = pitch_ang;
        if (pitch_ang > window_acc.pitch_ang_max) window_acc.pitch_ang_max = pitch_ang;
        if (pitch_err > window_acc.pitch_err_abs_max) window_acc.pitch_err_abs_max = pitch_err;
        if (pitch_trq > window_acc.pitch_trq_abs_max) window_acc.pitch_trq_abs_max = pitch_trq;
    }
    ++window_acc.samples;
    ShotEventLogStep(&shot_log, &sample);
    ControlPlatformExit(lock);
}

bool FireTelemetryConsoleCommand(TextConsole_s *console, const char *line, uint32_t now_ms)
{
    if (strcmp(line, "flog reset") == 0)
    {
        uint32_t lock = ControlPlatformEnter();
        memset(&window_acc, 0, sizeof(window_acc));
        flog_seq = 0U;
        ControlPlatformExit(lock);
        TextConsolePrint(console, "[OK] flog reset");
        return true;
    }
    if (strcmp(line, "flog shots reset") == 0)
    {
        uint32_t lock = ControlPlatformEnter();
        ShotEventLogResetHistory(&shot_log);
        ControlPlatformExit(lock);
        TextConsolePrint(console, "[OK] flog shots reset");
        return true;
    }
    if (strcmp(line, "flog shots") == 0)
    {
        ShotEventStats_s stats;
        uint32_t lock = ControlPlatformEnter();
        ShotEventLogSnapshot(&shot_log, cmd_shot_buf, SHOT_EVENT_CAPACITY, &stats);
        ControlPlatformExit(lock);
        long unexp_ms = stats.unexpected_bites > 0U ? (long)stats.last_unexpected_bite_ms : -1L;
        TextConsolePrint(
            console,
            "SHOT_META,total=%lu,stored=%lu,unexpected=%lu,last_unexp_ms=%ld",
            (unsigned long)stats.total_count,
            (unsigned long)stats.stored_count,
            (unsigned long)stats.unexpected_bites,
            unexp_ms);
        for (uint32_t i = 0U; i < stats.stored_count; ++i)
        {
            PrintShotRecord(console, &cmd_shot_buf[i]);
        }
        return true;
    }
    if (strcmp(line, "flog") != 0)
    {
        return false;
    }

    memset(&cmd_ft, 0, sizeof(cmd_ft));
    memset(&cmd_rc, 0, sizeof(cmd_rc));
    memset(&cmd_fb, 0, sizeof(cmd_fb));
    memset(&cmd_pa, 0, sizeof(cmd_pa));

    if (BENCH_FRICTION_ACTIVE) FrictionGetTelemetry(&cmd_ft);
    if (BENCH_FRICTION_REMOTE_ACTIVE) FrictionRemoteBenchGetStatus(&cmd_rc);
    if (BENCH_FEEDER_ACTIVE) FeederBenchGetStatus(&cmd_fb);
    memset(&cmd_gb, 0, sizeof(cmd_gb));
    unsigned pitch_state = 0U;
    uint32_t pitch_fault = 0U;
    float cmd_pitch_target = 0.0f;
    float cmd_pitch_ang = 0.0f;
    float cmd_pitch_trq = 0.0f;
    unsigned cmd_pitch_temp = 0U;
    if (BENCH_FRICTION_GIMBAL_ACTIVE)
    {
        GimbalBenchGetStatus(&cmd_gb);
        bool en = (cmd_gb.runtime.control.enabled_mask & (1U << GIMBAL_PITCH)) != 0U;
        pitch_state = cmd_gb.runtime.control.fault != 0U ? 3U : (en ? 2U : 0U);
        pitch_fault = cmd_gb.runtime.control.fault;
        cmd_pitch_target = (float)cmd_gb.runtime.control.reference[GIMBAL_PITCH].angle_rad;
        cmd_pitch_ang = cmd_gb.runtime.mechanical_rad[GIMBAL_PITCH];
        cmd_pitch_trq = fabsf(cmd_gb.runtime.control.axis[GIMBAL_PITCH].torque_nm);
        uint8_t tm = cmd_gb.runtime.motor[GIMBAL_PITCH].mos_temperature_c;
        uint8_t tr = cmd_gb.runtime.motor[GIMBAL_PITCH].rotor_temperature_c;
        cmd_pitch_temp = (unsigned)(tr > tm ? tr : tm);
    }
    else if (BENCH_FRICTION_PITCH_ACTIVE)
    {
        PitchAimGetStatus(&cmd_pa);
        pitch_state = (unsigned)cmd_pa.core_output.state;
        pitch_fault = cmd_pa.core_output.fault;
        cmd_pitch_target = cmd_pa.core_output.target_rad;
        cmd_pitch_ang = cmd_pa.joint_rad;
        cmd_pitch_trq = fabsf(cmd_pa.core_output.torque_nm);
        cmd_pitch_temp = (unsigned)(cmd_pa.temp_rotor_c > cmd_pa.temp_mos_c ? cmd_pa.temp_rotor_c : cmd_pa.temp_mos_c);
    }

    FireWindow_s win;
    uint32_t lock = ControlPlatformEnter();
    win = window_acc;
    memset(&window_acc, 0, sizeof(window_acc));
    ControlPlatformExit(lock);

    if (win.samples == 0U)
    {
        for (unsigned i = 0U; i < FRICTION_MOTOR_COUNT; ++i)
        {
            win.rpm_min[i] = cmd_ft.status.feedback[i].rpm;
            win.rpm_max[i] = cmd_ft.status.feedback[i].rpm;
            win.iq_abs_max[i] = abs((int)cmd_ft.status.feedback[i].current_raw);
        }
        win.feed_eff_abs_max = cmd_fb.jog_active ? fabsf(cmd_fb.jog_effort) : fabsf(cmd_fb.feeder.effort);
        win.feed_rate_abs_max = fabsf(cmd_fb.disk_rate_rad_s);
        win.pitch_ang_min = cmd_pitch_ang;
        win.pitch_ang_max = cmd_pitch_ang;
        win.pitch_err_abs_max = fabsf(cmd_pitch_target - cmd_pitch_ang);
        win.pitch_trq_abs_max = cmd_pitch_trq;
    }

    ++flog_seq;
    bool rc_online = cmd_rc.initialized && cmd_rc.remote.online && cmd_rc.remote.input.valid &&
                     now_ms - cmd_rc.remote.input.received_ms <= FRICTION_REMOTE_TIMEOUT_MS;
    double tgt_rpm = rc_online ? cmd_rc.remote.target_rpm : (double)cmd_ft.status.requested_rpm[0];

    TextConsolePrint(
        console,
        "FLOG1,%lu,%lu,%lu,%u,%u,%u,%u,%ld,%u,%u,%u,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%lu,%lu",
        (unsigned long)flog_seq,
        (unsigned long)now_ms,
        (unsigned long)win.samples,
        rc_online ? 1U : 0U,
        (unsigned)cmd_rc.remote.input.s1,
        (unsigned)cmd_rc.remote.input.s2,
        (unsigned)cmd_rc.remote.gear,
        RoundInt(tgt_rpm),
        (unsigned)cmd_ft.status.online_mask,
        (unsigned)cmd_ft.status.enabled_mask,
        (unsigned)cmd_ft.readiness.ready_mask,
        (unsigned long)cmd_ft.status.fault,
        RoundInt(cmd_ft.status.feedback[0].rpm),
        RoundInt(cmd_ft.status.feedback[1].rpm),
        RoundInt(cmd_ft.status.feedback[2].rpm),
        RoundInt(win.rpm_min[0]),
        RoundInt(win.rpm_min[1]),
        RoundInt(win.rpm_min[2]),
        RoundInt(win.rpm_max[0]),
        RoundInt(win.rpm_max[1]),
        RoundInt(win.rpm_max[2]),
        (long)win.iq_abs_max[0],
        (long)win.iq_abs_max[1],
        (long)win.iq_abs_max[2],
        (unsigned long)win.sat_ms[0],
        (unsigned long)win.sat_ms[1],
        (unsigned long)win.sat_ms[2]);

    TextConsolePrint(
        console,
        "FLOG2,%lu,%u,%lu,%lu,%ld,%ld,%ld,%ld,%u,%u,%u,%u,%lu,%ld,%ld,%ld,%ld,%ld,%u",
        (unsigned long)flog_seq,
        (unsigned)cmd_fb.feeder.state,
        (unsigned long)cmd_fb.feeder.fault,
        (unsigned long)cmd_fb.feeder.completed_indexes,
        MilliInt(win.feed_eff_abs_max),
        MilliInt(win.feed_rate_abs_max),
        MilliInt(cmd_fb.disk_angle_rad),
        RoundInt(cmd_fb.temperature_c),
        cmd_fb.jog_active ? 1U : 0U,
        cmd_fb.jog_reversing ? 1U : 0U,
        cmd_fb.jog_jam_latched ? 1U : 0U,
        pitch_state,
        (unsigned long)pitch_fault,
        MilliInt(cmd_pitch_target),
        MilliInt(cmd_pitch_ang),
        MilliInt(win.pitch_ang_max - win.pitch_ang_min),
        MilliInt(win.pitch_err_abs_max),
        MilliInt(win.pitch_trq_abs_max),
        cmd_pitch_temp);

    lock = ControlPlatformEnter();
    uint32_t unread = ShotEventLogPopUnread(&shot_log, cmd_shot_buf, SHOT_EVENT_CAPACITY);
    ControlPlatformExit(lock);
    for (uint32_t i = 0U; i < unread; ++i)
    {
        PrintShotRecord(console, &cmd_shot_buf[i]);
    }

    return true;
}
