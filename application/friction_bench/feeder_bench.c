#include "../bench_features.h"
#include "feeder_bench.h"
#include "feeder_bench_config.h"
#include "feeder_port.h"
#include "friction.h"
#include "friction_remote_bench.h"
#include "friction_remote_config.h"
#include "fire_telemetry.h"
#include "control_platform.h"
#include <math.h>
#include <string.h>

#define FEEDER_SINGLE_NEEDS_FRICTION (!FEEDER_BENCH_STANDALONE_DRY_RUN && (FEEDER_SINGLE_REQUIRE_FRICTION != 0))

static FeederDrive_s drive;
static FeederControl_s feeder;
static FirePermission_s permission;

static uint32_t transaction_id = 1U;
static uint32_t command_ms;
static uint32_t last_ms;
static FeederMode_e command_mode = FEEDER_OFF;
static bool have_command;
static bool port_ready;
static bool drive_configured;
static bool feeder_configured;
static bool permission_configured;
static bool initialized;
static bool remote_owner_active;
static bool remote_armed;
static bool remote_trigger_latched;
static bool remote_press_pending;
static bool remote_stop_off_sent;
static uint32_t remote_press_since_ms;
static bool remote_jog_active;
static bool remote_jog_pending;
static uint32_t remote_jog_since_ms;
static uint32_t remote_jog_last_ms;
static float remote_jog_rate_target;
static float remote_jog_integral;
static float remote_jog_rate_filt;
static float remote_jog_effort;
static bool remote_jog_reversing;
static uint32_t remote_jog_reverse_since_ms;
static bool remote_jog_jam_pending;
static uint32_t remote_jog_jam_since_ms;
static uint8_t remote_jog_retries;
static bool remote_jog_jam_latched;
static const uint32_t kJogPreFaultMask = FEEDER_JAM | FEEDER_MOVE_TIMEOUT | FEEDER_TIMING;
static const uint32_t kJogPostFaultMask = FEEDER_JAM | FEEDER_MOVE_TIMEOUT | FEEDER_TIMING;
static bool remote_jog_rearm_pending;
static bool delivery_active;
static uint32_t delivery_start_ms;
static uint32_t delivery_start_indexes;
static bool delivery_waiting_confirm;
static uint32_t delivery_done_ms;
static uint8_t delivery_supplemental_used;
static bool remote_shot_queued;
static uint32_t remote_shot_queued_ms;
static bool brake_active;
static bool prestage_pending;
static bool prestage_active;
static bool prestage_sync_pending;
static bool usb_shot_queued;
static uint32_t usb_shot_queued_ms;
#if FEEDER_STOP_ON_BITE && !FEEDER_BENCH_STANDALONE_DRY_RUN
static uint32_t brake_until_ms;
static double brake_target_rad;
#if FEEDER_PRESTAGE_ENABLE
static uint32_t prestage_start_ms;
static uint32_t prestage_last_ms;
static double prestage_target_rad;
static float prestage_rate_target;
static float prestage_integral;
static bool prestage_settling;
static uint32_t prestage_settle_since_ms;
#endif
#endif

static void ClearPostShotState(void)
{
    brake_active = false;
    prestage_pending = false;
    prestage_active = false;
    prestage_sync_pending = false;
#if FEEDER_STOP_ON_BITE && !FEEDER_BENCH_STANDALONE_DRY_RUN && FEEDER_PRESTAGE_ENABLE
    prestage_rate_target = 0.0f;
    prestage_integral = 0.0f;
    prestage_settling = false;
#endif
}

static bool PostShotBusy(void)
{
    return brake_active || prestage_pending || prestage_active || prestage_sync_pending;
}

static void Commit(FeederMode_e mode, uint32_t now_ms)
{
    transaction_id = transaction_id == UINT32_MAX ? 1U : transaction_id + 1U;
    command_mode = mode;
    command_ms = now_ms;
    have_command = true;
}

static void ClearDeliveryState(void)
{
    delivery_active = false;
    delivery_waiting_confirm = false;
    delivery_supplemental_used = 0U;
}

static bool FrictionAllRunningHealthy(const Friction_Telemetry_s *ft)
{
    return !FEEDER_BENCH_STANDALONE_DRY_RUN &&
           ft->status.fault == 0U &&
           ft->status.enabled_mask == (uint8_t)FRICTION_ALL_MOTORS &&
           ft->status.online_mask == (uint8_t)FRICTION_ALL_MOTORS;
}

static void StartOperatorSingleLocked(uint32_t now_ms, bool enable_delivery)
{
    ClearPostShotState();
    usb_shot_queued = false;
    delivery_active = enable_delivery;
    delivery_start_ms = now_ms;
    delivery_start_indexes = feeder.status.completed_indexes;
    delivery_waiting_confirm = false;
    delivery_supplemental_used = 0U;
    Commit(FEEDER_SINGLE, now_ms);
}

static void StartOperatorSingle(uint32_t now_ms, bool enable_delivery)
{
    uint32_t lock = ControlPlatformEnter();
    StartOperatorSingleLocked(now_ms, enable_delivery);
    ControlPlatformExit(lock);
}

static void KeepFeederIdleDuringJog(const FireCondition_s *friction_cond,
                                    const FireCondition_s *feeder_cond,
                                    const FeederFeedback_s *feedback,
                                    uint32_t now)
{
    if (!have_command || command_mode != FEEDER_OFF)
    {
        Commit(FEEDER_OFF, now);
    }
    const FireRequest_s fire_request =
    {
        .id = transaction_id,
        .received_ms = now,
        .valid = have_command,
        .requested = false,
    };
    FireInputs_s inputs = {0};
    inputs.friction = *friction_cond;
    inputs.feeder = *feeder_cond;
    FirePermissionStep(&permission, &fire_request, &inputs, now);

    const FeederRequest_s feeder_request =
    {
        .mode = FEEDER_OFF,
        .id = transaction_id,
        .received_ms = now,
        .authorized = false,
    };
    FeederControlStep(&feeder, &feeder_request, feedback, now);
}



static void StopJog(uint32_t now)
{
    if (remote_jog_active)
    {
        remote_jog_active = false;
        remote_jog_rate_target = 0.0f;
        remote_jog_integral = 0.0f;
        remote_jog_rate_filt = 0.0f;
        remote_jog_effort = 0.0f;
        /* Sync FeederControl target to current angle so single-shot resumes cleanly. */
        ClearDeliveryState();
        ClearPostShotState();
        remote_shot_queued = false;
        usb_shot_queued = false;
        Commit(FEEDER_OFF, now);
        remote_stop_off_sent = false;
    }
    remote_jog_pending = false;
    remote_jog_reversing = false;
    remote_jog_jam_pending = false;
    remote_jog_retries = 0U;
}

static bool StepRemoteJog(const Friction_Telemetry_s *ft, const FireCondition_s *friction_cond,
                          const FireCondition_s *feeder_cond, const FeederFeedback_s *feedback,
                          bool drive_available, uint32_t now)
{
    if (!BENCH_FRICTION_REMOTE_ACTIVE || ft->command_source != FRICTION_SOURCE_REMOTE)
    {
        remote_jog_jam_latched = false;
        remote_jog_rearm_pending = false;
        StopJog(now);
        return false;
    }
    FrictionRemoteBenchStatus_s rc;
    FrictionRemoteBenchGetStatus(&rc);
    bool rc_online = rc.initialized && rc.remote.online && rc.remote.input.valid &&
                     now - rc.remote.input.received_ms <= FRICTION_REMOTE_TIMEOUT_MS;
    bool trig_valid = false;
    float trig = 0.0f;
    if (rc_online)
    {
        if (FEEDER_REMOTE_TRIGGER_SOURCE == 0U)
        {
            trig_valid = rc.remote.input.wheel_valid;
            trig = rc.remote.input.wheel * (float)FEEDER_REMOTE_TRIGGER_DIRECTION;
        }
        else if (FEEDER_REMOTE_TRIGGER_SOURCE <= DBUS_CHANNEL_COUNT)
        {
            trig_valid = true;
            trig = rc.remote.input.channel[FEEDER_REMOTE_TRIGGER_SOURCE - 1U] *
                   (float)FEEDER_REMOTE_TRIGGER_DIRECTION;
        }
    }
    bool held_up = (FEEDER_ENABLE_REMOTE_JOG != 0) && trig_valid && trig <= -FEEDER_REMOTE_TRIGGER_HIGH;
    bool safe_motor = drive_available && feedback->valid &&
                      isfinite(feedback->rate_rad_s) && isfinite(feedback->temperature_c) &&
                      feedback->temperature_c < 80.0f;

    if (!held_up)
    {
        const bool was_jog_active = remote_jog_active;
        const bool was_jam_latched = remote_jog_jam_latched;
        const bool pre_fault_ok = (feeder.status.fault & ~kJogPreFaultMask) == 0U;
        remote_jog_jam_latched = false;
        StopJog(now);
        if (was_jog_active && !was_jam_latched && safe_motor &&
            pre_fault_ok && (!FEEDER_SINGLE_NEEDS_FRICTION || ft->status.fault == 0U) &&
            (feeder.status.state != FEEDER_READY || permission.status.needs_off || !remote_armed))
        {
            remote_jog_rearm_pending = true;
        }
        return false;
    }
    if (!safe_motor)
    {
        remote_jog_rearm_pending = false;
        StopJog(now);
        return false;
    }
    if (remote_jog_jam_latched)
    {
        KeepFeederIdleDuringJog(friction_cond, feeder_cond, feedback, now);
        DmMitFrame_s frame;
        if (FeederDriveStep(&drive, false, 0.0f, now, &frame))
        {
            (void)FeederPortSend(&frame);
        }
        return true;
    }
    if (!remote_jog_active)
    {
        if (!remote_jog_pending)
        {
            remote_jog_pending = true;
            remote_jog_since_ms = now;
            return false;
        }
        if (now - remote_jog_since_ms < FEEDER_REMOTE_DEBOUNCE_MS)
        {
            return false;
        }
        remote_jog_active = true;
        remote_jog_pending = false;
        remote_jog_reversing = false;
        remote_jog_jam_pending = false;
        remote_jog_retries = 0U;
        remote_jog_last_ms = now;
        remote_jog_rate_target = 0.0f;
        remote_jog_integral = 0.0f;
        remote_jog_rate_filt = feedback->rate_rad_s;
        ClearDeliveryState();
        ClearPostShotState();
        remote_shot_queued = false;
        usb_shot_queued = false;
        Commit(FEEDER_OFF, now);
    }

    static const FeederConfig_s cfg = FEEDER_CONTROL_CONFIG;
    if (remote_jog_reversing && now - remote_jog_reverse_since_ms >= cfg.reverse_ms)
    {
        remote_jog_reversing = false;
        remote_jog_rate_target = 0.0f;
        remote_jog_integral = 0.0f;
        remote_jog_jam_pending = false;
    }

    uint32_t dt = now - remote_jog_last_ms;
    remote_jog_last_ms = now;
    if (dt == 0U || dt > 10U)
    {
        dt = 1U;
    }
    float seconds = (float)dt * 0.001f;
    float desired_rate = remote_jog_reversing ? -cfg.reverse_rate_rad_s : FEEDER_JOG_RATE_RAD_S;
    float step = FEEDER_JOG_ACCEL_RAD_S2 * seconds;
    float diff = desired_rate - remote_jog_rate_target;
    if (diff > step) diff = step;
    if (diff < -step) diff = -step;
    remote_jog_rate_target += diff;

    remote_jog_rate_filt += 0.20f * (feedback->rate_rad_s - remote_jog_rate_filt);
    float rate_err = remote_jog_rate_target - remote_jog_rate_filt;
    float cand = remote_jog_integral + cfg.rate_ki * rate_err * seconds;
    if (cand > cfg.integral_limit) cand = cfg.integral_limit;
    if (cand < -cfg.integral_limit) cand = -cfg.integral_limit;
    float raw = cfg.rate_kp * rate_err + cand;
    if (fabsf(raw) <= cfg.effort_limit || raw * rate_err < 0.0f)
    {
        remote_jog_integral = cand;
    }
    float effort = cfg.rate_kp * rate_err + remote_jog_integral;
    if (effort > cfg.effort_limit) effort = cfg.effort_limit;
    if (effort < -cfg.effort_limit) effort = -cfg.effort_limit;

    if (!remote_jog_reversing)
    {
        if (feedback->rate_rad_s >= 1.5f)
        {
            remote_jog_retries = 0U;
        }
        bool blocked = fabsf(feedback->rate_rad_s) < cfg.jam_rate_rad_s &&
                       fabsf(effort) >= cfg.jam_effort;
        if (!blocked)
        {
            remote_jog_jam_pending = false;
        }
        else if (!remote_jog_jam_pending)
        {
            remote_jog_jam_pending = true;
            remote_jog_jam_since_ms = now;
        }
        else if (now - remote_jog_jam_since_ms >= cfg.jam_ms)
        {
            if (remote_jog_retries >= cfg.max_retries)
            {
                remote_jog_jam_latched = true;
                remote_jog_rearm_pending = false;
                StopJog(now);
                KeepFeederIdleDuringJog(friction_cond, feeder_cond, feedback, now);
                DmMitFrame_s frame;
                if (FeederDriveStep(&drive, false, 0.0f, now, &frame))
                {
                    (void)FeederPortSend(&frame);
                }
                return true;
            }
            ++remote_jog_retries;
            remote_jog_reversing = true;
            remote_jog_reverse_since_ms = now;
            remote_jog_jam_pending = false;
            remote_jog_rate_target = 0.0f;
            remote_jog_integral = 0.0f;
            effort = 0.0f;
        }
    }

    KeepFeederIdleDuringJog(friction_cond, feeder_cond, feedback, now);
    remote_jog_effort = effort;
    DmMitFrame_s frame;
    if (FeederDriveStep(&drive, true, effort, now, &frame))
    {
        (void)FeederPortSend(&frame);
    }
    return true;
}

static void PollRemoteTrigger(const Friction_Telemetry_s *ft, bool drive_available, uint32_t now)
{
    if (!BENCH_FRICTION_REMOTE_ACTIVE)
    {
        return;
    }
    if (ft->command_source != FRICTION_SOURCE_REMOTE)
    {
        if (remote_owner_active)
        {
            remote_owner_active = false;
            remote_armed = false;
            remote_trigger_latched = false;
            remote_press_pending = false;
            remote_stop_off_sent = false;
            remote_jog_rearm_pending = false;
            remote_shot_queued = false;
            usb_shot_queued = false;
            ClearPostShotState();
            ClearDeliveryState();
            Commit(FEEDER_OFF, now);
        }
        return;
    }
    remote_owner_active = true;
    FrictionRemoteBenchStatus_s rc;
    FrictionRemoteBenchGetStatus(&rc);
    bool rc_online = rc.initialized && rc.remote.online && rc.remote.input.valid &&
                     now - rc.remote.input.received_ms <= FRICTION_REMOTE_TIMEOUT_MS;
    bool trig_valid = false;
    float trig = 0.0f;
    if (rc_online)
    {
        if (FEEDER_REMOTE_TRIGGER_SOURCE == 0U)
        {
            trig_valid = rc.remote.input.wheel_valid;
            trig = rc.remote.input.wheel * (float)FEEDER_REMOTE_TRIGGER_DIRECTION;
        }
        else if (FEEDER_REMOTE_TRIGGER_SOURCE <= DBUS_CHANNEL_COUNT)
        {
            trig_valid = true;
            trig = rc.remote.input.channel[FEEDER_REMOTE_TRIGGER_SOURCE - 1U] *
                   (float)FEEDER_REMOTE_TRIGGER_DIRECTION;
        }
    }
    bool centered = trig_valid && fabsf(trig) <= FEEDER_REMOTE_TRIGGER_LOW;
    bool pressed = trig_valid && trig >= FEEDER_REMOTE_TRIGGER_HIGH;

    if (!rc_online || !trig_valid || (FEEDER_SINGLE_NEEDS_FRICTION && rc.remote.needs_off))
    {
        remote_armed = false;
        remote_trigger_latched = false;
        remote_press_pending = false;
        remote_stop_off_sent = false;
        remote_jog_rearm_pending = false;
        remote_shot_queued = false;
        usb_shot_queued = false;
        ClearPostShotState();
        if (!have_command || command_mode != FEEDER_OFF)
        {
            ClearDeliveryState();
            Commit(FEEDER_OFF, now);
        }
        return;
    }

    const bool enable_delivery = FrictionAllRunningHealthy(ft);
    if (!FEEDER_SINGLE_NEEDS_FRICTION || rc.remote.group == 0U)
    {
        if (FEEDER_SINGLE_NEEDS_FRICTION)
        {
            remote_jog_rearm_pending = false;
            remote_shot_queued = false;
            usb_shot_queued = false;
            ClearPostShotState();
        }
        else if (rc.remote.group == 0U)
        {
            usb_shot_queued = false;
            if (!FrictionAllRunningHealthy(ft))
            {
                ClearPostShotState();
            }
        }
        if (centered)
        {
            remote_armed = true;
            remote_trigger_latched = false;
            remote_press_pending = false;
            if (feeder.status.state == FEEDER_FAULT ||
                (permission.status.needs_off && now - command_ms >= 2U))
            {
                remote_stop_off_sent = false;
            }
            /* Two-step rearm: tick 1 clears feeder FAULT -> READY; tick 2 sees
             * feeder healthy and clears permission.needs_off -> 0. */
            bool feeder_healthy_now = drive_available && feeder.status.fault == 0U &&
                                      feeder.status.state == FEEDER_READY;
            bool friction_ok = !FEEDER_SINGLE_NEEDS_FRICTION || ft->status.fault == 0U;
            bool stop_state_needs_off = !FEEDER_SINGLE_NEEDS_FRICTION
                ? (feeder.status.state == FEEDER_FAULT || feeder.status.state == FEEDER_DISABLED)
                : (feeder.status.state != FEEDER_READY);
            bool need_rearm_off = !have_command ||
                                  (FEEDER_SINGLE_NEEDS_FRICTION && command_mode != FEEDER_OFF) ||
                                  (drive_available && !remote_stop_off_sent &&
                                   (stop_state_needs_off ||
                                    (permission.status.needs_off && feeder_healthy_now && friction_ok)));
            if (need_rearm_off)
            {
                Commit(FEEDER_OFF, now);
                if (feeder_healthy_now && friction_ok && !permission.status.needs_off)
                {
                    remote_stop_off_sent = true;
                }
            }
            else if (feeder_healthy_now && !permission.status.needs_off)
            {
                remote_stop_off_sent = true;
            }
            if (!FEEDER_SINGLE_NEEDS_FRICTION)
            {
                remote_jog_rearm_pending = false;
                if (remote_shot_queued && now - remote_shot_queued_ms > FEEDER_REMOTE_QUEUE_MS)
                {
                    remote_shot_queued = false;
                }
                if (remote_shot_queued && remote_armed &&
                    feeder.status.state == FEEDER_READY && !delivery_active && !PostShotBusy() &&
                    !permission.status.needs_off)
                {
                    remote_shot_queued = false;
                    StartOperatorSingle(now, enable_delivery);
                }
                return;
            }
        }
        else if (FEEDER_SINGLE_NEEDS_FRICTION)
        {
            remote_armed = false;
            remote_trigger_latched = false;
            remote_press_pending = false;
            remote_stop_off_sent = false;
            if (!have_command || command_mode != FEEDER_OFF)
            {
                Commit(FEEDER_OFF, now);
            }
        }
        if (FEEDER_SINGLE_NEEDS_FRICTION)
        {
            return;
        }
    }

    /* Running group (or any group when FEEDER_SINGLE_NEEDS_FRICTION == 0). */
    remote_stop_off_sent = false;
    if (remote_jog_rearm_pending)
    {
        bool feeder_healthy_now = drive_available && feeder.status.fault == 0U &&
                                  feeder.status.state == FEEDER_READY;
        bool friction_ok = !FEEDER_SINGLE_NEEDS_FRICTION || ft->status.fault == 0U;
        if (!friction_ok || !drive_available ||
            (feeder.status.fault & ~kJogPostFaultMask) != 0U)
        {
            remote_jog_rearm_pending = false;
        }
        else if (centered && command_ms != now)
        {
            if (feeder.status.state == FEEDER_FAULT ||
                (feeder_healthy_now && permission.status.needs_off))
            {
                /* Tick N+1 clears jog-gap FEEDER_TIMING / prior jam -> READY;
                 * Tick N+2 clears permission.needs_off -> 0. */
                Commit(FEEDER_OFF, now);
            }
            else if (feeder_healthy_now && !permission.status.needs_off)
            {
                remote_armed = true;
                remote_trigger_latched = false;
                remote_press_pending = false;
                remote_jog_rearm_pending = false;
            }
        }
        return;
    }
    if (feeder.status.state == FEEDER_FAULT)
    {
        remote_armed = false;
        remote_press_pending = false;
        remote_shot_queued = false;
        usb_shot_queued = false;
        return;
    }
    if (!remote_armed)
    {
        remote_shot_queued = false;
        return;
    }
    if (permission.status.needs_off)
    {
        remote_shot_queued = false;
    }
    if (remote_shot_queued && now - remote_shot_queued_ms > FEEDER_REMOTE_QUEUE_MS)
    {
        remote_shot_queued = false;
    }

    const bool ready_now =
        (!FEEDER_SINGLE_NEEDS_FRICTION || ft->readiness.all_ready != 0U) &&
        feeder.status.state == FEEDER_READY &&
        !delivery_active &&
        !PostShotBusy() &&
        !permission.status.needs_off;

    if (remote_trigger_latched)
    {
        if (centered)
        {
            remote_trigger_latched = false;
            remote_press_pending = false;
        }
        if (remote_shot_queued && ready_now)
        {
            remote_shot_queued = false;
            StartOperatorSingle(now, enable_delivery);
        }
        return;
    }
    if (!pressed)
    {
        remote_press_pending = false;
        if (remote_shot_queued && ready_now)
        {
            remote_shot_queued = false;
            StartOperatorSingle(now, enable_delivery);
        }
        return;
    }
    if (!remote_press_pending)
    {
        remote_press_pending = true;
        remote_press_since_ms = now;
        if (remote_shot_queued && ready_now)
        {
            remote_shot_queued = false;
            StartOperatorSingle(now, enable_delivery);
        }
        return;
    }
    if (now - remote_press_since_ms >= FEEDER_REMOTE_DEBOUNCE_MS)
    {
        remote_trigger_latched = true;
        remote_press_pending = false;
        if (ready_now)
        {
            remote_shot_queued = false;
            StartOperatorSingle(now, enable_delivery);
        }
        else if (!permission.status.needs_off &&
                 (!FEEDER_SINGLE_NEEDS_FRICTION || ft->readiness.all_ready != 0U ||
                  feeder.status.state != FEEDER_READY || delivery_active || PostShotBusy()))
        {
            remote_shot_queued = true;
            remote_shot_queued_ms = now;
        }
        return;
    }
    if (remote_shot_queued && ready_now)
    {
        remote_shot_queued = false;
        StartOperatorSingle(now, enable_delivery);
    }
}

void FeederBenchInit(void)
{
    if (!BENCH_FEEDER_ACTIVE)
    {
        return;
    }
    static const DmMitDriveConfig_s drive_cfg = FEEDER_DRIVE_CONFIG;
    static const FeederConfig_s feeder_cfg = FEEDER_CONTROL_CONFIG;
    static const FirePermissionConfig_s perm_cfg = FEEDER_PERMISSION_CONFIG;
    port_ready = FeederPortInit(FEEDER_ESC_ID, FEEDER_MASTER_ID);
    const uint32_t now = ControlPlatformNowMs();
    drive_configured = FeederDriveInit(&drive, &drive_cfg, FEEDER_TORQUE_LIMIT_NM, now);
    feeder_configured = FeederControlInit(&feeder, &feeder_cfg);
    permission_configured = FirePermissionInit(&permission, &perm_cfg);
    /* Fail-closed: any missing confirmation leaves the state machines latched
     * unconfigured; the drive never produces a torque frame. */
    initialized = true;
}

#if !FEEDER_BENCH_STANDALONE_DRY_RUN
static bool ComputeBrakeEffort(double target_rad, const FeederFeedback_s *feedback, float *effort_out)
{
    float brake_err = (float)(target_rad - feedback->angle_rad);
    float brake_nm = brake_err * FEEDER_BRAKE_KP_NM_RAD -
                     feedback->rate_rad_s * FEEDER_BRAKE_KD_NM_S_RAD;
    float brake_eff = brake_nm / FEEDER_TORQUE_LIMIT_NM;
    if (!isfinite(brake_eff))
    {
        return false;
    }
    *effort_out = fmaxf(-FEEDER_BRAKE_MAX_EFFORT,
                        fminf(FEEDER_BRAKE_MAX_EFFORT, brake_eff));
    return true;
}

#if FEEDER_STOP_ON_BITE && FEEDER_PRESTAGE_ENABLE
static void StopPrestageMotion(void)
{
    prestage_active = false;
    prestage_rate_target = 0.0f;
    prestage_integral = 0.0f;
    prestage_settling = false;
}

static void BeginPrestage(uint32_t now)
{
    prestage_active = true;
    prestage_start_ms = now;
    prestage_last_ms = now;
    prestage_target_rad = brake_target_rad + (double)FEEDER_PRESTAGE_RAD;
    prestage_rate_target = 0.0f;
    prestage_integral = 0.0f;
    prestage_settling = false;
}

static void StepPrestage(const FeederFeedback_s *feedback, bool can_hold, bool drive_available,
                         uint32_t now, bool *drive_en, float *drive_eff)
{
    if (!can_hold || feeder.status.state != FEEDER_READY || *drive_en)
    {
        StopPrestageMotion();
        if (feeder.status.fault == 0U && drive_available && feedback->valid)
        {
            prestage_sync_pending = true;
            Commit(FEEDER_OFF, now);
        }
        return;
    }
    if (FireTelemetryHasBiteSince(prestage_start_ms))
    {
        StopPrestageMotion();
        prestage_pending = false;
        brake_active = true;
        brake_until_ms = now + FEEDER_BRAKE_MS;
        brake_target_rad = feedback->angle_rad;
        Commit(FEEDER_OFF, now);
        if (ComputeBrakeEffort(brake_target_rad, feedback, drive_eff))
        {
            *drive_en = true;
        }
        return;
    }

    float err = (float)(prestage_target_rad - feedback->angle_rad);
    bool at_target = isfinite(err) &&
                     fabsf(err) <= FEEDER_PRESTAGE_TOL_RAD &&
                     fabsf(feedback->rate_rad_s) <= FEEDER_PRESTAGE_RATE_TOL_RAD_S;
    if (!at_target)
    {
        prestage_settling = false;
    }
    else if (!prestage_settling)
    {
        prestage_settling = true;
        prestage_settle_since_ms = now;
    }

    bool done = !isfinite(err) ||
                (prestage_settling && now - prestage_settle_since_ms >= FEEDER_PRESTAGE_SETTLE_MS) ||
                (now - prestage_start_ms >= FEEDER_PRESTAGE_TIMEOUT_MS);
    if (done)
    {
        StopPrestageMotion();
        prestage_sync_pending = true;
        Commit(FEEDER_OFF, now);
        return;
    }

    uint32_t dt = now - prestage_last_ms;
    prestage_last_ms = now;
    if (dt == 0U || dt > 10U)
    {
        dt = 1U;
    }
    float seconds = (float)dt * 0.001f;
    float desired_rate = err * FEEDER_PRESTAGE_KP_S;
    if (desired_rate > FEEDER_PRESTAGE_RATE_RAD_S) desired_rate = FEEDER_PRESTAGE_RATE_RAD_S;
    if (desired_rate < -FEEDER_PRESTAGE_RATE_RAD_S) desired_rate = -FEEDER_PRESTAGE_RATE_RAD_S;

    float step = FEEDER_PRESTAGE_ACCEL_RAD_S2 * seconds;
    float diff = desired_rate - prestage_rate_target;
    if (diff > step) diff = step;
    if (diff < -step) diff = -step;
    prestage_rate_target += diff;

    float rate_err = prestage_rate_target - feedback->rate_rad_s;
    float cand = prestage_integral + FEEDER_PRESTAGE_RATE_KI * rate_err * seconds;
    if (cand > FEEDER_PRESTAGE_INTEGRAL_LIMIT) cand = FEEDER_PRESTAGE_INTEGRAL_LIMIT;
    if (cand < -FEEDER_PRESTAGE_INTEGRAL_LIMIT) cand = -FEEDER_PRESTAGE_INTEGRAL_LIMIT;
    float raw = FEEDER_PRESTAGE_RATE_KP * rate_err + cand;
    if (isfinite(raw) &&
        (fabsf(raw) <= FEEDER_PRESTAGE_MAX_EFFORT || raw * rate_err < 0.0f))
    {
        prestage_integral = cand;
    }
    float eff = FEEDER_PRESTAGE_RATE_KP * rate_err + prestage_integral;
    if (isfinite(eff))
    {
        *drive_eff = fmaxf(-FEEDER_PRESTAGE_MAX_EFFORT,
                           fminf(FEEDER_PRESTAGE_MAX_EFFORT, eff));
        *drive_en = true;
    }
}
#endif
#endif

void FeederBenchTask(void)
{
    if (!BENCH_FEEDER_ACTIVE || !initialized)
    {
        return;
    }
    const uint32_t now = ControlPlatformNowMs();
    last_ms = now;

    /* 1. Drain queued MIT feedback into the drive state machine. */
    FeederPortCan_s can;
    while (FeederPortPop(&can))
    {
        FeederDriveReceive(&drive, &can.frame, can.received_ms, now);
    }

    if (!port_ready || !drive_configured)
    {
        return; /* No bus or rejected drive config: no frames, ever. */
    }

    /* 2. Disk-domain feedback snapshot. */
    FeederFeedback_s feedback;
    FeederDriveGetFeedback(&drive, &feedback);

    /* 3. Friction wheel source condition (speed readiness only, never sole grant). */
    Friction_Telemetry_s ft;
    FrictionGetTelemetry(&ft);

    /* 4. Feeder condition: state machine READY AND motor available. */
    const bool drive_available = FeederDriveAvailable(&drive, now);
    const bool feeder_ready = feeder.status.state == FEEDER_READY && drive_available;
    const FireCondition_s feeder_cond =
    {
        .received_ms = feedback.received_ms,
        .valid = feedback.valid,
        .healthy = drive_available && feeder.status.fault == 0U,
        .ready = feeder_ready,
    };

    if (!feeder_configured || !permission_configured)
    {
        /* Fail-closed: keep the motor disabled even if feedback is fresh. */
        DmMitFrame_s frame;
        if (FeederDriveStep(&drive, false, 0.0f, now, &frame))
        {
            (void)FeederPortSend(&frame);
        }
        return;
    }

#if !FEEDER_SINGLE_NEEDS_FRICTION
    const FireCondition_s friction_cond =
    {
        .received_ms = now,
        .valid = true,
        .healthy = true,
        .ready = true,
    };
#else
    const bool same_granted_tx =
        permission.status.permitted &&
        permission.have_request &&
        permission.last_request_id == transaction_id &&
        have_command &&
        command_mode == FEEDER_SINGLE;
    const bool friction_running_healthy = FrictionAllRunningHealthy(&ft);
    const FireCondition_s friction_cond =
    {
        .received_ms = ft.sample_ms,
        .valid = ft.initialized != 0U,
        .healthy = ft.status.fault == 0U,
        .ready = (ft.readiness.all_ready != 0U) ||
                 (same_granted_tx && friction_running_healthy),
    };
#endif

    if (StepRemoteJog(&ft, &friction_cond, &feeder_cond, &feedback, drive_available, now))
    {
        return;
    }

    PollRemoteTrigger(&ft, drive_available, now);

    {
        uint32_t lock = ControlPlatformEnter();
        if (usb_shot_queued)
        {
            if (feeder.status.state == FEEDER_FAULT || permission.status.needs_off ||
                now - usb_shot_queued_ms > FEEDER_REMOTE_QUEUE_MS)
            {
                usb_shot_queued = false;
            }
            else if (!PostShotBusy() && !delivery_active &&
                     feeder.status.state == FEEDER_READY &&
                     (!FEEDER_SINGLE_NEEDS_FRICTION || ft.readiness.all_ready != 0U))
            {
                usb_shot_queued = false;
                StartOperatorSingleLocked(now, FrictionAllRunningHealthy(&ft));
            }
        }
        ControlPlatformExit(lock);
    }

    /* 5. Per-index permission arbitration. The latched operator command is
     * treated as freshly renewed every control cycle (same transaction ID renews
     * its lease, per offline-control.md); a one-shot USB word never expires its
     * own motion. Physical/operator timeout is still bounded by the feeder's
     * move_timeout_ms and the permission's arming rules, and any fault requires a
     * fresh explicit OFF. */
    const FireRequest_s fire_request =
    {
        .id = transaction_id,
        .received_ms = now,
        .valid = have_command,
        .requested = have_command && command_mode == FEEDER_SINGLE,
    };
    FireInputs_s inputs = {0};
    inputs.friction = friction_cond;
    inputs.feeder = feeder_cond;
    FirePermissionStep(&permission, &fire_request, &inputs, now);

    /* 6. Feeder progression: SINGLE / OFF only, one lease per fresh ID. */
    const FeederRequest_s feeder_request =
    {
        .mode = command_mode,
        .id = transaction_id,
        .received_ms = now,
        .authorized = permission.status.permitted,
    };
    FeederControlStep(&feeder, &feeder_request, &feedback, now);
    if (prestage_sync_pending &&
        (feeder.status.fault != 0U ||
         (feeder.status.state == FEEDER_READY && have_command && command_mode == FEEDER_OFF)))
    {
        prestage_sync_pending = false;
    }

    if (feeder.status.fault != 0U || FEEDER_BENCH_STANDALONE_DRY_RUN ||
        (have_command && command_mode == FEEDER_OFF))
    {
        ClearDeliveryState();
        if (feeder.status.fault != 0U || FEEDER_BENCH_STANDALONE_DRY_RUN)
        {
            ClearPostShotState();
            usb_shot_queued = false;
        }
    }
    else if (delivery_active)
    {
        if (FireTelemetryHasBiteSince(delivery_start_ms))
        {
            ClearDeliveryState();
#if FEEDER_STOP_ON_BITE && !FEEDER_BENCH_STANDALONE_DRY_RUN
            if ((feeder.status.state == FEEDER_ADVANCE || feeder.status.state == FEEDER_SETTLE) &&
                feedback.valid && isfinite(feedback.angle_rad))
            {
                brake_active = true;
                brake_until_ms = now + FEEDER_BRAKE_MS;
                brake_target_rad = feedback.angle_rad;
                prestage_pending = (FEEDER_PRESTAGE_ENABLE != 0);
                prestage_active = false;
                prestage_sync_pending = false;
                Commit(FEEDER_OFF, now);
            }
#endif
        }
        else if (feeder.status.state == FEEDER_READY &&
                 feeder.status.completed_indexes != delivery_start_indexes)
        {
            if (!delivery_waiting_confirm)
            {
                delivery_waiting_confirm = true;
                delivery_done_ms = now;
            }
            else if (now - delivery_done_ms >= FEEDER_BITE_CONFIRM_MS)
            {
                if (delivery_supplemental_used < FEEDER_MAX_SUPPLEMENTAL_INDEXES &&
                    ft.readiness.all_ready != 0U && ft.status.fault == 0U &&
                    drive_available && !permission.status.needs_off)
                {
                    ++delivery_supplemental_used;
                    delivery_start_indexes = feeder.status.completed_indexes;
                    delivery_waiting_confirm = false;
                    Commit(FEEDER_SINGLE, now);
                }
                else
                {
                    ClearDeliveryState();
                }
            }
        }
    }

    /* 7. Map normalized effort (active brake / light READY hold / move) to DM torque. */
    bool drive_en = feeder.status.enabled;
    float drive_eff = feeder.status.effort;
#if !FEEDER_BENCH_STANDALONE_DRY_RUN
    const bool can_hold =
        feeder.status.fault == 0U && drive_available && feedback.valid &&
        ft.status.fault == 0U && ft.status.enabled_mask == (uint8_t)FRICTION_ALL_MOTORS;
    if (brake_active)
    {
        if (!can_hold ||
            (feeder.status.state != FEEDER_READY && !(have_command && command_mode == FEEDER_OFF)))
        {
            ClearPostShotState();
        }
        else if ((int32_t)(now - brake_until_ms) >= 0)
        {
            brake_active = false;
#if FEEDER_STOP_ON_BITE && FEEDER_PRESTAGE_ENABLE
            if (prestage_pending)
            {
                prestage_pending = false;
                if (feeder.status.state == FEEDER_READY && isfinite(brake_target_rad))
                {
                    BeginPrestage(now);
                }
            }
#endif
        }
        else if (ComputeBrakeEffort(brake_target_rad, &feedback, &drive_eff))
        {
            drive_en = true;
        }
    }
#if FEEDER_STOP_ON_BITE && FEEDER_PRESTAGE_ENABLE
    if (!brake_active && prestage_active)
    {
        StepPrestage(&feedback, can_hold, drive_available, now, &drive_en, &drive_eff);
    }
#endif
#if FEEDER_HOLD_ENABLE
    if (!brake_active && !prestage_active && !drive_en &&
        feeder.status.state == FEEDER_READY && can_hold)
    {
        double hold_target = prestage_sync_pending ? feedback.angle_rad : feeder.status.target_rad;
        float hold_err = (float)(hold_target - feedback.angle_rad);
        float hold_nm = hold_err * FEEDER_HOLD_KP_NM_RAD -
                        feedback.rate_rad_s * FEEDER_HOLD_KD_NM_S_RAD;
        float hold_eff = hold_nm / FEEDER_TORQUE_LIMIT_NM;
        if (isfinite(hold_eff))
        {
            drive_eff = fmaxf(-FEEDER_HOLD_MAX_EFFORT, fminf(FEEDER_HOLD_MAX_EFFORT, hold_eff));
            drive_en = true;
        }
    }
#endif
#endif
    DmMitFrame_s frame;
    if (FeederDriveStep(&drive, drive_en, drive_eff, now, &frame))
    {
        (void)FeederPortSend(&frame);
    }
}

void FeederBenchGetStatus(FeederBenchStatus_s *status)
{
    if (status == NULL)
    {
        return;
    }
    *status = (FeederBenchStatus_s){0};
    if (!initialized)
    {
        return;
    }
    status->initialized = true;
    status->drive_configured = drive_configured;
    status->feeder_configured = feeder_configured;
    status->permission_configured = permission_configured;
    status->feeder = feeder.status;
    status->permission = permission.status;
    status->transaction_id = transaction_id;
    status->command_mode = command_mode;
    status->command_ms = command_ms;
    status->have_command = have_command;
    status->reference_id = drive.reference_id;
    if (drive_configured)
    {
        const DmMitDrive_s *m = &drive.motor;
        status->drive_state = m->state;
        status->drive_fault = m->fault;
        status->drive_available = DmMitDriveAvailable(m, last_ms);
        status->drive_have_feedback = m->have_feedback;
        status->drive_mode_confirmed = m->mode_confirmed;
        status->disk_angle_rad = m->mechanical_rad;
        status->disk_rate_rad_s = m->feedback.motor_velocity_rad_s *
            (float)m->config.protocol.direction / m->config.protocol.motor_rad_per_joint_rad;
        status->temperature_c = fmaxf(m->feedback.mos_temperature_c,
                                      m->feedback.rotor_temperature_c);
    }
    FeederPortStats_s port;
    FeederPortGetStats(&port);
    status->port_received = port.received;
    status->port_sent = port.sent;
    status->port_rejected = port.rejected;
    status->port_overflow = port.overflow;
    status->port_initialized = port.initialized;
    status->jog_active = remote_jog_active;
    status->jog_reversing = remote_jog_reversing;
    status->jog_jam_latched = remote_jog_jam_latched;
    status->brake_active = brake_active;
    status->prestage_active = prestage_active;
    status->jog_retries = remote_jog_retries;
    status->jog_effort = remote_jog_effort;
    status->jog_rate_target = remote_jog_rate_target;
}

FeederUsbResult_e FeederUsbExecute(const char *line, uint32_t now_ms)
{
    if (!BENCH_FEEDER_ACTIVE)
    {
        return FEEDER_USB_UNAVAILABLE;
    }
    if (line == NULL)
    {
        return FEEDER_USB_SYNTAX;
    }
    if (strcmp(line, "feed off") == 0)
    {
        uint32_t lock = ControlPlatformEnter();
        ClearDeliveryState();
        ClearPostShotState();
        remote_shot_queued = false;
        usb_shot_queued = false;
        Commit(FEEDER_OFF, now_ms);
        ControlPlatformExit(lock);
        return FEEDER_USB_QUEUED;
    }
    if (strcmp(line, "feed single") == 0)
    {
        Friction_Telemetry_s ft;
        FrictionGetTelemetry(&ft);
        const bool enable_delivery = FrictionAllRunningHealthy(&ft);
        uint32_t lock = ControlPlatformEnter();
        if (PostShotBusy())
        {
            usb_shot_queued = true;
            usb_shot_queued_ms = now_ms;
        }
        else
        {
            StartOperatorSingleLocked(now_ms, enable_delivery);
        }
        ControlPlatformExit(lock);
        return FEEDER_USB_QUEUED;
    }
    if (strcmp(line, "feed cont") == 0)
    {
        /* A single-index fire permission lease must never become continuous. */
        return FEEDER_USB_UNSUPPORTED;
    }
    return FEEDER_USB_SYNTAX;
}

const char *FeederUsbResultName(FeederUsbResult_e result)
{
    static const char *const names[] = {"QUEUED", "SYNTAX", "UNAVAILABLE", "UNSUPPORTED"};
    return (unsigned)result < sizeof(names) / sizeof(names[0]) ? names[result] : "UNKNOWN";
}

static const char *FeedStateName(FeederState_e state)
{
    static const char *const names[] = {"DISABLED", "READY", "ADVANCE", "REVERSE", "SETTLE", "FAULT"};
    return (unsigned)state < sizeof(names) / sizeof(names[0]) ? names[state] : "UNKNOWN";
}

static const char *FeedHint(FeederUsbResult_e result)
{
    switch (result)
    {
        case FEEDER_USB_SYNTAX: return "格式错误；可用 feed off / feed single / feed status。";
        case FEEDER_USB_UNAVAILABLE: return "拨弹未启用或未初始化；查 BENCH_ENABLE_FEEDER 与配置。";
        case FEEDER_USB_UNSUPPORTED: return "单索引许可不支持连续拨弹；用 feed single，每次新事务 ID。";
        default: return "命令已排队；用 feed status 确认，OK 不代表电机已出弹。";
    }
}

bool FeederBenchConsoleCommand(TextConsole_s *console, const char *line, uint32_t now_ms)
{
    if (line == NULL || console == NULL ||
        (strncmp(line, "feed", 4U) != 0 || (line[4] != '\0' && line[4] != ' ')))
    {
        return false;
    }
    if (strcmp(line, "feed status") == 0)
    {
        FeederBenchStatus_s status;
        FeederBenchGetStatus(&status);
        if (!status.initialized)
        {
            TextConsolePrint(console, "FEEDER,enabled=0; BENCH_ENABLE_FEEDER=0 or uninitialized");
            return true;
        }
        TextConsolePrint(console, "FEEDER,init=%u,port=%u,drive_cfg=%u,feeder_cfg=%u,perm_cfg=%u",
                         (unsigned)status.initialized, (unsigned)status.port_initialized,
                         (unsigned)status.drive_configured, (unsigned)status.feeder_configured,
                         (unsigned)status.permission_configured);
        TextConsolePrint(console, "FEEDER_STATE,%s,fault=%lu,indexes=%lu,rejected=%lu,effort_milli=%ld,target_mrad=%ld,enabled=%u",
                         FeedStateName(status.feeder.state), (unsigned long)status.feeder.fault,
                         (unsigned long)status.feeder.completed_indexes,
                         (unsigned long)status.feeder.rejected_requests,
                         (long)TextConsoleScaled(status.feeder.effort, 1000.0),
                         (long)TextConsoleScaled(status.feeder.target_rad, 1000.0),
                         (unsigned)status.feeder.enabled);
        TextConsolePrint(console, "FEEDER_DRIVE,state=%u,fault=%lu,available=%u,fb=%u,mode=%u,ref=%lu,angle_mrad=%ld,rate_mrad_s=%ld,temp_c=%ld",
                         (unsigned)status.drive_state, (unsigned long)status.drive_fault,
                         (unsigned)status.drive_available, (unsigned)status.drive_have_feedback,
                         (unsigned)status.drive_mode_confirmed, (unsigned long)status.reference_id,
                         (long)TextConsoleScaled(status.disk_angle_rad, 1000.0),
                         (long)TextConsoleScaled(status.disk_rate_rad_s, 1000.0),
                         (long)TextConsoleScaled(status.temperature_c, 1000.0));
        TextConsolePrint(console, "FEEDER_PERM,permitted=%u,grant=%u,reasons=%lu,needs_off=%u",
                         (unsigned)status.permission.permitted, (unsigned)status.permission.new_grant,
                         (unsigned long)status.permission.reasons, (unsigned)status.permission.needs_off);
        TextConsolePrint(console, "FEEDER_CMD,tx=%lu,mode=%u,have=%u,cmd_ms=%lu,canned=%lu/%lu/%lu/%lu",
                         (unsigned long)status.transaction_id, (unsigned)status.command_mode,
                         (unsigned)status.have_command, (unsigned long)status.command_ms,
                         (unsigned long)status.port_received,
                         (unsigned long)status.port_sent, (unsigned long)status.port_rejected,
                         (unsigned long)status.port_overflow);
        TextConsolePrint(console, "FEEDER_JOG,active=%u,rev=%u,jam=%u,retries=%u,effort_milli=%ld,target_mrad_s=%ld",
                         (unsigned)status.jog_active, (unsigned)status.jog_reversing,
                         (unsigned)status.jog_jam_latched, (unsigned)status.jog_retries,
                         (long)TextConsoleScaled(status.jog_effort, 1000.0),
                         (long)TextConsoleScaled(status.jog_rate_target, 1000.0));
        TextConsolePrint(console, "FEEDER_STAGE,brake=%u,prestage=%u",
                         (unsigned)status.brake_active, (unsigned)status.prestage_active);
        return true;
    }
    FeederUsbResult_e result = FeederUsbExecute(line, now_ms);
    TextConsolePrint(console, "[%s] %s: %s", result == FEEDER_USB_QUEUED ? "OK" : "ERR",
                     FeederUsbResultName(result), FeedHint(result));
    return true;
}

static bool VisionFirePreconditionsMet(uint32_t now_ms)
{
    if (!initialized || !drive_configured || !feeder_configured || !permission_configured)
    {
        return false;
    }
    Friction_Telemetry_s ft;
    FrictionGetTelemetry(&ft);
    if (!FrictionAllRunningHealthy(&ft) || ft.readiness.all_ready == 0U)
    {
        return false;
    }
    if (!remote_armed || remote_jog_active || remote_jog_jam_latched ||
        delivery_active || PostShotBusy())
    {
        return false;
    }
    return DmMitDriveAvailable(&drive.motor, now_ms) &&
           feeder.status.state == FEEDER_READY &&
           feeder.status.fault == 0U &&
           !permission.status.needs_off;
}

bool FeederBenchIsShooterReady(void)
{
    return VisionFirePreconditionsMet(last_ms);
}

uint16_t FeederBenchGetShotCount(void)
{
    return (uint16_t)(feeder.status.completed_indexes & 0xFFFFU);
}

bool FeederBenchRequestVisionShot(uint32_t now_ms)
{
    if (!VisionFirePreconditionsMet(now_ms))
    {
        return false;
    }
    StartOperatorSingle(now_ms, true);
    return true;
}
