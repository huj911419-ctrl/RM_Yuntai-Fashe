#include "dual_runtime.h"
#include "bench_features.h"
#include <math.h>
#include <string.h>

static bool YawUsesHt(const DualRuntimeConfig_s *c)
{
    return c->control.yaw_control_mode == GIMBAL_YAW_CTRL_VELOCITY_CASCADE;
}

static bool DistinctIds(const DualRuntimeConfig_s *c)
{
    if (c->control.installed_axes != GIMBAL_BOTH_AXES || YawUsesHt(c))
    {
        return true; /* Each installed drive validates its own ID pair. */
    }
    const DmMitConfig_s *yaw = &c->drive[GIMBAL_YAW].protocol;
    const DmMitConfig_s *pitch = &c->drive[GIMBAL_PITCH].protocol;
    return yaw->esc_id != pitch->esc_id && yaw->esc_id != pitch->master_id &&
           yaw->master_id != pitch->esc_id && yaw->master_id != pitch->master_id;
}

bool DualRuntimeInit(DualRuntime_s *r, const DualRuntimeConfig_s *c,
                      DualRuntimeSend_f send, void *context, uint32_t now)
{
    if (r == NULL)
    {
        return false;
    }
    memset(r, 0, sizeof(*r));
    if (c == NULL)
    {
        (void)DualGimbalInit(&r->control, NULL);
        return false;
    }
    r->config = *c;
    r->config.remote.manual_only = c->remote.manual_only || !BENCH_ENABLE_HOST_TRACK;
    r->status.configuration = r->config;
    r->send = send;
    r->context = context;
    bool valid = DualGimbalInit(&r->control, &c->control);
    valid = DualRemoteInit(&r->remote, &r->config.remote) && valid;
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        if (!(c->control.installed_axes & (1U << i)))
        {
            continue;
        }
        if (i == GIMBAL_YAW && YawUsesHt(c))
        {
            bool ht_ok = HtFdcanDriveInit(&r->yaw_ht, &c->yaw_ht_drive, now);
            r->status.yaw_ht_configured = r->yaw_ht.configured;
            r->status.motor_configured[i] = r->yaw_ht.configured;
            valid = ht_ok &&
                c->yaw_ht_drive.control_mode == HT_CTRL_VELOCITY &&
                (!c->output_enabled || HtFdcanDriveOutputAllowed(&r->yaw_ht)) &&
                c->control.yaw_velocity.velocity_limit_rad_s <= c->yaw_ht_drive.protocol.velocity_limit_rad_s &&
                c->remote.max_rate_rad_s[i] <= c->control.axis[i].trajectory.max_rate_rad_s &&
                c->send_ht != NULL && valid;
            continue;
        }
        valid = DmMitDriveInit(&r->drive[i], &c->drive[i], now) && valid;
        r->status.motor_configured[i] = r->drive[i].configured;
        double actuator_limit = fmin(c->drive[i].protocol.joint_torque_limit_nm,
            (double)c->drive[i].protocol.motor_torque_limit_nm * c->drive[i].protocol.motor_rad_per_joint_rad);
        valid = valid && c->control.axis[i].lqr.torque_limit_nm <= actuator_limit &&
            c->remote.max_rate_rad_s[i] <= c->control.axis[i].trajectory.max_rate_rad_s;
    }
    valid = valid && DistinctIds(c) && isfinite(c->minimum_cos_pitch) &&
        c->minimum_cos_pitch >= 0.1f && c->minimum_cos_pitch <= 1.0f && c->installation_confirmed && send != NULL;
    r->status.configuration_valid = valid;
    r->status.output_gate = valid && c->output_enabled;
    if (!valid)
    {
        r->control.configured = false;
        DualGimbalInhibit(&r->control, DUAL_FAULT_CONFIG);
    }
    return valid;
}

void DualRuntimeRemoteByte(DualRuntime_s *r, uint8_t byte, uint32_t stamp)
{
    ++r->status.remote_bytes;
    DualRemoteReceiveByte(&r->remote, byte, stamp);
}

static void CloseHostTrack(DualRuntime_s *r)
{
    r->status.host_track_session = false;
    r->status.host_target.valid = false;
    r->host_parser.count = 0U;
}

void DualRuntimeHostTrackByte(DualRuntime_s *r, uint8_t byte, uint32_t stamp)
{
    if (!BENCH_ENABLE_HOST_TRACK || r->config.remote.manual_only)
        return;
    ++r->status.host_track_bytes;
    if (!r->status.host_track_session || stamp - r->host_earliest_ms >= 0x80000000U)
        return;

    GimbalVisionTarget_s *target = &r->status.host_target;
    uint32_t timeout = r->config.control.vision_timeout_ms;
    if (target->valid && stamp - target->received_ms > timeout)
    {
        CloseHostTrack(r); /* A later frame in this batch cannot hide a lost lease. */
        return;
    }
    if (r->host_parser.count && stamp - r->host_frame_start_ms > timeout)
        r->host_parser.count = 0U;
    if (!r->host_parser.count)
        r->host_frame_start_ms = stamp;
    HostTrackFrame_s frame;
    HostTrackResult_e result = HostTrackPush(&r->host_parser, byte, &frame);
    if (result == HOST_TRACK_REJECTED)
    {
        CloseHostTrack(r);
        return;
    }
    if (result != HOST_TRACK_ACCEPTED)
        return;
    uint8_t advance = (uint8_t)(frame.sequence - target->sequence);
    if (target->valid && (advance == 0U || advance >= 128U))
        return;

    *target = (GimbalVisionTarget_s){
        .angle_rad = {frame.yaw_rad, frame.pitch_rad}, .rate_rad_s = {frame.yaw_rate_rad_s, 0.0f},
        .rate_valid_mask = 1U << GIMBAL_YAW, .received_ms = stamp, .sequence = frame.sequence,
        .reference_id = r->feedback.reference_id, .frame = GIMBAL_FRAME_RELATIVE_INERTIAL,
        .valid_for_ms = timeout, .valid = true
    };
    ++r->status.host_track_updates;
}

void DualRuntimeCan(DualRuntime_s *r, const DmMitFrame_s *frame, uint32_t stamp, uint32_t now)
{
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        if (i == GIMBAL_YAW && YawUsesHt(&r->config))
        {
            continue;
        }
        DmMitDriveReceive(&r->drive[i], frame, stamp, now);
    }
}

void DualRuntimeHtCan(DualRuntime_s *r, const HtFdcanFrame_s *frame, uint32_t stamp, uint32_t now)
{
    if (r == NULL || !YawUsesHt(&r->config) ||
        !(r->config.control.installed_axes & (1U << GIMBAL_YAW)))
    {
        return;
    }
    HtFdcanDriveReceive(&r->yaw_ht, frame, stamp, now);
}

void DualRuntimeAttitude(DualRuntime_s *r, const AttitudeOutput_s *a, uint32_t reference, bool valid)
{
    r->input_attitude_valid = DualGimbalSetAttitude(&r->feedback, a, reference, r->config.minimum_cos_pitch) && valid;
    if (a != NULL)
    {
        r->status.attitude = *a;
    }
    r->feedback.attitude_valid = r->input_attitude_valid;
    r->feedback.installation_confirmed = r->config.installation_confirmed;
    if (BENCH_ENABLE_HOST_TRACK && r->status.host_track_session &&
        (!r->input_attitude_valid || reference != r->status.host_target.reference_id))
        CloseHostTrack(r);
    r->status.attitude_reference_id = reference;
    r->status.attitude_valid_for_control = r->input_attitude_valid;
}

void DualRuntimeHostTrackFault(DualRuntime_s *r, uint32_t reason)
{
    r->status.transport_history |= reason;
    CloseHostTrack(r);
    if (r->control.status.mode == DUAL_GIMBAL_AUTO && r->control.status.enabled_mask)
    {
        /* A simultaneous mode switch cannot erase an active transport stop. */
        r->transport_stop_pending = true;
        DualGimbalInhibit(&r->control, DUAL_FAULT_TRANSPORT);
    }
}

void DualRuntimeTransportFault(DualRuntime_s *r, uint32_t reason)
{
    r->status.transport_history |= reason;
    r->transport_stop_pending = true;
    DualRemoteInvalidate(&r->remote);
    if (BENCH_ENABLE_HOST_TRACK)
        CloseHostTrack(r);
    DualGimbalInhibit(&r->control, DUAL_FAULT_TRANSPORT);
}

static bool CenteredOff(const DualRuntime_s *r, uint32_t now)
{
    return r->status.remote.valid && r->status.remote.centered && r->status.remote.mode == DUAL_GIMBAL_OFF &&
        now - r->status.remote.received_ms <= r->config.control.remote_timeout_ms && r->control.status.enabled_mask == 0U;
}

static void UpdateHostTrack(DualRuntime_s *r, uint32_t now)
{
    GimbalVisionTarget_s *target = &r->status.host_target;
    uint32_t timeout = r->config.control.vision_timeout_ms;
    if (target->valid && now - target->received_ms > timeout)
        CloseHostTrack(r);
    if (!r->status.host_track_session)
    {
        if (CenteredOff(r, now) && r->input_attitude_valid &&
            now - r->feedback.attitude_ms <= r->config.control.imu_timeout_ms)
        {
            r->status.host_track_session = true;
            *target = (GimbalVisionTarget_s){.reference_id = r->feedback.reference_id};
            r->host_earliest_ms = now;
        }
    }
    else if (now - r->host_earliest_ms > timeout)
    {
        /* Reject pre-session/backlogged IRQ data, including across tick wrap. */
        r->host_earliest_ms = now - timeout;
    }
}

static void MotorFeedback(DualRuntime_s *r, uint32_t now)
{
    r->feedback.drive_ready_mask = 0U;
    r->status.motor_on_mask = 0U;
    r->status.motor_running_mask = 0U;
    r->status.motors_confirmed_off = r->config.control.installed_axes != 0U;
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        if (!(r->config.control.installed_axes & (1U << i)))
        {
            continue;
        }
        if (i == GIMBAL_YAW && YawUsesHt(&r->config))
        {
            const HtFdcanDrive_s *ht = &r->yaw_ht;
            bool avail = HtFdcanDriveAvailable(ht, now);
            r->status.motors_confirmed_off = r->status.motors_confirmed_off &&
                avail && ht->state == HT_DRIVE_READY;
            if (ht->have_feedback && ht->feedback.mode == HT_MODE_VEL &&
                ht->feedback.fault_code == 0U &&
                now - ht->feedback.received_ms <= ht->config.feedback_timeout_ms)
            {
                r->status.motor_on_mask |= 1U << i;
            }
            if (avail)
            {
                r->feedback.drive_ready_mask |= 1U << i;
                if (ht->state == HT_DRIVE_RUNNING && ht->feedback.mode == HT_MODE_VEL)
                {
                    r->status.motor_running_mask |= 1U << i;
                }
            }
            r->feedback.mechanical_rad[i] = (float)ht->mechanical_rad;
            r->feedback.joint_velocity_rad_s[i] = ht->mechanical_velocity_rad_s;
            r->feedback.motor_ms[i] = ht->feedback.received_ms;
            /* HighTorque S2 0x0B state feedback omits temperature; thermal checks
             * stay enforced by the motor firmware unless an auxiliary telemetry channel is added. */
            r->feedback.temperature_c[i] = 0.0f;
            continue;
        }
        const DmMitDrive_s *d = &r->drive[i];
        r->status.motors_confirmed_off = r->status.motors_confirmed_off &&
            DmMitDriveAvailable(d, now) && d->state == DM_MIT_READY && !d->feedback.on;
        if (d->have_feedback && d->feedback.on && now - d->feedback.received_ms <= d->config.feedback_timeout_ms)
        {
            r->status.motor_on_mask |= 1U << i;
        }
        if (DmMitDriveAvailable(d, now))
        {
            r->feedback.drive_ready_mask |= 1U << i;
            if (d->state == DM_MIT_RUNNING && d->feedback.on)
            {
                r->status.motor_running_mask |= 1U << i;
            }
        }
        r->feedback.mechanical_rad[i] = d->mechanical_rad;
        if (d->have_feedback)
        {
            r->feedback.joint_velocity_rad_s[i] = d->feedback.motor_velocity_rad_s *
                d->config.protocol.direction / d->config.protocol.motor_rad_per_joint_rad;
        }
        r->feedback.motor_ms[i] = d->feedback.received_ms;
        r->feedback.temperature_c[i] = fmaxf(d->feedback.mos_temperature_c, d->feedback.rotor_temperature_c);
    }
}

static uint8_t DisablePair(DualRuntime_s *r, DmMitFrame_s frames[2])
{
    uint8_t mask = 0U;
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        if (DmMitDriveDisable(&r->drive[i], &frames[i]))
        {
            mask |= 1U << i;
        }
    }
    return mask;
}

static void FaultPair(DualRuntime_s *r)
{
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        if (i == GIMBAL_YAW && YawUsesHt(&r->config))
        {
            if (r->yaw_ht.configured)
            {
                HtFdcanDriveFault(&r->yaw_ht, HT_FAULT_TX);
            }
            continue;
        }
        if (r->drive[i].configured)
        {
            DmMitDriveFault(&r->drive[i], DM_DRIVE_TX);
        }
    }
    DualGimbalInhibit(&r->control, DUAL_FAULT_TRANSPORT);
}

static void SendEmergencyPair(DualRuntime_s *r)
{
    DmMitFrame_s stop[2];
    uint8_t mask = DisablePair(r, stop);
    if (mask != 0U && r->send(r->context, stop, mask, true))
    {
        ++r->status.tx_batches;
    }
    if (YawUsesHt(&r->config) && (r->config.control.installed_axes & (1U << GIMBAL_YAW)) &&
        r->config.send_ht != NULL)
    {
        HtFdcanFrame_s ht_stop;
        if (HtFdcanDriveEmergencyStop(&r->yaw_ht, &ht_stop) &&
            r->config.send_ht(r->context, &ht_stop, true))
        {
            ++r->status.tx_batches;
        }
    }
}

static void Submit(DualRuntime_s *r, const DmMitFrame_s frames[2], uint8_t mask, bool emergency)
{
    if (mask == 0U || !r->status.output_gate)
    {
        return;
    }
    if (r->send(r->context, frames, mask, emergency))
    {
        ++r->status.tx_batches;
        return;
    }
    ++r->status.tx_failures;
    FaultPair(r);
    /* One bounded emergency attempt. Never retry in a loop or wait for CAN. */
    if (!emergency)
    {
        SendEmergencyPair(r);
    }
}

static void SubmitHt(DualRuntime_s *r, const HtFdcanFrame_s *frame, bool emergency)
{
    if (frame == NULL || !r->status.output_gate || r->config.send_ht == NULL)
    {
        return;
    }
    if (r->config.send_ht(r->context, frame, emergency))
    {
        ++r->status.tx_batches;
        return;
    }
    ++r->status.tx_failures;
    FaultPair(r);
    if (!emergency)
    {
        SendEmergencyPair(r);
    }
}

static bool TuningOffFresh(const DualRuntime_s *r)
{
    uint32_t age = r->status.remote.received_ms - r->tuning_applied_ms;
    return r->remote.decoder.input.sequence != r->tuning_off_sequence && age != 0U && age < 0x80000000U;
}

void DualRuntimeStep(DualRuntime_s *r, uint32_t now)
{
    ++r->status.cycles;
    LoopStatsObserve(&r->status.timing, now, r->config.control.max_step_ms);
    uint8_t previously_enabled = r->control.status.enabled_mask;
    r->status.remote = DualRemoteTake(&r->remote, now);
    r->status.remote.axes &= r->config.control.installed_axes;
    if (CenteredOff(r, now) && (!r->tuning_needs_off || TuningOffFresh(r)))
    {
        for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
        {
            if (i == GIMBAL_YAW && YawUsesHt(&r->config))
            {
                (void)HtFdcanDriveRecoverOff(&r->yaw_ht, now);
                continue;
            }
            (void)DmMitDriveRecoverOff(&r->drive[i], now);
        }
    }
    MotorFeedback(r, now);
    const GimbalVisionTarget_s *target = NULL;
    if (BENCH_ENABLE_HOST_TRACK && !r->config.remote.manual_only)
    {
        UpdateHostTrack(r, now);
        target = &r->status.host_target;
    }
    if (r->tuning_needs_off && CenteredOff(r, now) && TuningOffFresh(r))
        r->tuning_needs_off = false;
    if (r->tuning_needs_off)
    {
        DualGimbalInhibit(&r->control, 0U);
        r->control.last_ms = now;
        r->control.status.sample_ms = now;
    }
    else
    {
        (void)DualGimbalStep(&r->control, &r->status.remote, target, &r->feedback, now);
    }
    uint8_t enabled = r->control.status.enabled_mask;
    if (enabled && (r->status.motor_running_mask & enabled) != enabled)
    {
        DualGimbalAwaitDrives(&r->control, &r->feedback);
    }
    DmMitFrame_s frames[2] = {0};
    HtFdcanFrame_s ht_frame = {0};
    bool send_ht_frame = false;
    uint8_t mask = 0U;
    bool drive_fault = false;
    bool yaw_ht = YawUsesHt(&r->config) && (r->config.control.installed_axes & (1U << GIMBAL_YAW));
    if (r->status.output_gate)
    {
        for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
        {
            if (i == GIMBAL_YAW && yaw_ht)
            {
                if (HtFdcanDriveStepVelocity(&r->yaw_ht, (enabled & (1U << i)) != 0U,
                    r->control.status.axis[i].velocity_cmd_rad_s, r->control.status.sample_ms, now, &ht_frame))
                {
                    send_ht_frame = true;
                }
                drive_fault = drive_fault || r->yaw_ht.fault != 0U;
                continue;
            }
            if (DmMitDriveStep(&r->drive[i], (enabled & (1U << i)) != 0U,
                r->control.status.axis[i].torque_nm, r->control.status.sample_ms, now, &frames[i]))
            {
                mask |= 1U << i;
            }
            drive_fault = drive_fault || r->drive[i].fault != 0U;
        }
    }
    if (drive_fault)
    {
        DualGimbalInhibit(&r->control, DUAL_FAULT_MOTOR);
    }
    bool emergency = r->transport_stop_pending || (previously_enabled && r->control.status.enabled_mask == 0U) ||
                     (drive_fault && enabled != 0U);
    if (emergency && r->status.output_gate)
    {
        for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
        {
            if (i == GIMBAL_YAW && yaw_ht)
            {
                HtFdcanFrame_s unused_ht;
                (void)HtFdcanDriveStepVelocity(&r->yaw_ht, false, 0.0f, now, now, &unused_ht);
                send_ht_frame = HtFdcanDriveEmergencyStop(&r->yaw_ht, &ht_frame);
                continue;
            }
            DmMitFrame_s unused;
            (void)DmMitDriveStep(&r->drive[i], false, 0.0f, now, now, &unused);
        }
        mask = DisablePair(r, frames);
    }
    Submit(r, frames, mask, emergency);
    if (send_ht_frame)
    {
        SubmitHt(r, &ht_frame, emergency);
    }
    r->transport_stop_pending = false;
    r->status.control = r->control.status;
    r->status.dbus = r->remote.decoder.input;
    r->status.yaw_ht_state = r->yaw_ht.state;
    r->status.yaw_ht_fault = r->yaw_ht.fault;
    r->status.yaw_ht_motor = r->yaw_ht.feedback;
    r->status.yaw_ht_seen = r->yaw_ht.have_feedback;
    r->status.yaw_ht_model_confirmed = r->yaw_ht.model_confirmed;
    r->status.yaw_ht_torque_valid = HtFdcanDriveTorqueValid(&r->yaw_ht, now);
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        if (i == GIMBAL_YAW && yaw_ht)
        {
            r->status.drive_state[i] = DM_MIT_UNCONFIGURED;
            r->status.drive_fault[i] = r->yaw_ht.fault;
            r->status.mechanical_rad[i] = (float)r->yaw_ht.mechanical_rad;
            r->status.feedback_count[i] = r->yaw_ht.feedback_count;
            r->status.motor_seen[i] = r->yaw_ht.have_feedback;
            r->status.mode_confirmed[i] = r->yaw_ht.model_confirmed;
            continue;
        }
        r->status.drive_state[i] = r->drive[i].state;
        r->status.drive_fault[i] = r->drive[i].fault;
        r->status.motor[i] = r->drive[i].feedback;
        r->status.mechanical_rad[i] = r->drive[i].mechanical_rad;
        r->status.feedback_count[i] = r->drive[i].feedback_count;
        r->status.motor_seen[i] = r->drive[i].have_feedback;
        r->status.mode_confirmed[i] = r->drive[i].mode_confirmed;
    }
}

bool DualRuntimeGainsValid(const float gains[6])
{
    if (gains == NULL)
        return false;
    for (unsigned i = 0; i < 6U; ++i)
        if (!isfinite(gains[i]) || gains[i] > 10000.0f || (i % 3U == 2U ? gains[i] < 0.0f : gains[i] <= 0.0f))
            return false;
    return true;
}
bool DualRuntimeTuningStopped(const DualRuntimeStatus_s *s, uint32_t now)
{
    if (s == NULL || s->cycles == 0U || now - s->control.sample_ms > s->configuration.control.max_step_ms ||
        !s->remote.valid || !s->remote.centered || s->remote.mode != DUAL_GIMBAL_OFF ||
        now - s->remote.received_ms > s->configuration.control.remote_timeout_ms ||
        s->control.enabled_mask != 0U || s->motor_on_mask != 0U || s->motor_running_mask != 0U)
        return false;
    for (unsigned i = 0; i < 2U; ++i)
        if (s->remote.rate_rad_s[i] != 0.0f)
            return false;
    if (s->output_gate)
    {
        if (!s->motors_confirmed_off)
            return false;
        for (unsigned i = 0; i < 2U; ++i)
        {
            if (!(s->configuration.control.installed_axes & (1U << i)))
                continue;
            if (i == GIMBAL_YAW && YawUsesHt(&s->configuration))
            {
                if (!s->yaw_ht_seen || s->yaw_ht_fault != 0U || s->yaw_ht_state != HT_DRIVE_READY ||
                    now - s->yaw_ht_motor.received_ms > s->configuration.yaw_ht_drive.feedback_timeout_ms)
                    return false;
                continue;
            }
            if (!s->motor_seen[i] || s->motor[i].on || s->drive_fault[i] ||
                s->drive_state[i] != DM_MIT_READY ||
                now - s->motor[i].received_ms > s->configuration.drive[i].feedback_timeout_ms)
                return false;
        }
    }
    return true;
}
bool DualRuntimeApplyGains(DualRuntime_s *r, const float gains[6], uint32_t now)
{
    if (r == NULL || !DualRuntimeGainsValid(gains) || !DualRuntimeTuningStopped(&r->status, now))
        return false;
    /* Validate both candidate configurations before modifying a live axis. */
    bool yaw_vc_mode = YawUsesHt(&r->config);
    YawVelCascadeConfig_s yaw_vc_candidate = r->control.config.yaw_velocity;
    YawConfig candidate[GIMBAL_AXES];
    for (unsigned i = 0; i < GIMBAL_AXES; ++i)
    {
        candidate[i] = r->control.config.axis[i].lqr;
        if (i == GIMBAL_YAW && yaw_vc_mode)
        {
            yaw_vc_candidate.kp_out_s = gains[0];
            if ((r->config.control.installed_axes & (1U << i)) && !YawVelCascadeConfigValid(&yaw_vc_candidate))
            {
                return false;
            }
            continue;
        }
        candidate[i].k_position = gains[i * 3U];
        candidate[i].k_velocity = gains[i * 3U + 1U];
        candidate[i].k_integral = gains[i * 3U + 2U];
        if ((r->config.control.installed_axes & (1U << i)) && !yaw_config_valid(&candidate[i]))
        {
            return false;
        }
    }
    if (yaw_vc_mode)
    {
        r->control.config.yaw_velocity = yaw_vc_candidate;
        r->config.control.yaw_velocity = yaw_vc_candidate;
        r->status.configuration.control.yaw_velocity = yaw_vc_candidate;
        if (r->control.yaw_cascade.initialized)
        {
            (void)YawVelCascadeInit(&r->control.yaw_cascade, &yaw_vc_candidate);
        }
    }
    for (unsigned i = 0; i < GIMBAL_AXES; ++i)
    {
        if (i == GIMBAL_YAW && yaw_vc_mode)
            continue;
        r->control.config.axis[i].lqr = candidate[i];
        r->config.control.axis[i].lqr = candidate[i];
        r->status.configuration.control.axis[i].lqr = candidate[i];
    }
    if (!yaw_vc_mode && r->control.yaw.initialized)
    {
        (void)yaw_controller_init(&r->control.yaw, &candidate[GIMBAL_YAW]);
    }
    if (r->control.pitch.initialized)
    {
        GimbalConfig pitch = r->control.pitch.config;
        pitch.control = candidate[GIMBAL_PITCH];
        (void)gimbal_controller_init(&r->control.pitch, &pitch);
    }
    DualGimbalInhibit(&r->control, 0U);
    r->tuning_needs_off = true;
    r->tuning_off_sequence = r->remote.decoder.input.sequence;
    r->tuning_applied_ms = now;
    r->status.control = r->control.status;
    return true;
}
