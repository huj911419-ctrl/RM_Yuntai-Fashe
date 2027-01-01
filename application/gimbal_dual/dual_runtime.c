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

void DualRuntimeRemoteInput(DualRuntime_s *r, const DbusInput_s *input)
{
    if (r == NULL || input == NULL)
    {
        return;
    }
    DualRemoteApplyInput(&r->remote, input);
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
        !(r->config.control.installed_axes & (1U << GIMBAL_YAW)) ||
        r->yaw_external_owner)
    {
        return;
    }
    HtFdcanDriveReceive(&r->yaw_ht, frame, stamp, now);
}

void DualRuntimeAttitude(DualRuntime_s *r, const AttitudeOutput_s *a, uint32_t reference, bool valid)
{
    r->input_attitude_valid = DualGimbalSetAttitude(&r->feedback, a, reference, r->config.minimum_cos_pitch) && valid;
    if (r->config.full_pitch_sweep_mode && valid && a != NULL && a->valid && a->fault == 0U &&
        a->state == ATTITUDE_TRACKING && isfinite(a->roll_rad) && isfinite(a->pitch_rad) &&
        isfinite(a->yaw_rad) && isfinite(a->gyro_rad_s[0]) && isfinite(a->gyro_rad_s[1]) &&
        isfinite(a->gyro_rad_s[2]))
    {
        r->input_attitude_valid = true;
        r->feedback.attitude_valid = true;
        r->feedback.attitude_ms = a->sample_ms;
        r->feedback.reference_id = reference;
        if (a->heading_valid && fabsf(cosf(a->pitch_rad)) >= r->config.minimum_cos_pitch)
        {
            double cp = cos(a->pitch_rad);
            double sr = sin(a->roll_rad);
            double cr = cos(a->roll_rad);
            r->feedback.rate_rad_s[GIMBAL_YAW] = (float)((sr * a->gyro_rad_s[1] + cr * a->gyro_rad_s[2]) / cp);
            r->feedback.world_yaw_rate_valid = YawVelCascadeEstimateWorldRate3D(
                a->roll_rad, a->pitch_rad, a->gyro_rad_s, &r->feedback.world_yaw_rate_rad_s);
        }
    }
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

static void ApplyFullPitchSweepFeedback(DualRuntime_s *r)
{
    static const float kPi = 3.14159265358979323846f;
    r->feedback.angle_rad[GIMBAL_PITCH] = (double)r->feedback.mechanical_rad[GIMBAL_PITCH];
    r->feedback.rate_rad_s[GIMBAL_PITCH] = r->feedback.joint_velocity_rad_s[GIMBAL_PITCH];

    const AttitudeOutput_s *a = &r->status.attitude;
    bool imu_yaw_ok = !r->config.yaw_use_encoder_feedback &&
                      r->input_attitude_valid && a->heading_valid &&
                      fabsf(a->roll_rad) < 1.0f &&
                      fabsf(cosf(a->pitch_rad)) >= r->config.minimum_cos_pitch;
    float mech_yaw = r->feedback.mechanical_rad[GIMBAL_YAW];

    if (!r->yaw_sweep_seeded)
    {
        r->yaw_sweep_angle_rad = imu_yaw_ok ? (double)a->yaw_rad : (double)mech_yaw;
        r->yaw_sweep_prev_imu_rad = a->yaw_rad;
        r->yaw_sweep_prev_mech_rad = mech_yaw;
        r->yaw_sweep_imu_active = imu_yaw_ok;
        r->yaw_sweep_seeded = true;
    }
    else if (imu_yaw_ok)
    {
        if (r->yaw_sweep_imu_active)
        {
            float d = a->yaw_rad - r->yaw_sweep_prev_imu_rad;
            if (d > kPi)
            {
                d -= 2.0f * kPi;
            }
            else if (d < -kPi)
            {
                d += 2.0f * kPi;
            }
            r->yaw_sweep_angle_rad += (double)d;
        }
        r->yaw_sweep_prev_imu_rad = a->yaw_rad;
        r->yaw_sweep_prev_mech_rad = mech_yaw;
        r->yaw_sweep_imu_active = true;
    }
    else
    {
        r->yaw_sweep_angle_rad += (double)(mech_yaw - r->yaw_sweep_prev_mech_rad);
        r->yaw_sweep_prev_mech_rad = mech_yaw;
        r->yaw_sweep_imu_active = false;
        r->feedback.rate_rad_s[GIMBAL_YAW] = r->feedback.joint_velocity_rad_s[GIMBAL_YAW];
        r->feedback.world_yaw_rate_valid = true;
        r->feedback.world_yaw_rate_rad_s = r->feedback.joint_velocity_rad_s[GIMBAL_YAW];
    }
    r->feedback.angle_rad[GIMBAL_YAW] = r->yaw_sweep_angle_rad;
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
            if (r->yaw_external_owner || r->yaw_handover_priming)
            {
                r->status.motors_confirmed_off = false;
                if (!r->yaw_external_owner && ht->have_feedback &&
                    ht->feedback.mode == HT_MODE_VEL &&
                    ht->feedback.fault_code == 0U &&
                    now - ht->feedback.received_ms <= ht->config.feedback_timeout_ms)
                {
                    r->status.motor_on_mask |= 1U << i;
                }
                r->feedback.drive_ready_mask |= 1U << i;
                if ((r->control.status.enabled_mask & (1U << i)) != 0U)
                {
                    r->status.motor_running_mask |= 1U << i;
                }
                r->feedback.mechanical_rad[i] = r->yaw_external_owner ? 0.0f : (float)ht->mechanical_rad;
                r->feedback.joint_velocity_rad_s[i] = r->yaw_external_owner ? 0.0f : ht->mechanical_velocity_rad_s;
                r->feedback.motor_ms[i] = now;
                r->feedback.temperature_c[i] = 0.0f;
                continue;
            }
            bool avail = HtFdcanDriveAvailable(ht, now);
            r->status.motors_confirmed_off = r->status.motors_confirmed_off &&
                avail && ht->state == HT_DRIVE_READY;
            if (ht->have_feedback &&
#if defined(BENCH_ENABLE_YAW_POS_LOCK_TEST) && BENCH_ENABLE_YAW_POS_LOCK_TEST
                (ht->feedback.mode == HT_MODE_VEL ||
                 (ht->state == HT_DRIVE_RUNNING && ht->pos_hold_phase != HT_POS_HOLD_OFF)) &&
#else
                ht->feedback.mode == HT_MODE_VEL &&
#endif
                ht->feedback.fault_code == 0U &&
                now - ht->feedback.received_ms <= ht->config.feedback_timeout_ms)
            {
                r->status.motor_on_mask |= 1U << i;
            }
            if (avail)
            {
                r->feedback.drive_ready_mask |= 1U << i;
                if (ht->state == HT_DRIVE_RUNNING &&
#if defined(BENCH_ENABLE_YAW_POS_LOCK_TEST) && BENCH_ENABLE_YAW_POS_LOCK_TEST
                    (ht->feedback.mode == HT_MODE_VEL || ht->pos_hold_phase != HT_POS_HOLD_OFF))
#else
                    ht->feedback.mode == HT_MODE_VEL)
#endif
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
            if (r->yaw_ht.configured && !r->yaw_external_owner)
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
        r->config.send_ht != NULL && !r->yaw_external_owner)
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
    if (r->yaw_external_owner || r->yaw_handover_priming)
    {
        r->status.remote.rate_rad_s[GIMBAL_YAW] = 0.0f;
    }
#if defined(BENCH_ENABLE_YAW_POS_LOCK_TEST) && BENCH_ENABLE_YAW_POS_LOCK_TEST
    if (r->yaw_pos_lock_request || r->yaw_ht.pos_hold_phase != HT_POS_HOLD_OFF)
    {
        r->status.remote.rate_rad_s[GIMBAL_YAW] = 0.0f;
    }
#endif
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        if (!(r->config.control.installed_axes & (1U << i)))
        {
            continue;
        }
        if (i == GIMBAL_YAW && YawUsesHt(&r->config))
        {
            if (r->yaw_external_owner || r->yaw_handover_priming ||
                r->yaw_ht.state != HT_DRIVE_FAULT)
            {
                r->drive_fault_ms[GIMBAL_YAW] = now;
            }
            continue;
        }
        if (r->drive[i].state != DM_MIT_FAULT)
        {
            r->drive_fault_ms[i] = now;
        }
    }
    bool pre_boot_recover = r->config.control.auto_arm_centered_manual &&
                            !r->control.boot_armed_once &&
                            r->control.status.enabled_mask == 0U &&
                            !r->tuning_needs_off;
    bool post_fault_recover = r->config.control.auto_rearm_centered_manual &&
                              r->control.boot_armed_once &&
                              r->control.status.enabled_mask == 0U &&
                              !r->tuning_needs_off;
    bool auto_recover = pre_boot_recover || post_fault_recover;
    if ((CenteredOff(r, now) && (!r->tuning_needs_off || TuningOffFresh(r))) || auto_recover)
    {
        for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
        {
            if (!(r->config.control.installed_axes & (1U << i)))
            {
                continue;
            }
            if (i == GIMBAL_YAW && YawUsesHt(&r->config))
            {
                if (r->yaw_external_owner || r->yaw_handover_priming)
                {
                    continue;
                }
                if (pre_boot_recover && r->yaw_ht.state == HT_DRIVE_FAULT &&
                    !r->yaw_ht.have_feedback && r->yaw_ht.fault == HT_FAULT_TIMEOUT &&
                    (uint32_t)(now - r->yaw_ht.stage_ms) >= 500U)
                {
                    (void)HtFdcanDriveInit(&r->yaw_ht, &r->config.yaw_ht_drive, now);
                    r->drive_fault_ms[GIMBAL_YAW] = now;
                }
                else
                {
                    (void)HtFdcanDriveRecoverOff(&r->yaw_ht, now);
                    if (post_fault_recover && r->yaw_ht.state == HT_DRIVE_FAULT &&
                        (r->yaw_ht.fault & (HT_FAULT_CONFIG | HT_FAULT_MODEL)) == 0U &&
                        (uint32_t)(now - r->drive_fault_ms[GIMBAL_YAW]) >= 500U)
                    {
                        bool fb_stale = !r->yaw_ht.have_feedback ||
                                        (uint32_t)(now - r->yaw_ht.feedback.received_ms) >
                                            r->config.yaw_ht_drive.feedback_timeout_ms;
                        bool transient_fault_stopped =
                            (r->yaw_ht.fault & (HT_FAULT_TIMEOUT | HT_FAULT_TX | HT_FAULT_MODE |
                                                HT_FAULT_MOTOR_ERROR | HT_FAULT_FEEDBACK)) != 0U &&
                            r->yaw_ht.feedback.mode == HT_MODE_STOP &&
                            r->yaw_ht.feedback.fault_code == HT_ERR_NONE;
                        if (fb_stale || transient_fault_stopped)
                        {
                            (void)HtFdcanDriveInit(&r->yaw_ht, &r->config.yaw_ht_drive, now);
                            r->drive_fault_ms[GIMBAL_YAW] = now;
                        }
                    }
                }
                continue;
            }
            if (pre_boot_recover && r->drive[i].state == DM_MIT_FAULT &&
                !r->drive[i].have_feedback && r->drive[i].fault == DM_DRIVE_TIMEOUT &&
                (uint32_t)(now - r->drive[i].stage_ms) >= 500U)
            {
                (void)DmMitDriveInit(&r->drive[i], &r->config.drive[i], now);
                r->drive_fault_ms[i] = now;
            }
            else
            {
                (void)DmMitDriveRecoverOff(&r->drive[i], now);
                if (post_fault_recover && r->drive[i].state == DM_MIT_FAULT &&
                    (r->drive[i].fault & (DM_DRIVE_CONFIG | DM_DRIVE_MODE)) == 0U &&
                    (uint32_t)(now - r->drive_fault_ms[i]) >= 500U)
                {
                    bool not_overheat = !r->drive[i].have_feedback ||
                        (r->drive[i].feedback.mos_temperature_c < r->config.drive[i].temperature_limit_c &&
                         r->drive[i].feedback.rotor_temperature_c < r->config.drive[i].temperature_limit_c);
                    bool fb_stale = !r->drive[i].have_feedback ||
                                    (uint32_t)(now - r->drive[i].feedback.received_ms) >
                                        r->config.drive[i].feedback_timeout_ms;
                    bool transient_fault_stopped =
                        (r->drive[i].fault & (DM_DRIVE_TIMEOUT | DM_DRIVE_FEEDBACK | DM_DRIVE_TX)) != 0U &&
                        r->drive[i].feedback.state == 0U;
                    if (not_overheat && (fb_stale || transient_fault_stopped))
                    {
                        (void)DmMitDriveInit(&r->drive[i], &r->config.drive[i], now);
                        r->drive_fault_ms[i] = now;
                    }
                }
            }
        }
    }
    MotorFeedback(r, now);
    if (r->config.full_pitch_sweep_mode)
    {
        ApplyFullPitchSweepFeedback(r);
        if (r->input_attitude_valid &&
            fabsf(r->status.attitude.roll_rad) < 1.0f &&
            isfinite(r->feedback.mechanical_rad[GIMBAL_PITCH]) &&
            isfinite(r->status.attitude.pitch_rad))
        {
            double raw_off = (double)r->feedback.mechanical_rad[GIMBAL_PITCH] -
                             (double)r->status.attitude.pitch_rad;
            if (!r->pitch_sweep_offset_seeded)
            {
                r->pitch_sweep_offset_rad = raw_off;
                r->pitch_sweep_offset_seeded = true;
            }
            else
            {
                /* Low-pass filter (tau ~ 0.5 s at 500 Hz) so dynamic IMU/encoder
                 * phase lag never feeds back into the vision pitch reference. */
                r->pitch_sweep_offset_rad += 0.004 * (raw_off - r->pitch_sweep_offset_rad);
            }
        }
    }
    if (r->vision_world_mode)
    {
        DualGimbalTrackTarget_s ctrl_vt = {0};
        if (r->vision_world_target.active && r->input_attitude_valid &&
            r->status.attitude.heading_valid &&
            (!r->config.full_pitch_sweep_mode ||
             (r->yaw_sweep_seeded && (r->yaw_sweep_imu_active || r->config.yaw_use_encoder_feedback))) &&
            isfinite(r->status.attitude.yaw_rad) && isfinite(r->status.attitude.pitch_rad) &&
            isfinite(r->vision_world_target.angle_rad[GIMBAL_YAW]) &&
            isfinite(r->vision_world_target.angle_rad[GIMBAL_PITCH]) &&
            isfinite(r->feedback.angle_rad[GIMBAL_YAW]) &&
            isfinite(r->feedback.angle_rad[GIMBAL_PITCH]))
        {
            static const double kTwoPi = 6.28318530717958647692;
            if (r->control.yaw_soft_span.enabled)
            {
                /* Unwrap world yaw relative to the boot center so sitting at
                 * the limit edge cannot flip a target across the +/-180 deg seam. */
                double yaw_offset = r->feedback.angle_rad[GIMBAL_YAW] -
                                    (double)r->feedback.mechanical_rad[GIMBAL_YAW];
                double yaw_center_ctrl = yaw_offset + r->control.yaw_soft_span.center_mech_rad;
                double world_yaw_at_center = (double)r->status.attitude.yaw_rad +
                                             (yaw_center_ctrl - r->feedback.angle_rad[GIMBAL_YAW]);
                double rel_center = remainder(
                    r->vision_world_target.angle_rad[GIMBAL_YAW] - world_yaw_at_center,
                    kTwoPi);
                double half_span = r->control.yaw_soft_span.half_span_rad;
                if (rel_center < -half_span)
                {
                    rel_center = -half_span;
                }
                if (rel_center > half_span)
                {
                    rel_center = half_span;
                }
                ctrl_vt.angle_rad[GIMBAL_YAW] = yaw_center_ctrl + rel_center;
            }
            else
            {
                double yaw_err = remainder(
                    r->vision_world_target.angle_rad[GIMBAL_YAW] - (double)r->status.attitude.yaw_rad,
                    kTwoPi);
                ctrl_vt.angle_rad[GIMBAL_YAW] = r->feedback.angle_rad[GIMBAL_YAW] + yaw_err;
            }
            if (r->config.full_pitch_sweep_mode && r->pitch_sweep_offset_seeded)
            {
                ctrl_vt.angle_rad[GIMBAL_PITCH] =
                    r->vision_world_target.angle_rad[GIMBAL_PITCH] + r->pitch_sweep_offset_rad;
            }
            else
            {
                double pitch_err = r->vision_world_target.angle_rad[GIMBAL_PITCH] -
                                   (double)r->status.attitude.pitch_rad;
                ctrl_vt.angle_rad[GIMBAL_PITCH] = r->feedback.angle_rad[GIMBAL_PITCH] + pitch_err;
            }
            if (isfinite(ctrl_vt.angle_rad[GIMBAL_YAW]) && isfinite(ctrl_vt.angle_rad[GIMBAL_PITCH]))
            {
                ctrl_vt.active = true;
                if (isfinite(r->vision_world_target.rate_rad_s[GIMBAL_YAW]) &&
                    isfinite(r->vision_world_target.rate_rad_s[GIMBAL_PITCH]))
                {
                    ctrl_vt.rate_valid_mask = r->vision_world_target.rate_valid_mask;
                    ctrl_vt.rate_rad_s[GIMBAL_YAW] = r->vision_world_target.rate_rad_s[GIMBAL_YAW];
                    ctrl_vt.rate_rad_s[GIMBAL_PITCH] = r->vision_world_target.rate_rad_s[GIMBAL_PITCH];
                }
            }
        }
        DualGimbalSetTrackTarget(&r->control, &ctrl_vt);
    }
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
        if (r->yaw_external_owner || r->yaw_handover_priming)
        {
            r->control.status.reference[GIMBAL_YAW].angle_rad = r->feedback.angle_rad[GIMBAL_YAW];
            r->control.status.reference[GIMBAL_YAW].rate_rad_s = 0.0f;
            r->control.status.reference[GIMBAL_YAW].acceleration_rad_s2 = 0.0f;
            YawVelCascadeReset(&r->control.yaw_cascade);
        }
#if defined(BENCH_ENABLE_YAW_POS_LOCK_TEST) && BENCH_ENABLE_YAW_POS_LOCK_TEST
        else if (r->yaw_pos_lock_request || r->yaw_ht.pos_hold_phase != HT_POS_HOLD_OFF)
        {
            /* Keep IMU trajectory shadow aligned so drift never trips tracking fault
             * and returning to 0x1C is bumpless. */
            r->control.status.reference[GIMBAL_YAW].angle_rad = r->feedback.angle_rad[GIMBAL_YAW];
            r->control.status.reference[GIMBAL_YAW].rate_rad_s = 0.0f;
            r->control.status.reference[GIMBAL_YAW].acceleration_rad_s2 = 0.0f;
            YawVelCascadeReset(&r->control.yaw_cascade);
        }
#endif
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
                if (r->yaw_external_owner)
                {
                    continue;
                }
                if (r->yaw_handover_priming)
                {
                    bool yaw_en = (enabled & (1U << i)) != 0U;
                    if (HtFdcanDriveStepVelocity(&r->yaw_ht, yaw_en, 0.0f, now, now, &ht_frame))
                    {
                        send_ht_frame = true;
                    }
                    if (r->yaw_ht.fault != 0U)
                    {
                        r->yaw_handover_priming = false;
                        drive_fault = true;
                    }
                    else if ((yaw_en && r->yaw_ht.state == HT_DRIVE_RUNNING) ||
                             (!yaw_en && r->yaw_ht.state == HT_DRIVE_READY))
                    {
                        r->yaw_handover_priming = false;
                        r->control.status.reference[GIMBAL_YAW].angle_rad = r->feedback.angle_rad[GIMBAL_YAW];
                        r->control.status.reference[GIMBAL_YAW].rate_rad_s = 0.0f;
                        r->control.status.reference[GIMBAL_YAW].acceleration_rad_s2 = 0.0f;
                        YawVelCascadeReset(&r->control.yaw_cascade);
                    }
                    continue;
                }
#if defined(BENCH_ENABLE_YAW_POS_LOCK_TEST) && BENCH_ENABLE_YAW_POS_LOCK_TEST
                if (HtFdcanDriveStepPositionHold(&r->yaw_ht, (enabled & (1U << i)) != 0U,
                    r->yaw_pos_lock_request, r->control.status.axis[i].velocity_cmd_rad_s,
                    r->control.status.sample_ms, now, &ht_frame))
#else
                if (HtFdcanDriveStepVelocity(&r->yaw_ht, (enabled & (1U << i)) != 0U,
                    r->control.status.axis[i].velocity_cmd_rad_s, r->control.status.sample_ms, now, &ht_frame))
#endif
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
                if (r->yaw_external_owner)
                {
                    continue;
                }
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
    r->status.yaw_external_owner = r->yaw_external_owner;
    r->status.yaw_handover_priming = r->yaw_handover_priming;
#if defined(BENCH_ENABLE_YAW_POS_LOCK_TEST) && BENCH_ENABLE_YAW_POS_LOCK_TEST
    r->status.yaw_pos_hold_phase = (uint8_t)r->yaw_ht.pos_hold_phase;
    r->status.yaw_pos_hold_target_raw = r->yaw_ht.pos_hold_target_raw;
#endif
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

bool DualRuntimeClearAutoArmFault(DualRuntime_s *r, uint32_t now_ms)
{
    if (r == NULL || !r->config.control.auto_arm_centered_manual ||
        r->control.status.enabled_mask != 0U || r->status.motor_on_mask != 0U)
    {
        return false;
    }
    r->control.boot_armed_once = false;
    r->control.status.boot_armed_once = false;
    r->status.control.boot_armed_once = false;
    r->control.arm_dwell_ms = 0U;
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        if (!(r->config.control.installed_axes & (1U << i)))
        {
            continue;
        }
        r->drive_fault_ms[i] = now_ms;
        if (i == GIMBAL_YAW && YawUsesHt(&r->config))
        {
            if (!r->yaw_external_owner)
            {
                (void)HtFdcanDriveRecoverOff(&r->yaw_ht, now_ms);
            }
            continue;
        }
        (void)DmMitDriveRecoverOff(&r->drive[i], now_ms);
    }
    return true;
}

void DualRuntimeSetYawExternalOwner(DualRuntime_s *r, bool external_owner, uint32_t now_ms)
{
    if (r == NULL || !YawUsesHt(&r->config) ||
        !(r->config.control.installed_axes & (1U << GIMBAL_YAW)))
    {
        return;
    }
    bool was_external = r->yaw_external_owner;
    r->yaw_external_owner = external_owner;
    if (external_owner)
    {
        r->yaw_handover_priming = false;
        r->status.yaw_external_owner = true;
        r->status.yaw_handover_priming = false;
        return;
    }
    r->status.yaw_external_owner = false;
    if (was_external)
    {
        (void)HtFdcanDriveInit(&r->yaw_ht, &r->config.yaw_ht_drive, now_ms);
        /* Skip cold power-up delay since the slave already had the motor powered. */
        r->yaw_ht.stage_ms = now_ms - r->config.yaw_ht_drive.power_up_delay_ms;
        r->drive_fault_ms[GIMBAL_YAW] = now_ms;
        r->yaw_handover_priming = true;
        r->yaw_handover_start_ms = now_ms;
        r->status.yaw_handover_priming = true;
    }
}

void DualRuntimeSetVisionTrack(DualRuntime_s *r, const DualGimbalTrackTarget_s *target)
{
    if (r == NULL)
    {
        return;
    }
    r->vision_world_mode = false;
    DualGimbalSetTrackTarget(&r->control, target);
}

void DualRuntimeSetWorldVisionTrack(DualRuntime_s *r, const DualGimbalTrackTarget_s *world_target)
{
    if (r == NULL)
    {
        return;
    }
    r->vision_world_mode = true;
    if (world_target != NULL && world_target->active)
    {
        r->vision_world_target = *world_target;
    }
    else
    {
        memset(&r->vision_world_target, 0, sizeof(r->vision_world_target));
    }
}

void DualRuntimeSetYawSoftSpan(DualRuntime_s *r, bool enable,
                               double center_mech_rad, double half_span_rad)
{
    if (r == NULL)
    {
        return;
    }
    DualGimbalSetYawSoftSpan(&r->control, enable, center_mech_rad, half_span_rad);
}

bool DualRuntimeAxesHealthy(const DualRuntimeStatus_s *status, uint32_t now_ms)
{
    if (status == NULL ||
        !status->configuration_valid ||
        !status->output_gate ||
        !status->attitude_valid_for_control ||
        status->control.fault != 0U ||
        status->control.enabled_mask != GIMBAL_BOTH_AXES)
    {
        return false;
    }

    /* Pitch (DM4310 MIT) must be fault-free, actively running, and fresh. */
    if (status->drive_fault[GIMBAL_PITCH] != 0U ||
        status->drive_state[GIMBAL_PITCH] != DM_MIT_RUNNING ||
        (status->motor_running_mask & (1U << GIMBAL_PITCH)) == 0U ||
        !status->motor_seen[GIMBAL_PITCH] ||
        (uint32_t)(now_ms - status->motor[GIMBAL_PITCH].received_ms) >
            status->configuration.drive[GIMBAL_PITCH].feedback_timeout_ms)
    {
        return false;
    }

    /* Yaw (HighTorque S2) must be fault-free, actively running, and fresh when owned. */
    if (!status->yaw_external_owner)
    {
        if (status->yaw_ht_fault != 0U ||
            status->yaw_ht_state != HT_DRIVE_RUNNING ||
            (status->motor_running_mask & (1U << GIMBAL_YAW)) == 0U ||
            !status->yaw_ht_seen ||
            status->yaw_ht_motor.fault_code != 0U ||
            (uint32_t)(now_ms - status->yaw_ht_motor.received_ms) >
                status->configuration.yaw_ht_drive.feedback_timeout_ms)
        {
            return false;
        }
    }

    return true;
}

#if defined(BENCH_ENABLE_YAW_POS_LOCK_TEST) && BENCH_ENABLE_YAW_POS_LOCK_TEST
void DualRuntimeSetYawPosLock(DualRuntime_s *r, bool enable)
{
    if (r != NULL)
    {
        r->yaw_pos_lock_request = enable;
    }
}
#endif
