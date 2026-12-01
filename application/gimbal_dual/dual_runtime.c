#include "dual_runtime.h"
#include <math.h>
#include <string.h>

static bool DistinctIds(const DualRuntimeConfig_s *c)
{
    uint16_t ids[4] = {c->drive[0].protocol.esc_id, c->drive[0].protocol.master_id,
                       c->drive[1].protocol.esc_id, c->drive[1].protocol.master_id};
    for (unsigned i = 0U; i < 4U; ++i)
    {
        for (unsigned j = i + 1U; j < 4U; ++j)
        {
            if (ids[i] == ids[j])
            {
                return false;
            }
        }
    }
    return true;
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
    r->status.configuration = *c;
    r->send = send;
    r->context = context;
    bool valid = DualGimbalInit(&r->control, &c->control);
    valid = DualRemoteInit(&r->remote, &c->remote) && valid;
    if (!c->remote.manual_only)
    {
        (void)GimbalVisionInit(&r->vision, &c->vision);
    }
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        valid = DmMitDriveInit(&r->drive[i], &c->drive[i], now) && valid;
        r->status.motor_configured[i] = r->drive[i].configured;
        double actuator_limit = fmin(c->drive[i].protocol.joint_torque_limit_nm,
            (double)c->drive[i].protocol.motor_torque_limit_nm * c->drive[i].protocol.motor_rad_per_joint_rad);
        valid = valid && c->control.axis[i].servo.torque_limit_nm <= actuator_limit &&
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

void DualRuntimeVisionByte(DualRuntime_s *r, uint8_t byte, uint32_t stamp)
{
    if (r->config.remote.manual_only)
    {
        return;
    }
    ++r->status.vision_bytes;
    r->status.vision_updates += GimbalVisionReceiveByte(&r->vision, byte, stamp,
        r->feedback.reference_id, r->feedback.angle_rad[GIMBAL_YAW]);
}

void DualRuntimeCan(DualRuntime_s *r, const DmMitFrame_s *frame, uint32_t stamp, uint32_t now)
{
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        DmMitDriveReceive(&r->drive[i], frame, stamp, now);
    }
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
    r->status.attitude_reference_id = reference;
    r->status.attitude_valid_for_control = r->input_attitude_valid;
}

void DualRuntimeTransportFault(DualRuntime_s *r, uint32_t reason)
{
    r->status.transport_history |= reason;
    r->transport_stop_pending = true;
    DualRemoteInvalidate(&r->remote);
    r->vision.loss_latched = !r->config.remote.manual_only;
    r->vision.target.valid = false;
    DualGimbalInhibit(&r->control, DUAL_FAULT_TRANSPORT);
}

static bool CenteredOff(const DualRuntime_s *r, uint32_t now)
{
    return r->status.remote.valid && r->status.remote.centered && r->status.remote.mode == DUAL_GIMBAL_OFF &&
        now - r->status.remote.received_ms <= r->config.control.remote_timeout_ms && r->control.status.enabled_mask == 0U;
}

bool DualRuntimeVisionSession(DualRuntime_s *r, const GimbalVisionConfig_s *c, uint32_t now)
{
    if (r == NULL || c == NULL || r->config.remote.manual_only || !CenteredOff(r, now) || c->reference_id != r->feedback.reference_id)
    {
        return false;
    }
    if (!GimbalVisionInit(&r->vision, c))
    {
        return false;
    }
    r->config.vision = *c;
    r->status.configuration.vision = *c;
    return true;
}

static void MotorFeedback(DualRuntime_s *r, uint32_t now)
{
    r->feedback.drive_ready_mask = 0U;
    r->status.motor_on_mask = 0U;
    r->status.motor_running_mask = 0U;
    r->status.motors_confirmed_off = true;
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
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
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        DmMitDriveFault(&r->drive[i], DM_DRIVE_TX);
    }
    DualGimbalInhibit(&r->control, DUAL_FAULT_TRANSPORT);
    DmMitFrame_s stop[2];
    mask = DisablePair(r, stop);
    /* One bounded emergency attempt. Never retry in a loop or wait for CAN. */
    if (!emergency && mask != 0U && r->send(r->context, stop, mask, true))
    {
        ++r->status.tx_batches;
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
    if (CenteredOff(r, now) && (!r->tuning_needs_off || TuningOffFresh(r)))
    {
        if (!r->config.remote.manual_only && r->vision.loss_latched && r->config.vision.reference_id == r->feedback.reference_id)
        {
            (void)GimbalVisionInit(&r->vision, &r->config.vision);
        }
        for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
        {
            (void)DmMitDriveRecoverOff(&r->drive[i], now);
        }
    }
    MotorFeedback(r, now);
    const GimbalVisionTarget_s *target = NULL;
    if (!r->config.remote.manual_only)
    {
        r->status.vision = GimbalVisionSnapshot(&r->vision, now);
        target = &r->status.vision;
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
    uint8_t mask = 0U;
    bool drive_fault = false;
    if (r->status.output_gate)
    {
        for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
        {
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
            DmMitFrame_s unused;
            (void)DmMitDriveStep(&r->drive[i], false, 0.0f, now, now, &unused);
        }
        mask = DisablePair(r, frames);
    }
    Submit(r, frames, mask, emergency);
    r->transport_stop_pending = false;
    r->status.control = r->control.status;
    r->status.dbus = r->remote.decoder.input;
    r->status.vision_configured = r->vision.configured;
    r->status.vision_loss_latched = r->vision.loss_latched;
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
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
            if (!s->motor_seen[i] || s->motor[i].on || s->drive_fault[i] ||
                s->drive_state[i] != DM_MIT_READY ||
                now - s->motor[i].received_ms > s->configuration.drive[i].feedback_timeout_ms)
                return false;
    }
    return true;
}
bool DualRuntimeApplyGains(DualRuntime_s *r, const float gains[6], uint32_t now)
{
    if (r == NULL || !DualRuntimeGainsValid(gains) || !DualRuntimeTuningStopped(&r->status, now))
        return false;
    for (unsigned i = 0; i < 2U; ++i)
    {
        GimbalServoConfig_s *c = &r->control.config.axis[i].servo;
        c->angle_kp_s = gains[i * 3U];
        c->rate_kp_nm_s = gains[i * 3U + 1U];
        c->rate_ki_nm = gains[i * 3U + 2U];
        r->control.servo[i].config = *c;
        r->config.control.axis[i].servo = *c;
        r->status.configuration.control.axis[i].servo = *c;
    }
    DualGimbalInhibit(&r->control, 0U);
    r->tuning_needs_off = true;
    r->tuning_off_sequence = r->remote.decoder.input.sequence;
    r->tuning_applied_ms = now;
    r->status.control = r->control.status;
    return true;
}
