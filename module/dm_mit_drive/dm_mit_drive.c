#include "dm_mit_drive.h"
#include <math.h>
#include <string.h>

enum { PARAMETER_ID = 0x7FFU, READ_REGISTER = 0x33U, MODE_REGISTER = 0x0AU,
       MIT_MODE = 1U, ENABLE = 0xFCU, DISABLE = 0xFDU };

void DmMitDriveFault(DmMitDrive_s *d, uint32_t fault)
{
    if (d != NULL)
    {
        d->fault |= fault;
        d->state = DM_MIT_FAULT;
    }
}

static void Enter(DmMitDrive_s *d, DmMitDriveState_e state, uint32_t now)
{
    d->state = state;
    d->stage_ms = now;
    d->have_tx = false;
}

bool DmMitDriveInit(DmMitDrive_s *d, const DmMitDriveConfig_s *c, uint32_t now)
{
    if (d == NULL)
    {
        return false;
    }
    memset(d, 0, sizeof(*d));
    if (c == NULL || !DmMitConfigValid(&c->protocol) || !c->encoder_confirmed ||
        !isfinite(c->position_zero_motor_rad) || !isfinite(c->position_wrap_rad) || c->position_wrap_rad < 0.0f ||
        c->position_wrap_rad > 2.0 * c->protocol.pmax_rad ||
        !isfinite(c->temperature_limit_c) || c->temperature_limit_c <= 0.0f ||
        c->temperature_limit_c > 255.0f || c->feedback_timeout_ms < 4U || c->feedback_timeout_ms > 1000U ||
        c->retry_ms < 2U || c->retry_ms > c->feedback_timeout_ms / 2U ||
        c->setup_timeout_ms < 100U || c->setup_timeout_ms > 10000U)
    {
        DmMitDriveFault(d, DM_DRIVE_CONFIG);
        return false;
    }
    d->config = *c;
    d->configured = true;
    Enter(d, DM_MIT_STOPPING, now);
    return true;
}

static void Special(const DmMitDrive_s *d, uint8_t command, DmMitFrame_s *frame)
{
    *frame = (DmMitFrame_s){.id = d->config.protocol.esc_id, .length = 8U};
    memset(frame->data, 0xFF, sizeof(frame->data));
    frame->data[7] = command;
}

bool DmMitDriveDisable(const DmMitDrive_s *d, DmMitFrame_s *frame)
{
    if (frame == NULL)
    {
        return false;
    }
    memset(frame, 0, sizeof(*frame));
    if (d == NULL || !d->configured)
    {
        return false;
    }
    Special(d, DISABLE, frame);
    return true;
}

void DmMitDriveReceive(DmMitDrive_s *d, const DmMitFrame_s *frame, uint32_t stamp, uint32_t now)
{
    if (d == NULL || !d->configured || frame == NULL || frame->length != 8U ||
        frame->id != d->config.protocol.master_id || now - stamp > d->config.feedback_timeout_ms)
    {
        return;
    }
    const uint8_t *b = frame->data;
    if ((b[0] | ((uint16_t)b[1] << 8)) == d->config.protocol.esc_id && b[2] == READ_REGISTER)
    {
        if (b[3] == MODE_REGISTER && d->state == DM_MIT_CHECK_MODE && d->have_tx &&
            stamp - d->stage_ms <= d->config.setup_timeout_ms)
        {
            uint32_t mode = b[4] | ((uint32_t)b[5] << 8) | ((uint32_t)b[6] << 16) | ((uint32_t)b[7] << 24);
            if (mode != MIT_MODE)
            {
                DmMitDriveFault(d, DM_DRIVE_MODE);
            }
            else
            {
                d->mode_confirmed = true;
                Enter(d, DM_MIT_READY, stamp);
            }
        }
        return;
    }
    DmMitFeedback_s next;
    if (!DmMitDecode(&d->config.protocol, frame, stamp, &next))
    {
        return;
    }
    if (d->have_feedback && stamp - d->feedback.received_ms >= 0x80000000U)
    {
        return; /* Reordered feedback cannot renew time or overwrite health. */
    }
    double position = next.raw_motor_position_rad;
    if (d->have_feedback)
    {
        double delta = position - d->feedback.raw_motor_position_rad;
        if (d->config.position_wrap_rad > 0.0f)
        {
            delta = remainder(delta, d->config.position_wrap_rad);
        }
        uint32_t gap = stamp - d->feedback.received_ms;
        double budget = d->config.protocol.vmax_rad_s * (((double)gap + 1.0) * 0.001) +
                        4.0 * d->config.protocol.pmax_rad / 65535.0;
        if (gap > d->config.feedback_timeout_ms)
        {
            DmMitDriveFault(d, DM_DRIVE_TIMEOUT | DM_DRIVE_POSITION);
        }
        else if (fabs(delta) > budget)
        {
            DmMitDriveFault(d, DM_DRIVE_POSITION);
        }
        position = d->continuous_motor_rad + delta;
    }
    d->continuous_motor_rad = position;
    d->mechanical_rad = (float)((position - d->config.position_zero_motor_rad) *
        d->config.protocol.direction / d->config.protocol.motor_rad_per_joint_rad);
    d->feedback = next;
    d->have_feedback = true;
    ++d->feedback_count;
    if (!isfinite(d->mechanical_rad) || next.state > 1U ||
        next.mos_temperature_c >= d->config.temperature_limit_c || next.rotor_temperature_c >= d->config.temperature_limit_c)
    {
        DmMitDriveFault(d, DM_DRIVE_FEEDBACK);
    }
    if (d->state == DM_MIT_STOPPING && !next.on && d->have_tx &&
        stamp - d->stage_ms <= d->config.setup_timeout_ms)
    {
        Enter(d, d->mode_confirmed ? DM_MIT_READY : DM_MIT_CHECK_MODE, stamp);
    }
    else if (d->state == DM_MIT_STARTING && next.on && stamp - d->stage_ms <= d->config.feedback_timeout_ms)
    {
        Enter(d, DM_MIT_RUNNING, stamp);
    }
}

bool DmMitDriveAvailable(const DmMitDrive_s *d, uint32_t now)
{
    return d != NULL && d->configured && d->fault == 0U && d->mode_confirmed && d->have_feedback &&
        d->state >= DM_MIT_READY && d->state <= DM_MIT_RUNNING &&
        now - d->feedback.received_ms <= d->config.feedback_timeout_ms;
}

bool DmMitDriveRecoverOff(DmMitDrive_s *d, uint32_t now)
{
    if (d == NULL || !d->configured || !d->fault ||
        (d->fault & (DM_DRIVE_CONFIG | DM_DRIVE_MODE | DM_DRIVE_POSITION)) ||
        !d->have_feedback || d->feedback.state != 0U ||
        now - d->feedback.received_ms > d->config.feedback_timeout_ms ||
        d->feedback.mos_temperature_c >= d->config.temperature_limit_c ||
        d->feedback.rotor_temperature_c >= d->config.temperature_limit_c)
    {
        return false;
    }
    d->fault = 0U;
    d->mode_confirmed = false;
    Enter(d, DM_MIT_CHECK_MODE, now);
    return true;
}

bool DmMitDriveStep(DmMitDrive_s *d, bool enable, float torque, uint32_t command_ms,
                    uint32_t now, DmMitFrame_s *frame)
{
    if (frame == NULL)
    {
        return false;
    }
    memset(frame, 0, sizeof(*frame));
    if (d == NULL || !d->configured)
    {
        return false;
    }
    if (!isfinite(torque) || (enable && now - command_ms > d->config.protocol.command_timeout_ms))
    {
        DmMitDriveFault(d, DM_DRIVE_FEEDBACK);
    }
    if ((d->state == DM_MIT_RUNNING && (!DmMitDriveAvailable(d, now) || !d->feedback.on)) ||
        (d->state == DM_MIT_READY && d->feedback.on))
    {
        DmMitDriveFault(d, DM_DRIVE_FEEDBACK);
    }
    if ((d->state == DM_MIT_STOPPING || d->state == DM_MIT_CHECK_MODE) &&
        now - d->stage_ms > d->config.setup_timeout_ms)
    {
        DmMitDriveFault(d, DM_DRIVE_TIMEOUT);
    }
    if (d->state == DM_MIT_STARTING && now - d->stage_ms > d->config.feedback_timeout_ms)
    {
        DmMitDriveFault(d, DM_DRIVE_TIMEOUT);
    }
    if (!enable && d->state >= DM_MIT_PRIMED && d->state <= DM_MIT_RUNNING)
    {
        Enter(d, DM_MIT_STOPPING, now);
    }
    bool periodic = d->state != DM_MIT_RUNNING && !(enable && d->state == DM_MIT_READY) && d->state != DM_MIT_PRIMED;
    if (periodic && d->have_tx && now - d->last_tx_ms < d->config.retry_ms)
    {
        return false;
    }
    switch (d->state)
    {
        case DM_MIT_CHECK_MODE:
            *frame = (DmMitFrame_s){.id = PARAMETER_ID, .length = 4U,
                .data = {(uint8_t)d->config.protocol.esc_id, (uint8_t)(d->config.protocol.esc_id >> 8), READ_REGISTER, MODE_REGISTER}};
            break;
        case DM_MIT_READY:
            if (enable && DmMitDriveAvailable(d, now))
            {
                (void)DmMitEncodeTorque(&d->config.protocol, 0.0f, true, now, now, frame);
                Enter(d, DM_MIT_PRIMED, now);
            }
            else
            {
                Special(d, DISABLE, frame);
            }
            break;
        case DM_MIT_PRIMED:
            Special(d, ENABLE, frame);
            Enter(d, DM_MIT_STARTING, now);
            break;
        case DM_MIT_STARTING:
            /* No torque until fresh ON feedback; retry the enable request. */
            Special(d, ENABLE, frame);
            break;
        case DM_MIT_RUNNING:
            if (!DmMitEncodeTorque(&d->config.protocol, torque, true, command_ms, now, frame))
            {
                DmMitDriveFault(d, DM_DRIVE_FEEDBACK);
                Special(d, DISABLE, frame);
            }
            break;
        default:
            Special(d, DISABLE, frame);
            break;
    }
    d->last_tx_ms = now;
    d->have_tx = true;
    return frame->length != 0U;
}
