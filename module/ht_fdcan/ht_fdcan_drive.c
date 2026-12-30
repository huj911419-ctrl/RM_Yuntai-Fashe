/** @file ht_fdcan_drive.c
 * @brief Nonblocking, single-owner state machine implementation for HighTorque S2. */
#include "ht_fdcan_drive.h"

#include <math.h>
#include <string.h>

/* HighTorque S2 TINT16 wire scale is 10000 LSB/rev.
 * Live HTDW-5036-02-CNE Classic 1M feedback wraps single-turn position at
 * +/-0.5 rev (+/-5000 LSB, period 10000), while multi-turn TINT16 wraps at
 * int16 +/-32768 LSB (period 65536). Fold +/-10000 only right across the
 * +/-5000 seam so real position jumps are still caught by the delta budget. */
enum
{
    HT_TINT16_SINGLE_TURN_LSB     = 10000,
    HT_TINT16_SINGLE_TURN_SEAM_LO = 4000,
    HT_TINT16_SINGLE_TURN_SEAM_HI = 5100
};

static uint8_t TargetModeByte(HtFdcanControlMode_e control_mode)
{
    return (control_mode == HT_CTRL_VELOCITY) ? (uint8_t)HT_MODE_VEL : (uint8_t)HT_MODE_MIT;
}

static bool DriveConfigValid(const HtFdcanDriveConfig_s *c)
{
    if (c == NULL ||
        (c->control_mode != HT_CTRL_VELOCITY && c->control_mode != HT_CTRL_MIT) ||
        !HtFdcanTransportConfigValid(&c->protocol))
    {
        return false;
    }
    if (c->protocol.classic_can)
    {
        if (c->protocol.control_format != HT_FORMAT_TINT16 ||
            c->control_mode != HT_CTRL_VELOCITY)
        {
            return false;
        }
    }
    else if (c->protocol.control_format != HT_FORMAT_TINT32)
    {
        return false;
    }
    if (c->power_up_delay_ms < 500U || c->power_up_delay_ms > 5000U ||
        c->feedback_timeout_ms < 4U || c->feedback_timeout_ms > 1000U ||
        c->setup_timeout_ms < 100U || c->setup_timeout_ms > 10000U ||
        c->retry_ms < 2U || c->retry_ms > c->feedback_timeout_ms / 2U)
    {
        return false;
    }
    if (!isfinite(c->run_velocity_limit_rad_s) || c->run_velocity_limit_rad_s <= 0.0f ||
        !isfinite(c->stop_velocity_limit_rad_s) || c->stop_velocity_limit_rad_s <= 0.0f ||
        c->stop_velocity_limit_rad_s > c->run_velocity_limit_rad_s ||
        c->protocol.velocity_limit_rad_s > c->run_velocity_limit_rad_s)
    {
        return false;
    }
    if (!isfinite(c->run_torque_limit_nm) || c->run_torque_limit_nm <= 0.0f ||
        !isfinite(c->stop_torque_limit_nm) || c->stop_torque_limit_nm <= 0.0f ||
        c->stop_torque_limit_nm > c->run_torque_limit_nm)
    {
        return false;
    }
    if (!isfinite(c->max_position_error_rad) || c->max_position_error_rad <= 0.0f ||
        !isfinite(c->position_zero_rad))
    {
        return false;
    }
    return true;
}

static bool FeedbackFresh(const HtFdcanDrive_s *d, uint32_t now_ms)
{
    return d->have_feedback &&
           (uint32_t)(now_ms - d->feedback.received_ms) <= d->config.feedback_timeout_ms;
}

static void Enter(HtFdcanDrive_s *d, HtFdcanDriveState_e state, uint32_t now_ms)
{
    d->state = state;
    d->stage_ms = now_ms;
    d->have_tx = false;
    d->stop_cmd_sent = false;
    d->stop_query_sent = false;
    if (state != HT_DRIVE_RUNNING)
    {
        d->torque_feedback_valid = false;
        d->pos_hold_phase = HT_POS_HOLD_OFF;
    }
}

static bool EmitStop(HtFdcanDrive_s *d, uint32_t now_ms, HtFdcanFrame_s *frame)
{
    if (!HtFdcanEncodeStop(&d->config.protocol, d->config.protocol.control_format, frame))
    {
        return false;
    }
    d->last_tx_ms = now_ms;
    d->have_tx = true;
    d->stop_cmd_sent = true;
    d->stop_query_sent = false;
    return true;
}

static bool EmitQueryState(HtFdcanDrive_s *d, uint32_t now_ms, HtFdcanFrame_s *frame)
{
    if (!HtFdcanEncodeQueryState(&d->config.protocol, d->config.protocol.control_format, frame))
    {
        return false;
    }
    d->last_tx_ms = now_ms;
    d->have_tx = true;
    d->stop_query_sent = true;
    d->stop_query_ms = now_ms;
    return true;
}

static bool EmitPrime(HtFdcanDrive_s *d, uint32_t now_ms, HtFdcanFrame_s *frame)
{
    bool ok = false;
    if (d->config.control_mode == HT_CTRL_VELOCITY)
    {
        ok = HtFdcanEncodeVelocity(&d->config.protocol, 0.0f, true, now_ms, now_ms, frame);
    }
    else
    {
        HtFdcanMitCommand_s zero_cmd = {
            .position_rad = (float)d->mechanical_rad,
            .velocity_rad_s = 0.0f,
            .torque_ff_nm = 0.0f,
            .kp = 0.0f,
            .kd = 0.0f
        };
        ok = HtFdcanEncodeMit(&d->config.protocol, d->config.position_zero_rad,
                              &zero_cmd, true, now_ms, now_ms, frame);
    }
    if (!ok)
    {
        return false;
    }
    d->last_tx_ms = now_ms;
    d->have_tx = true;
    return true;
}

void HtFdcanDriveFault(HtFdcanDrive_s *d, uint32_t fault)
{
    if (d != NULL)
    {
        d->fault |= fault;
        d->state = HT_DRIVE_FAULT;
        d->stop_cmd_sent = false;
        d->stop_query_sent = false;
        d->torque_feedback_valid = false;
        d->pos_hold_phase = HT_POS_HOLD_OFF;
    }
}

bool HtFdcanDriveInit(HtFdcanDrive_s *d, const HtFdcanDriveConfig_s *c, uint32_t now_ms)
{
    if (d == NULL)
    {
        return false;
    }
    memset(d, 0, sizeof(*d));
    if (!DriveConfigValid(c))
    {
        d->fault = HT_FAULT_CONFIG;
        d->state = HT_DRIVE_UNCONFIGURED;
        return false;
    }
    d->config = *c;
    d->configured = true;
    Enter(d, HT_DRIVE_POWER_WAIT, now_ms);
    return true;
}

bool HtFdcanDriveOutputAllowed(const HtFdcanDrive_s *d)
{
    if (d == NULL || !d->configured || !d->config.encoder_confirmed)
    {
        return false;
    }
    if (d->config.control_mode == HT_CTRL_VELOCITY)
    {
        return HtFdcanVelocityConfigValid(&d->config.protocol);
    }
    if (d->config.control_mode == HT_CTRL_MIT)
    {
        return HtFdcanMitConfigValid(&d->config.protocol);
    }
    return false;
}

bool HtFdcanDriveTorqueValid(const HtFdcanDrive_s *d, uint32_t now_ms)
{
    return d != NULL && d->configured && d->fault == 0U &&
           !d->config.protocol.classic_can &&
           d->state == HT_DRIVE_RUNNING && d->torque_feedback_valid &&
           d->feedback.fault_code == HT_ERR_NONE &&
           d->feedback.mode == TargetModeByte(d->config.control_mode) &&
           FeedbackFresh(d, now_ms);
}

bool HtFdcanDriveAvailable(const HtFdcanDrive_s *d, uint32_t now_ms)
{
    return d != NULL && d->configured && d->model_confirmed && d->fault == 0U &&
           d->state >= HT_DRIVE_READY && d->state <= HT_DRIVE_RUNNING &&
           FeedbackFresh(d, now_ms);
}

bool HtFdcanDriveEmergencyStop(const HtFdcanDrive_s *d, HtFdcanFrame_s *frame)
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
    return HtFdcanEncodeStop(&d->config.protocol, d->config.protocol.control_format, frame);
}

bool HtFdcanDriveRecoverOff(HtFdcanDrive_s *d, uint32_t now_ms)
{
    if (d == NULL || !d->configured || d->fault == 0U || !d->model_confirmed)
    {
        return false;
    }
    if ((d->fault & (HT_FAULT_CONFIG | HT_FAULT_MODEL | HT_FAULT_POSITION)) != 0U)
    {
        return false;
    }
    if (!FeedbackFresh(d, now_ms))
    {
        return false;
    }
    if (d->feedback.format != d->config.protocol.control_format ||
        d->feedback.mode != (uint8_t)HT_MODE_STOP ||
        d->feedback.fault_code != HT_ERR_NONE)
    {
        return false;
    }
    if (fabsf(d->mechanical_velocity_rad_s) > d->config.stop_velocity_limit_rad_s ||
        fabsf(d->feedback.torque_nm) > d->config.stop_torque_limit_nm)
    {
        return false;
    }
    d->fault = 0U;
    d->last_motor_fault_code = HT_ERR_NONE;
    Enter(d, HT_DRIVE_READY, now_ms);
    return true;
}

void HtFdcanDriveReceive(HtFdcanDrive_s *d, const HtFdcanFrame_s *frame,
                         uint32_t stamp, uint32_t now_ms)
{
    if (d == NULL || !d->configured || frame == NULL)
    {
        return;
    }
    if ((uint32_t)(now_ms - stamp) > d->config.feedback_timeout_ms)
    {
        return;
    }

    if (d->state == HT_DRIVE_CHECK_MODEL)
    {
        if (d->config.protocol.classic_can)
        {
            HtFdcanVersion_s ver;
            if (!HtFdcanDecodeVersion(&d->config.protocol, frame, HT_QUERY_FW_VERSION, &ver))
            {
                return;
            }
            if (ver.major != 0U || ver.minor != 0U || ver.patch != 0U)
            {
                d->model_confirmed = true;
                Enter(d, HT_DRIVE_STOPPING, stamp);
            }
            else
            {
                HtFdcanDriveFault(d, HT_FAULT_MODEL);
            }
            return;
        }
        HtFdcanModelReply_s reply;
        if (!HtFdcanDecodeModel(&d->config.protocol, frame, &reply))
        {
            return;
        }
        if (reply.matches_expected)
        {
            d->model_confirmed = true;
            Enter(d, HT_DRIVE_STOPPING, stamp);
        }
        else
        {
            HtFdcanDriveFault(d, HT_FAULT_MODEL);
        }
        return;
    }

    if (d->state < HT_DRIVE_STOPPING)
    {
        return;
    }

    HtFdcanFeedback_s next;
    if (!HtFdcanDecodeState(&d->config.protocol, frame, stamp, &next))
    {
        return;
    }
    if (next.format != d->config.protocol.control_format)
    {
        return;
    }
    if (d->have_feedback && (uint32_t)(stamp - d->feedback.received_ms) >= 0x80000000U)
    {
        return; /* Reject reordered frames. */
    }

    double ratio = (double)d->config.protocol.motor_rad_per_joint_rad;
    double dir = (double)d->config.protocol.direction;
    double motor_pos_rad = next.position_rad;
    if (d->config.protocol.classic_can)
    {
        int16_t raw = (int16_t)next.position_raw;
        if (!d->have_unwrap_i16)
        {
            d->prev_pos_raw_i16 = raw;
            d->unwrapped_pos_raw_i16 = (int64_t)raw;
            d->have_unwrap_i16 = true;
        }
        else
        {
            int32_t raw32 = (int32_t)raw;
            int32_t prev32 = (int32_t)d->prev_pos_raw_i16;
            int32_t diff32;
            if (prev32 >= HT_TINT16_SINGLE_TURN_SEAM_LO && prev32 <= HT_TINT16_SINGLE_TURN_SEAM_HI &&
                raw32 <= -HT_TINT16_SINGLE_TURN_SEAM_LO && raw32 >= -HT_TINT16_SINGLE_TURN_SEAM_HI)
            {
                diff32 = (raw32 - prev32) + HT_TINT16_SINGLE_TURN_LSB;
            }
            else if (prev32 <= -HT_TINT16_SINGLE_TURN_SEAM_LO && prev32 >= -HT_TINT16_SINGLE_TURN_SEAM_HI &&
                     raw32 >= HT_TINT16_SINGLE_TURN_SEAM_LO && raw32 <= HT_TINT16_SINGLE_TURN_SEAM_HI)
            {
                diff32 = (raw32 - prev32) - HT_TINT16_SINGLE_TURN_LSB;
            }
            else
            {
                diff32 = (int32_t)(int16_t)((uint16_t)raw - (uint16_t)d->prev_pos_raw_i16);
            }
            d->prev_pos_raw_i16 = raw;
            d->unwrapped_pos_raw_i16 += (int64_t)diff32;
        }
        motor_pos_rad = ((double)d->unwrapped_pos_raw_i16 / HT_FDCAN_TINT16_POS_SCALE) * HT_FDCAN_TWO_PI;
    }
    double next_mech_rad = (motor_pos_rad - (double)d->config.position_zero_rad) * dir / ratio;
    float next_mech_vel = (float)((double)next.velocity_rad_s * dir / ratio);
    if (!isfinite(next_mech_rad) || !isfinite(next_mech_vel) || !isfinite(next.torque_nm))
    {
        HtFdcanDriveFault(d, HT_FAULT_FEEDBACK);
        return;
    }

    if (d->have_feedback)
    {
        uint32_t gap = (uint32_t)(stamp - d->feedback.received_ms);
        double delta_rad = next_mech_rad - d->mechanical_rad;
        double budget = (double)d->config.run_velocity_limit_rad_s * (((double)gap + 1.0) * 0.001) + 0.01;
        if ((d->state == HT_DRIVE_STARTING || d->state == HT_DRIVE_RUNNING) &&
            gap > d->config.feedback_timeout_ms)
        {
            HtFdcanDriveFault(d, HT_FAULT_TIMEOUT | HT_FAULT_POSITION);
        }
        else if (fabs(delta_rad) > budget)
        {
            HtFdcanDriveFault(d, HT_FAULT_POSITION);
        }
    }

    d->feedback = next;
    d->mechanical_rad = next_mech_rad;
    d->mechanical_velocity_rad_s = next_mech_vel;
    d->have_feedback = true;
    ++d->feedback_count;

    if (next.fault_code != HT_ERR_NONE)
    {
        d->last_motor_fault_code = next.fault_code;
        if (d->state == HT_DRIVE_FAULT)
        {
            /* Preserve stop_cmd_sent / stop_query_sent so STOP -> QUERY_STATE
             * alternates cleanly across 1-frame-lagged mode=0x04 / fault=0x15 replies. */
            d->fault |= HT_FAULT_MOTOR_ERROR;
            d->torque_feedback_valid = false;
        }
        else
        {
            HtFdcanDriveFault(d, HT_FAULT_MOTOR_ERROR);
        }
        return;
    }

    if (d->state == HT_DRIVE_STOPPING)
    {
        d->torque_feedback_valid = false;
        if (d->stop_cmd_sent && d->stop_query_sent &&
            (uint32_t)(stamp - d->stop_query_ms) < 0x80000000U &&
            next.mode == (uint8_t)HT_MODE_STOP &&
            fabsf(next_mech_vel) <= d->config.stop_velocity_limit_rad_s)
        {
            if (fabsf(next.torque_nm) <= d->config.stop_torque_limit_nm)
            {
                Enter(d, HT_DRIVE_READY, stamp);
            }
            else
            {
                HtFdcanDriveFault(d, HT_FAULT_FEEDBACK);
            }
        }
        return;
    }

    if (d->state == HT_DRIVE_READY)
    {
        d->torque_feedback_valid = false;
        if (next.mode != (uint8_t)HT_MODE_STOP)
        {
            HtFdcanDriveFault(d, HT_FAULT_MODE);
        }
        return;
    }

    uint8_t target_mode = TargetModeByte(d->config.control_mode);

    if (d->state == HT_DRIVE_STARTING)
    {
        /* Confirmed S2 v0.8.1 startup transient (~4 ms HT_MODE_CALIB_CUR_ZERO):
         * torque is explicitly marked invalid and monitored against run limits. */
        d->torque_feedback_valid = false;
        if (fabsf(next_mech_vel) > d->config.run_velocity_limit_rad_s ||
            fabsf(next.torque_nm) > d->config.run_torque_limit_nm)
        {
            HtFdcanDriveFault(d, HT_FAULT_FEEDBACK);
            return;
        }
        if (next.mode != (uint8_t)HT_MODE_STOP &&
            next.mode != (uint8_t)HT_MODE_CALIB_CUR_ZERO &&
            next.mode != target_mode)
        {
            HtFdcanDriveFault(d, HT_FAULT_MODE);
            return;
        }
        if (next.mode == target_mode &&
            d->have_tx &&
            (uint32_t)(stamp - d->stage_ms) < 0x80000000U &&
            (uint32_t)(stamp - d->stage_ms) <= d->config.feedback_timeout_ms)
        {
            Enter(d, HT_DRIVE_RUNNING, stamp);
            d->torque_feedback_valid = !d->config.protocol.classic_can;
        }
        return;
    }

    if (d->state == HT_DRIVE_RUNNING)
    {
        if (fabsf(next_mech_vel) > d->config.run_velocity_limit_rad_s ||
            fabsf(next.torque_nm) > d->config.run_torque_limit_nm)
        {
            HtFdcanDriveFault(d, HT_FAULT_FEEDBACK);
            return;
        }
        if (d->pos_hold_phase != HT_POS_HOLD_OFF)
        {
            d->torque_feedback_valid = false;
            switch (d->pos_hold_phase)
            {
                case HT_POS_HOLD_STOP_TO_POS:
                    if (next.mode != (uint8_t)HT_MODE_VEL && next.mode != (uint8_t)HT_MODE_STOP)
                    {
                        HtFdcanDriveFault(d, HT_FAULT_MODE);
                        return;
                    }
                    if (next.mode == (uint8_t)HT_MODE_STOP)
                    {
                        d->pos_hold_target_raw = next.position_raw;
                        d->pos_hold_start_mech_rad = d->mechanical_rad;
                        d->pos_hold_phase = HT_POS_HOLD_ENTER_POS;
                        d->pos_hold_phase_ms = stamp;
                    }
                    return;

                case HT_POS_HOLD_ENTER_POS:
                    if (next.mode != (uint8_t)HT_MODE_STOP &&
                        next.mode != (uint8_t)HT_MODE_CALIB_CUR_ZERO &&
                        next.mode != (uint8_t)HT_MODE_POSITION)
                    {
                        HtFdcanDriveFault(d, HT_FAULT_MODE);
                        return;
                    }
                    if (fabs(d->mechanical_rad - d->pos_hold_start_mech_rad) > 0.25 ||
                        fabsf(next_mech_vel) > 2.0f)
                    {
                        HtFdcanDriveFault(d, HT_FAULT_POSITION);
                        return;
                    }
                    if (next.mode == (uint8_t)HT_MODE_POSITION)
                    {
                        d->pos_hold_phase = HT_POS_HOLD_HOLDING;
                        d->pos_hold_phase_ms = stamp;
                    }
                    return;

                case HT_POS_HOLD_HOLDING:
                    if (next.mode != (uint8_t)HT_MODE_POSITION)
                    {
                        HtFdcanDriveFault(d, HT_FAULT_MODE);
                        return;
                    }
                    if (fabs(d->mechanical_rad - d->pos_hold_start_mech_rad) > 0.25 ||
                        fabsf(next_mech_vel) > 2.0f)
                    {
                        HtFdcanDriveFault(d, HT_FAULT_POSITION);
                        return;
                    }
                    return;

                case HT_POS_HOLD_STOP_TO_VEL:
                    if (next.mode != (uint8_t)HT_MODE_POSITION && next.mode != (uint8_t)HT_MODE_STOP)
                    {
                        HtFdcanDriveFault(d, HT_FAULT_MODE);
                        return;
                    }
                    if (next.mode == (uint8_t)HT_MODE_STOP)
                    {
                        d->pos_hold_phase = HT_POS_HOLD_ENTER_VEL;
                        d->pos_hold_phase_ms = stamp;
                    }
                    return;

                case HT_POS_HOLD_ENTER_VEL:
                    if (next.mode != (uint8_t)HT_MODE_STOP &&
                        next.mode != (uint8_t)HT_MODE_CALIB_CUR_ZERO &&
                        next.mode != (uint8_t)HT_MODE_VEL)
                    {
                        HtFdcanDriveFault(d, HT_FAULT_MODE);
                        return;
                    }
                    if (next.mode == (uint8_t)HT_MODE_VEL)
                    {
                        d->pos_hold_phase = HT_POS_HOLD_OFF;
                    }
                    return;

                default:
                    d->pos_hold_phase = HT_POS_HOLD_OFF;
                    return;
            }
        }
        if (next.mode != target_mode)
        {
            /* HT_MODE_CALIB_CUR_ZERO (0x06) or STOP is NOT allowed in steady RUNNING. */
            HtFdcanDriveFault(d, HT_FAULT_MODE);
            return;
        }
        d->torque_feedback_valid = !d->config.protocol.classic_can;
        return;
    }

    d->torque_feedback_valid = false;
}

static bool StepCommon(HtFdcanDrive_s *d, bool enable, float vel_rad_s,
                       const HtFdcanMitCommand_s *cmd, uint32_t command_ms,
                       uint32_t now_ms, HtFdcanFrame_s *frame)
{
    bool retry_due = !d->have_tx || (uint32_t)(now_ms - d->last_tx_ms) >= d->config.retry_ms;

    switch (d->state)
    {
        case HT_DRIVE_POWER_WAIT:
            if ((uint32_t)(now_ms - d->stage_ms) < d->config.power_up_delay_ms)
            {
                return false;
            }
            Enter(d, HT_DRIVE_CHECK_MODEL, now_ms);
            if (!(d->config.protocol.classic_can
                      ? HtFdcanEncodeQueryVersion(&d->config.protocol, HT_QUERY_FW_VERSION, frame)
                      : HtFdcanEncodeQueryModel(&d->config.protocol, frame)))
            {
                return false;
            }
            d->last_tx_ms = now_ms;
            d->have_tx = true;
            return true;

        case HT_DRIVE_CHECK_MODEL:
            if ((uint32_t)(now_ms - d->stage_ms) > d->config.setup_timeout_ms)
            {
                HtFdcanDriveFault(d, HT_FAULT_TIMEOUT);
                return EmitStop(d, now_ms, frame);
            }
            if (!retry_due)
            {
                return false;
            }
            if (!(d->config.protocol.classic_can
                      ? HtFdcanEncodeQueryVersion(&d->config.protocol, HT_QUERY_FW_VERSION, frame)
                      : HtFdcanEncodeQueryModel(&d->config.protocol, frame)))
            {
                return false;
            }
            d->last_tx_ms = now_ms;
            d->have_tx = true;
            return true;

        case HT_DRIVE_STOPPING:
            if ((uint32_t)(now_ms - d->stage_ms) > d->config.setup_timeout_ms)
            {
                HtFdcanDriveFault(d, HT_FAULT_TIMEOUT);
                return EmitStop(d, now_ms, frame);
            }
            if (!retry_due)
            {
                return false;
            }
            if (!d->stop_cmd_sent || d->stop_query_sent)
            {
                return EmitStop(d, now_ms, frame);
            }
            return EmitQueryState(d, now_ms, frame);

        case HT_DRIVE_READY:
            if (!enable)
            {
                if (!retry_due)
                {
                    return false;
                }
                return EmitQueryState(d, now_ms, frame);
            }
            if (!HtFdcanDriveOutputAllowed(d))
            {
                HtFdcanDriveFault(d, HT_FAULT_OUTPUT_LOCKED);
                return EmitStop(d, now_ms, frame);
            }
            if (!HtFdcanDriveAvailable(d, now_ms))
            {
                HtFdcanDriveFault(d, HT_FAULT_TIMEOUT);
                return EmitStop(d, now_ms, frame);
            }
            Enter(d, HT_DRIVE_STARTING, now_ms);
            if (!EmitPrime(d, now_ms, frame))
            {
                HtFdcanDriveFault(d, HT_FAULT_FEEDBACK);
                return EmitStop(d, now_ms, frame);
            }
            return true;

        case HT_DRIVE_STARTING:
            if (!enable)
            {
                Enter(d, HT_DRIVE_STOPPING, now_ms);
                return EmitStop(d, now_ms, frame);
            }
            if ((uint32_t)(now_ms - d->stage_ms) > d->config.feedback_timeout_ms)
            {
                HtFdcanDriveFault(d, HT_FAULT_TIMEOUT);
                return EmitStop(d, now_ms, frame);
            }
            if (!retry_due)
            {
                return false;
            }
            if (!EmitPrime(d, now_ms, frame))
            {
                HtFdcanDriveFault(d, HT_FAULT_FEEDBACK);
                return EmitStop(d, now_ms, frame);
            }
            return true;

        case HT_DRIVE_RUNNING:
            if (!enable)
            {
                Enter(d, HT_DRIVE_STOPPING, now_ms);
                return EmitStop(d, now_ms, frame);
            }
            if (!HtFdcanDriveAvailable(d, now_ms))
            {
                HtFdcanDriveFault(d, HT_FAULT_TIMEOUT);
                return EmitStop(d, now_ms, frame);
            }
            if (d->feedback.mode != TargetModeByte(d->config.control_mode))
            {
                HtFdcanDriveFault(d, HT_FAULT_MODE);
                return EmitStop(d, now_ms, frame);
            }
            if (d->feedback.fault_code != HT_ERR_NONE)
            {
                d->last_motor_fault_code = d->feedback.fault_code;
                HtFdcanDriveFault(d, HT_FAULT_MOTOR_ERROR);
                return EmitStop(d, now_ms, frame);
            }
            if (d->config.control_mode == HT_CTRL_VELOCITY)
            {
                if (!HtFdcanEncodeVelocity(&d->config.protocol, vel_rad_s, true,
                                           command_ms, now_ms, frame))
                {
                    HtFdcanDriveFault(d, HT_FAULT_FEEDBACK);
                    return EmitStop(d, now_ms, frame);
                }
            }
            else
            {
                if (cmd == NULL ||
                    !isfinite(cmd->position_rad) || !isfinite(cmd->velocity_rad_s) ||
                    !isfinite(cmd->torque_ff_nm) || !isfinite(cmd->kp) || !isfinite(cmd->kd) ||
                    cmd->kp < 0.0f || cmd->kd < 0.0f ||
                    (uint32_t)(now_ms - command_ms) > d->config.protocol.command_timeout_ms)
                {
                    HtFdcanDriveFault(d, HT_FAULT_FEEDBACK);
                    return EmitStop(d, now_ms, frame);
                }
                if (cmd->kp > 0.0f &&
                    fabs((double)cmd->position_rad - d->mechanical_rad) >
                        (double)d->config.max_position_error_rad)
                {
                    HtFdcanDriveFault(d, HT_FAULT_TRACKING);
                    return EmitStop(d, now_ms, frame);
                }
                if (!HtFdcanEncodeMit(&d->config.protocol, d->config.position_zero_rad,
                                      cmd, true, command_ms, now_ms, frame))
                {
                    HtFdcanDriveFault(d, HT_FAULT_FEEDBACK);
                    return EmitStop(d, now_ms, frame);
                }
            }
            d->last_tx_ms = now_ms;
            d->have_tx = true;
            return true;

        case HT_DRIVE_FAULT:
        default:
            d->torque_feedback_valid = false;
            if (!retry_due)
            {
                return false;
            }
            if (!d->stop_cmd_sent || d->stop_query_sent)
            {
                return EmitStop(d, now_ms, frame);
            }
            return EmitQueryState(d, now_ms, frame);
    }
}

bool HtFdcanDriveStepVelocity(HtFdcanDrive_s *d, bool enable, float joint_velocity_rad_s,
                              uint32_t command_ms, uint32_t now_ms, HtFdcanFrame_s *frame)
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
    if (d->config.control_mode != HT_CTRL_VELOCITY)
    {
        HtFdcanDriveFault(d, HT_FAULT_CONFIG);
        return EmitStop(d, now_ms, frame);
    }
    return StepCommon(d, enable, joint_velocity_rad_s, NULL, command_ms, now_ms, frame);
}

bool HtFdcanDriveStepPositionHold(HtFdcanDrive_s *d, bool enable, bool hold_position,
                                  float joint_velocity_rad_s, uint32_t command_ms,
                                  uint32_t now_ms, HtFdcanFrame_s *frame)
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
    if (d->config.control_mode != HT_CTRL_VELOCITY)
    {
        HtFdcanDriveFault(d, HT_FAULT_CONFIG);
        return EmitStop(d, now_ms, frame);
    }
    if (!enable || d->state != HT_DRIVE_RUNNING ||
        (d->pos_hold_phase == HT_POS_HOLD_OFF && !hold_position))
    {
        d->pos_hold_phase = HT_POS_HOLD_OFF;
        return StepCommon(d, enable, joint_velocity_rad_s, NULL, command_ms, now_ms, frame);
    }
    if (!FeedbackFresh(d, now_ms))
    {
        HtFdcanDriveFault(d, HT_FAULT_TIMEOUT);
        return EmitStop(d, now_ms, frame);
    }
    if (d->pos_hold_phase == HT_POS_HOLD_OFF && hold_position)
    {
        d->pos_hold_phase = HT_POS_HOLD_STOP_TO_POS;
        d->pos_hold_phase_ms = now_ms;
    }
    if ((d->pos_hold_phase == HT_POS_HOLD_STOP_TO_POS ||
         d->pos_hold_phase == HT_POS_HOLD_ENTER_POS ||
         d->pos_hold_phase == HT_POS_HOLD_HOLDING) && !hold_position)
    {
        d->pos_hold_phase = HT_POS_HOLD_STOP_TO_VEL;
        d->pos_hold_phase_ms = now_ms;
    }
    if (d->pos_hold_phase != HT_POS_HOLD_HOLDING &&
        (uint32_t)(now_ms - d->pos_hold_phase_ms) > d->config.feedback_timeout_ms * 2U)
    {
        HtFdcanDriveFault(d, HT_FAULT_MODE);
        return EmitStop(d, now_ms, frame);
    }

    bool ok = false;
    switch (d->pos_hold_phase)
    {
        case HT_POS_HOLD_STOP_TO_POS:
        case HT_POS_HOLD_STOP_TO_VEL:
            ok = HtFdcanEncodeStop(&d->config.protocol, d->config.protocol.control_format, frame);
            break;

        case HT_POS_HOLD_ENTER_POS:
        case HT_POS_HOLD_HOLDING:
            ok = HtFdcanEncodePositionRaw(&d->config.protocol, d->pos_hold_target_raw,
                                          HtFdcanDriveOutputAllowed(d), command_ms, now_ms, frame);
            break;

        case HT_POS_HOLD_ENTER_VEL:
            ok = HtFdcanEncodeVelocity(&d->config.protocol, 0.0f,
                                       HtFdcanDriveOutputAllowed(d), command_ms, now_ms, frame);
            break;

        default:
            return StepCommon(d, enable, joint_velocity_rad_s, NULL, command_ms, now_ms, frame);
    }
    if (!ok)
    {
        HtFdcanDriveFault(d, HT_FAULT_TX);
        return EmitStop(d, now_ms, frame);
    }
    d->last_tx_ms = now_ms;
    d->have_tx = true;
    return true;
}

bool HtFdcanDriveStepMit(HtFdcanDrive_s *d, bool enable, const HtFdcanMitCommand_s *cmd,
                         uint32_t command_ms, uint32_t now_ms, HtFdcanFrame_s *frame)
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
    if (d->config.control_mode != HT_CTRL_MIT)
    {
        HtFdcanDriveFault(d, HT_FAULT_CONFIG);
        return EmitStop(d, now_ms, frame);
    }
    return StepCommon(d, enable, 0.0f, cmd, command_ms, now_ms, frame);
}
