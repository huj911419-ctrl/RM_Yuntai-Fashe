#include "feeder_drive.h"
#include <math.h>
#include <string.h>

bool FeederDriveInit(FeederDrive_s *f, const DmMitDriveConfig_s *config,
                     float torque_limit_nm, uint32_t now_ms)
{
    if (f == NULL)
    {
        return false;
    }
    memset(f, 0, sizeof(*f));
    if (config == NULL || !DmMitDriveInit(&f->motor, config, now_ms))
    {
        return false;
    }
    if (!isfinite(torque_limit_nm) || torque_limit_nm <= 0.0f ||
        torque_limit_nm > config->protocol.joint_torque_limit_nm)
    {
        DmMitDriveFault(&f->motor, DM_DRIVE_CONFIG);
        return false;
    }
    f->torque_limit_nm = torque_limit_nm;
    f->reference_id = 1U; /* Nonzero angle reference session. */
    f->configured = true;
    return true;
}

void FeederDriveReceive(FeederDrive_s *f, const DmMitFrame_s *frame,
                        uint32_t received_ms, uint32_t now_ms)
{
    if (f == NULL || !f->configured)
    {
        return;
    }
    DmMitDriveReceive(&f->motor, frame, received_ms, now_ms);
}

bool FeederDriveAvailable(const FeederDrive_s *f, uint32_t now_ms)
{
    return f != NULL && f->configured && DmMitDriveAvailable(&f->motor, now_ms);
}

void FeederDriveGetFeedback(const FeederDrive_s *f, FeederFeedback_s *feedback)
{
    if (feedback == NULL)
    {
        return;
    }
    *feedback = (FeederFeedback_s){0};
    if (f == NULL || !f->configured)
    {
        return;
    }
    const DmMitDrive_s *m = &f->motor;
    feedback->angle_rad = m->mechanical_rad;
    feedback->rate_rad_s = m->feedback.motor_velocity_rad_s *
        (float)m->config.protocol.direction / m->config.protocol.motor_rad_per_joint_rad;
    feedback->temperature_c = fmaxf(m->feedback.mos_temperature_c,
                                    m->feedback.rotor_temperature_c);
    feedback->received_ms = m->feedback.received_ms;
    feedback->reference_id = f->reference_id;
    feedback->valid = m->have_feedback;
}

bool FeederDriveStep(FeederDrive_s *f, bool enable, float joint_effort,
                     uint32_t now_ms, DmMitFrame_s *frame)
{
    if (frame == NULL)
    {
        return false;
    }
    memset(frame, 0, sizeof(*frame));
    if (f == NULL || !f->configured)
    {
        return false;
    }
    if (!isfinite(joint_effort) || joint_effort < -1.0f || joint_effort > 1.0f)
    {
        DmMitDriveFault(&f->motor, DM_DRIVE_FEEDBACK);
    }
    float torque = fminf(f->torque_limit_nm, fmaxf(-f->torque_limit_nm,
                                                   joint_effort * f->torque_limit_nm));
    /* MIT command freshness is now_ms itself; feeder/physical command timeout
     * is enforced by FeederControl, never re-derived from operator time. */
    return DmMitDriveStep(&f->motor, enable, torque, now_ms, now_ms, frame);
}

bool FeederDriveRecoverOff(FeederDrive_s *f, uint32_t now_ms)
{
    if (f == NULL || !f->configured || !DmMitDriveRecoverOff(&f->motor, now_ms))
    {
        return false;
    }
    if (f->reference_id == UINT32_MAX)
    {
        DmMitDriveFault(&f->motor, DM_DRIVE_POSITION);
        return false;
    }
    ++f->reference_id;
    return true;
}