/** @file feeder_drive.h
 * @brief Feeder-side DM MIT drive adapter: maps FeederControl's normalized
 *        effort [-1,1] onto a DmMitDrive torque command and exposes disk-domain
 *        feedback. Pure logic; no CAN/HAL/RTOS and no shared bus ownership. */
#ifndef FEEDER_DRIVE_H
#define FEEDER_DRIVE_H
#include "dm_mit_drive.h"
#include "feeder_control.h"

typedef struct
{
    DmMitDrive_s motor;
    /* Angle reference session. Always nonzero. Starts at 1 and increments only
     * on an explicit re/reference (RecoverOff), matching FeederControl's
     * FEEDER_REFERENCE latch semantics. Not derived from feedback reads. */
    uint32_t reference_id;
    /* Disk-side torque ceiling (Nm). Must be <= protocol.joint_torque_limit_nm. */
    float torque_limit_nm;
    bool configured;
} FeederDrive_s;

/** Copies configuration, performs no IO. Rejects an unconfirmed protocol or
 * encoder and a torque ceiling outside (0, joint_torque_limit_nm]. On failure
 * the drive stays unconfigured and emits no frames. reference_id starts at 1. */
bool FeederDriveInit(FeederDrive_s *f, const DmMitDriveConfig_s *config,
                     float torque_limit_nm, uint32_t now_ms);
/** Frame and timestamps are copied, never retained. Delegates to DmMitDrive. */
void FeederDriveReceive(FeederDrive_s *f, const DmMitFrame_s *frame,
                        uint32_t received_ms, uint32_t now_ms);
/** Healthy, mode-confirmed, fresh-feedback motor ready to be commanded. */
bool FeederDriveAvailable(const FeederDrive_s *f, uint32_t now_ms);
/** Disk-domain continuous angle/rate/temperature snapshot for FeederControl.
 *  angle/rate already include direction and motor-to-joint ratio. */
void FeederDriveGetFeedback(const FeederDrive_s *f, FeederFeedback_s *feedback);
/** Maps joint_effort in [-1,1] to disk torque and steps the MIT state machine.
 *  The MIT command timestamp is always now_ms: feeder/physical command timeout
 *  is owned by FeederControl, never re-derived from operator receive time. */
bool FeederDriveStep(FeederDrive_s *f, bool enable, float joint_effort,
                     uint32_t now_ms, DmMitFrame_s *frame);
/** Explicit fresh re/reference after a recoverable fault. Increments
 *  reference_id on success (refuses wrap). Requires DmMitDriveRecoverOff. */
bool FeederDriveRecoverOff(FeederDrive_s *f, uint32_t now_ms);
#endif