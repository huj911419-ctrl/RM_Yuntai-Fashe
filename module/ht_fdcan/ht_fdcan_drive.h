/** @file ht_fdcan_drive.h
 * @brief Nonblocking, single-owner state machine for HighTorque S2.
 *
 * Fixed control mode selected at init (never switched at runtime):
 *   - HT_CTRL_VELOCITY (recommended C2 primary): 0x1C velocity cascade
 *   - HT_CTRL_MIT (research C1): 0x21 impedance with SI radian gains
 *
 * Encodes 2026-12-23 DM-MC02 bench findings:
 *   - >=500 ms nonblocking power-up wait before first CAN frame
 *   - TINT16 model identity verification (e.g. "5036_02")
 *   - STOP (0x01/0x0B) followed by explicit post-stop QUERY_STATE (0x00/0x0B)
 *   - P0 comm_timeout_confirmed + global_torque_limit_confirmed gates
 *   - Bounded mode=0x06 (HT_MODE_CALIB_CUR_ZERO) startup transition ONLY inside STARTING
 *   - 1-frame status latency on STOP (0x01) clearing latched mode=0x04 / fault=0x15:
 *     HT_DRIVE_FAULT preserves STOP -> QUERY_STATE alternation across lagged fault replies
 *   - 4-state torque feedback validity (initial STOP reading marked invalid; no fixed -350 mNm)
 *   - Software tracking-window check when kp > 0 in MIT mode
 */
#ifndef HT_FDCAN_DRIVE_H
#define HT_FDCAN_DRIVE_H

#include "ht_fdcan.h"

typedef enum
{
    HT_CTRL_VELOCITY = 1, /* Recommended C2 primary: 0x1C velocity mode. */
    HT_CTRL_MIT      = 2  /* Research C1: 0x21 impedance mode. */
} HtFdcanControlMode_e;

typedef enum
{
    HT_DRIVE_UNCONFIGURED = 0,
    HT_DRIVE_POWER_WAIT,
    HT_DRIVE_CHECK_MODEL,
    HT_DRIVE_STOPPING,
    HT_DRIVE_READY,
    HT_DRIVE_STARTING,
    HT_DRIVE_RUNNING,
    HT_DRIVE_FAULT
} HtFdcanDriveState_e;

enum
{
    HT_FAULT_CONFIG        = 1U << 0,
    HT_FAULT_MODEL         = 1U << 1,
    HT_FAULT_TIMEOUT       = 1U << 2,
    HT_FAULT_MOTOR_ERROR   = 1U << 3,
    HT_FAULT_MODE          = 1U << 4,
    HT_FAULT_FEEDBACK      = 1U << 5,
    HT_FAULT_TX            = 1U << 6,
    HT_FAULT_POSITION      = 1U << 7,
    HT_FAULT_TRACKING      = 1U << 8,
    HT_FAULT_OUTPUT_LOCKED = 1U << 9
};

typedef struct
{
    HtFdcanControlMode_e control_mode;
    HtFdcanConfig_s protocol;
    uint32_t power_up_delay_ms;       /* 500..5000 ms nonblocking delay after rail-up. */
    uint32_t feedback_timeout_ms;     /* 4..1000 ms. */
    uint32_t setup_timeout_ms;        /* 100..10000 ms. */
    uint32_t retry_ms;                /* 2..feedback_timeout_ms / 2. */
    float stop_velocity_limit_rad_s;  /* >0, <= run_velocity_limit_rad_s. */
    float stop_torque_limit_nm;       /* >0, <= run_torque_limit_nm (accommodates boot STOP offset). */
    float run_velocity_limit_rad_s;   /* >0, >= protocol.velocity_limit_rad_s. */
    float run_torque_limit_nm;        /* >0. */
    float max_position_error_rad;     /* >0; tracking-window guard when kp > 0 in MIT mode. */
    float position_zero_rad;          /* Output-shaft zero offset in motor rad. */
    bool encoder_confirmed;           /* Required for closed-loop output permission. */
} HtFdcanDriveConfig_s;

typedef enum
{
    HT_POS_HOLD_OFF          = 0U,
    HT_POS_HOLD_STOP_TO_POS  = 1U,
    HT_POS_HOLD_ENTER_POS    = 2U,
    HT_POS_HOLD_HOLDING      = 3U,
    HT_POS_HOLD_STOP_TO_VEL  = 4U,
    HT_POS_HOLD_ENTER_VEL    = 5U
} HtFdcanPosHoldPhase_e;

typedef struct
{
    HtFdcanDriveConfig_s config;
    HtFdcanFeedback_s feedback;
    double mechanical_rad;
    float mechanical_velocity_rad_s;
    uint32_t feedback_count;
    uint32_t fault;
    uint8_t last_motor_fault_code;
    uint32_t stage_ms;
    uint32_t last_tx_ms;
    uint32_t stop_query_ms;
    HtFdcanDriveState_e state;
    bool configured;
    bool model_confirmed;
    bool have_feedback;
    bool have_tx;
    bool stop_cmd_sent;
    bool stop_query_sent;
    bool torque_feedback_valid; /* True ONLY in RUNNING with mode==target and fault==0. */
    int16_t prev_pos_raw_i16;
    int64_t unwrapped_pos_raw_i16;
    bool have_unwrap_i16;
    HtFdcanPosHoldPhase_e pos_hold_phase;
    int32_t pos_hold_target_raw;
    double pos_hold_start_mech_rad;
    uint32_t pos_hold_phase_ms;
} HtFdcanDrive_s;

/** Validates config (requires HT_FORMAT_TINT32 and explicit control_mode)
 * and enters nonblocking HT_DRIVE_POWER_WAIT; performs no IO. */
bool HtFdcanDriveInit(HtFdcanDrive_s *drive, const HtFdcanDriveConfig_s *config,
                      uint32_t now_ms);

/** True iff config is valid and mode-specific protocol, encoder, global torque
 * limit, and motor comm timeout gates are all confirmed. */
bool HtFdcanDriveOutputAllowed(const HtFdcanDrive_s *drive);

/** True iff reported torque comes from healthy steady RUNNING feedback
 * (false on initial boot STOP, mode=0x06 transitions, faults, or stale feedback). */
bool HtFdcanDriveTorqueValid(const HtFdcanDrive_s *drive, uint32_t now_ms);

/** Task-owner receive handler; copies frame values and validates freshness/continuity. */
void HtFdcanDriveReceive(HtFdcanDrive_s *drive, const HtFdcanFrame_s *frame,
                         uint32_t received_ms, uint32_t now_ms);

/** C2 primary step API (requires control_mode == HT_CTRL_VELOCITY).
 * Calling on a drive configured for HT_CTRL_MIT latches HT_FAULT_CONFIG and emits STOP.
 */
bool HtFdcanDriveStepVelocity(HtFdcanDrive_s *drive, bool enable, float joint_velocity_rad_s,
                              uint32_t command_ms, uint32_t now_ms, HtFdcanFrame_s *frame);

/** Optional Firmware 2 step API: safely switches C2 0x1C <-> STOP <-> internal 0x1D
 * position hold with 0.25 rad / 2.0 rad/s runaway guard. */
bool HtFdcanDriveStepPositionHold(HtFdcanDrive_s *drive, bool enable, bool hold_position,
                                  float joint_velocity_rad_s, uint32_t command_ms,
                                  uint32_t now_ms, HtFdcanFrame_s *frame);

/** C1 research step API (requires control_mode == HT_CTRL_MIT).
 * Calling on a drive configured for HT_CTRL_VELOCITY latches HT_FAULT_CONFIG and emits STOP.
 */
bool HtFdcanDriveStepMit(HtFdcanDrive_s *drive, bool enable, const HtFdcanMitCommand_s *cmd,
                         uint32_t command_ms, uint32_t now_ms, HtFdcanFrame_s *frame);

/** True iff model confirmed, fault-free, in READY..RUNNING, with fresh feedback. */
bool HtFdcanDriveAvailable(const HtFdcanDrive_s *drive, uint32_t now_ms);

/** Latches fault bits and moves drive into HT_DRIVE_FAULT. */
void HtFdcanDriveFault(HtFdcanDrive_s *drive, uint32_t fault);

/** Clears recoverable faults only under explicit OFF with fresh healthy stopped feedback.
 * HT_FAULT_CONFIG, HT_FAULT_MODEL, and HT_FAULT_POSITION require explicit reinitialization.
 */
bool HtFdcanDriveRecoverOff(HtFdcanDrive_s *drive, uint32_t now_ms);

/** Bypasses retry pacing to prepare an immediate TINT32 STOP frame for a configured drive. */
bool HtFdcanDriveEmergencyStop(const HtFdcanDrive_s *drive, HtFdcanFrame_s *frame);

#endif /* HT_FDCAN_DRIVE_H */
