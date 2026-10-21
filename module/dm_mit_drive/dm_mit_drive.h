/** @file dm_mit_drive.h
 * @brief Nonblocking, instance-owned MIT mode/enable/feedback state machine. */
#ifndef DM_MIT_DRIVE_H
#define DM_MIT_DRIVE_H
#include "dm_mit.h"

typedef enum
{
    DM_MIT_UNCONFIGURED, DM_MIT_STOPPING, DM_MIT_CHECK_MODE,
    DM_MIT_READY, DM_MIT_PRIMED, DM_MIT_STARTING, DM_MIT_RUNNING, DM_MIT_FAULT
} DmMitDriveState_e;
enum
{
    DM_DRIVE_CONFIG = 1U, DM_DRIVE_MODE = 2U, DM_DRIVE_TIMEOUT = 4U,
    DM_DRIVE_FEEDBACK = 8U, DM_DRIVE_TX = 16U, DM_DRIVE_POSITION = 32U
};
typedef struct
{
    DmMitConfig_s protocol;
    uint32_t feedback_timeout_ms; /* 2..1000 ms, same RX/control clock. */
    uint32_t setup_timeout_ms;    /* 100..10000 ms, no blocking sleeps. */
    uint32_t retry_ms;            /* 2..feedback_timeout/2. */
    float temperature_limit_c;
    float position_zero_motor_rad;
    float position_wrap_rad;     /* 0=linear; otherwise measured protocol wrap period. */
    bool encoder_confirmed;
} DmMitDriveConfig_s;
typedef struct
{
    DmMitDriveConfig_s config;
    DmMitFeedback_s feedback;
    double continuous_motor_rad;
    float mechanical_rad;
    uint32_t feedback_count;
    uint32_t fault;
    uint32_t stage_ms;
    uint32_t last_tx_ms;
    DmMitDriveState_e state;
    bool configured;
    bool have_feedback;
    bool have_tx;
    bool mode_confirmed;
} DmMitDrive_s;

/** All numeric/motor values explicit; no ID discovery, mode writes, zeroing,
 * flash saves or automatic motor fault clearing. Init performs no IO. */
bool DmMitDriveInit(DmMitDrive_s *drive, const DmMitDriveConfig_s *config, uint32_t now_ms);
/** Task owner; frame and timestamps copied, never retained. */
void DmMitDriveReceive(DmMitDrive_s *drive, const DmMitFrame_s *frame,
                       uint32_t received_ms, uint32_t now_ms);
/** Produces at most one frame per cycle; caller owns shared-bus submission.
 * True means frame prepared, not transmitted. Tx failure MUST call Fault. */
bool DmMitDriveStep(DmMitDrive_s *drive, bool enable, float joint_torque_nm,
                    uint32_t command_ms, uint32_t now_ms, DmMitFrame_s *frame);
bool DmMitDriveAvailable(const DmMitDrive_s *drive, uint32_t now_ms);
void DmMitDriveFault(DmMitDrive_s *drive, uint32_t fault);
/** Only under explicit fresh centered OFF. Requires healthy OFF feedback;
 * config/mode/encoder-reference faults need explicit reinitialization. */
bool DmMitDriveRecoverOff(DmMitDrive_s *drive, uint32_t now_ms);
/** Emergency disable only for validated IDs, bypasses retry scheduling. */
bool DmMitDriveDisable(const DmMitDrive_s *drive, DmMitFrame_s *frame);
#endif
