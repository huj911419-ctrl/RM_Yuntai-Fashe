/** @file dual_runtime.h
 * @brief Portable production composition shared by STM32 and virtual hardware. */
#ifndef DUAL_RUNTIME_H
#define DUAL_RUNTIME_H
#include "dual_gimbal.h"
#include "dual_remote.h"
#include "gimbal_vision.h"
#include "dm_mit_drive.h"
#include "loop_stats.h"

/** Copies the selected frames before return. One owner for BOTH motors on CAN1.
 * emergency contains only disable frames and cancels this pair's pending TX.
 * False (including partial acceptance) requires immediate pair shutdown. */
typedef bool (*DualRuntimeSend_f)(void *context, const DmMitFrame_s frames[2], uint8_t mask, bool emergency);
typedef struct
{
    DualGimbalConfig_s control;
    DualRemoteConfig_s remote;
    GimbalVisionConfig_s vision;
    DmMitDriveConfig_s drive[2];
    float minimum_cos_pitch;
    bool installation_confirmed;
    bool output_enabled; /* Additional deployment gate; false means zero send calls. */
} DualRuntimeConfig_s;
typedef struct
{
    DualRuntimeConfig_s configuration; /* Read-only effective config for diagnosis, never an input mailbox. */
    DualGimbalStatus_s control;
    DualGimbalRequest_s remote;
    DbusInput_s dbus;
    GimbalVisionTarget_s vision;
    DmMitDriveState_e drive_state[2];
    uint32_t drive_fault[2];
    DmMitFeedback_s motor[2];
    float mechanical_rad[2];
    uint32_t feedback_count[2];
    bool motor_configured[2];
    bool motor_seen[2];
    bool mode_confirmed[2];
    bool vision_configured;
    bool vision_loss_latched;
    AttitudeOutput_s attitude;
    uint32_t attitude_reference_id;
    bool attitude_valid_for_control;
    LoopStats_s timing;
    uint32_t cycles;
    uint32_t remote_bytes;
    uint32_t vision_bytes;
    uint32_t vision_updates;
    uint32_t tx_batches;
    uint32_t tx_failures;
    uint32_t transport_history;
    uint8_t motor_on_mask;
    uint8_t motor_running_mask;
    bool configuration_valid;
    bool output_gate;
    bool motors_confirmed_off; /* Both fresh healthy OFF feedback; calibration only. */
} DualRuntimeStatus_s;
typedef struct
{
    DualRuntimeConfig_s config;
    DualGimbal_s control;
    DualRemote_s remote;
    GimbalVision_s vision;
    DmMitDrive_s drive[2];
    DualGimbalFeedback_s feedback;
    DualRuntimeStatus_s status;
    DualRuntimeSend_f send;
    void *context;
    bool input_attitude_valid;
    bool transport_stop_pending;
    bool tuning_needs_off;
    uint32_t tuning_off_sequence;
    uint32_t tuning_applied_ms;
} DualRuntime_s;

/** Init copies all config, never sends. No simulation parameters live here.
 * An uncommissioned profile still produces diagnostic snapshots when stepped. */
bool DualRuntimeInit(DualRuntime_s *runtime, const DualRuntimeConfig_s *config,
                      DualRuntimeSend_f send, void *context, uint32_t now_ms);
/** All Receive/Set/Step calls belong to ONE task. IRQs must enqueue timestamped
 * bytes/frames first; these functions do not synchronize concurrent callers. */
void DualRuntimeRemoteByte(DualRuntime_s *runtime, uint8_t byte, uint32_t received_ms);
void DualRuntimeVisionByte(DualRuntime_s *runtime, uint8_t byte, uint32_t received_ms);
void DualRuntimeCan(DualRuntime_s *runtime, const DmMitFrame_s *frame, uint32_t received_ms, uint32_t now_ms);
void DualRuntimeAttitude(DualRuntime_s *runtime, const AttitudeOutput_s *attitude,
                         uint32_t reference_id, bool valid_for_control);
void DualRuntimeTransportFault(DualRuntime_s *runtime, uint32_t reason);
void DualRuntimeStep(DualRuntime_s *runtime, uint32_t now_ms);
/** OFF-only explicit visual contract/reference-session change. It does not
 * reset the IMU or encoder reference, or clear controller/drive faults. */
bool DualRuntimeVisionSession(DualRuntime_s *runtime, const GimbalVisionConfig_s *config, uint32_t now_ms);
/** RAM gain update only. Six values: Yaw/Pitch angle P, rate P, rate I.
 * Numeric software cap 10000 is not an approved physical tuning range.
 * Does not change hardware flags, limits, faults, output gate or driver state. */
bool DualRuntimeGainsValid(const float gains[6]);
bool DualRuntimeTuningStopped(const DualRuntimeStatus_s *status, uint32_t now_ms);
bool DualRuntimeApplyGains(DualRuntime_s *runtime, const float gains[6], uint32_t now_ms);
#endif
