/** @file dual_runtime.h
 * @brief Portable production composition shared by STM32 and virtual hardware. */
#ifndef DUAL_RUNTIME_H
#define DUAL_RUNTIME_H
#include "dual_gimbal.h"
#include "dual_remote.h"
#include "host_track.h"
#include "dm_mit_drive.h"
#include "ht_fdcan_drive.h"
#include "loop_stats.h"

/** Copies the selected frames before return. One owner for BOTH motors on CAN1.
 * emergency contains only disable frames and cancels this pair's pending TX.
 * False (including partial acceptance) requires immediate pair shutdown. */
typedef bool (*DualRuntimeSend_f)(void *context, const DmMitFrame_s frames[2], uint8_t mask, bool emergency);
/** Optional HighTorque S2 CAN-FD sender for Yaw C2 (0x1C) mode. */
typedef bool (*DualRuntimeSendHt_f)(void *context, const HtFdcanFrame_s *frame, bool emergency);
typedef struct
{
    DualGimbalConfig_s control;
    DualRemoteConfig_s remote;
    DmMitDriveConfig_s drive[2];
    HtFdcanDriveConfig_s yaw_ht_drive;
    DualRuntimeSendHt_f send_ht;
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
    GimbalVisionTarget_s host_target;
    DmMitDriveState_e drive_state[2];
    uint32_t drive_fault[2];
    DmMitFeedback_s motor[2];
    float mechanical_rad[2];
    uint32_t feedback_count[2];
    bool motor_configured[2];
    bool motor_seen[2];
    bool mode_confirmed[2];
    HtFdcanDriveState_e yaw_ht_state;
    uint32_t yaw_ht_fault;
    HtFdcanFeedback_s yaw_ht_motor;
    bool yaw_ht_configured;
    bool yaw_ht_seen;
    bool yaw_ht_model_confirmed;
    bool yaw_ht_torque_valid;
    bool host_track_session; /* Opened at centered OFF for the current attitude reference. */
    AttitudeOutput_s attitude;
    uint32_t attitude_reference_id;
    bool attitude_valid_for_control;
    LoopStats_s timing;
    uint32_t cycles;
    uint32_t remote_bytes;
    uint32_t host_track_bytes;
    uint32_t host_track_updates;
    uint32_t tx_batches;
    uint32_t tx_failures;
    uint32_t transport_history;
    uint8_t motor_on_mask;
    uint8_t motor_running_mask;
    bool configuration_valid;
    bool output_gate;
    bool motors_confirmed_off; /* Fresh healthy OFF feedback for every installed axis; calibration only. */
} DualRuntimeStatus_s;
typedef struct
{
    DualRuntimeConfig_s config;
    DualGimbal_s control;
    DualRemote_s remote;
    HostTrackParser_s host_parser;
    uint32_t host_earliest_ms; /* First permitted IRQ timestamp in the current session. */
    uint32_t host_frame_start_ms;
    DmMitDrive_s drive[2];
    HtFdcanDrive_s yaw_ht;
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
void DualRuntimeHostTrackByte(DualRuntime_s *runtime, uint8_t byte, uint32_t received_ms);
void DualRuntimeCan(DualRuntime_s *runtime, const DmMitFrame_s *frame, uint32_t received_ms, uint32_t now_ms);
void DualRuntimeHtCan(DualRuntime_s *runtime, const HtFdcanFrame_s *frame, uint32_t received_ms, uint32_t now_ms);
void DualRuntimeAttitude(DualRuntime_s *runtime, const AttitudeOutput_s *attitude,
                         uint32_t reference_id, bool valid_for_control);
void DualRuntimeHostTrackFault(DualRuntime_s *runtime, uint32_t reason);
void DualRuntimeTransportFault(DualRuntime_s *runtime, uint32_t reason);
void DualRuntimeStep(DualRuntime_s *runtime, uint32_t now_ms);
/** RAM gain update only. Yaw/Pitch LQR k_position, k_velocity, k_integral (SI).
 * Numeric software cap 10000 is not an approved physical tuning range.
 * Does not change hardware flags, limits, faults, output gate or driver state. */
bool DualRuntimeGainsValid(const float gains[6]);
bool DualRuntimeTuningStopped(const DualRuntimeStatus_s *status, uint32_t now_ms);
bool DualRuntimeApplyGains(DualRuntime_s *runtime, const float gains[6], uint32_t now_ms);
#endif
