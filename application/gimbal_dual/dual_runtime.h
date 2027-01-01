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
    bool full_pitch_sweep_mode; /* Use Pitch encoder continuously and bridge Yaw across +/-90 deg. */
    bool yaw_use_encoder_feedback; /* Lock Yaw loop to motor encoder to eliminate 6-axis IMU drift. */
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
    bool yaw_external_owner;
    bool yaw_handover_priming;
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
#if defined(BENCH_ENABLE_YAW_POS_LOCK_TEST) && BENCH_ENABLE_YAW_POS_LOCK_TEST
    uint8_t yaw_pos_hold_phase;
    int32_t yaw_pos_hold_target_raw;
#endif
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
    uint32_t drive_fault_ms[GIMBAL_AXES];
    bool yaw_external_owner;
    bool yaw_handover_priming;
    uint32_t yaw_handover_start_ms;
    bool yaw_sweep_seeded;
    bool yaw_sweep_imu_active;
    double yaw_sweep_angle_rad;
    float yaw_sweep_prev_imu_rad;
    float yaw_sweep_prev_mech_rad;
    double pitch_sweep_offset_rad;
    bool pitch_sweep_offset_seeded;
    DualGimbalTrackTarget_s vision_world_target;
    bool vision_world_mode;
#if defined(BENCH_ENABLE_YAW_POS_LOCK_TEST) && BENCH_ENABLE_YAW_POS_LOCK_TEST
    bool yaw_pos_lock_request;
#endif
} DualRuntime_s;

/** Init copies all config, never sends. No simulation parameters live here.
 * An uncommissioned profile still produces diagnostic snapshots when stepped. */
bool DualRuntimeInit(DualRuntime_s *runtime, const DualRuntimeConfig_s *config,
                      DualRuntimeSend_f send, void *context, uint32_t now_ms);
/** All Receive/Set/Step calls belong to ONE task. IRQs must enqueue timestamped
 * bytes/frames first; these functions do not synchronize concurrent callers. */
void DualRuntimeRemoteByte(DualRuntime_s *runtime, uint8_t byte, uint32_t received_ms);
void DualRuntimeRemoteInput(DualRuntime_s *runtime, const DbusInput_s *input);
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
/** Explicit clear to re-enable one-shot auto-arm after a latched fault when stopped. */
bool DualRuntimeClearAutoArmFault(DualRuntime_s *runtime, uint32_t now_ms);
/** Mark Yaw as externally owned (e.g. slave board on CAN2 before handover).
 * When transitioning true -> false, enters seamless handover priming without
 * resetting Pitch or waiting the cold 500 ms power-up delay. */
void DualRuntimeSetYawExternalOwner(DualRuntime_s *runtime, bool external_owner, uint32_t now_ms);
/** Set hold-on-loss vision tracking target for MANUAL mode. */
void DualRuntimeSetVisionTrack(DualRuntime_s *runtime, const DualGimbalTrackTarget_s *target);
/** Set IMU world-frame vision target; mapped to controller frame inside DualRuntimeStep
 *  after MotorFeedback() and ApplyFullPitchSweepFeedback(). */
void DualRuntimeSetWorldVisionTrack(DualRuntime_s *runtime, const DualGimbalTrackTarget_s *world_target);
/** Configure a non-faulting software travel limit around a boot mechanical Yaw center. */
void DualRuntimeSetYawSoftSpan(DualRuntime_s *runtime, bool enable,
                               double center_mech_rad, double half_span_rad);
/** True only when IMU/control and every owned gimbal axis (Yaw + Pitch) are
 *  fault-free, actively running, and have fresh motor feedback. */
bool DualRuntimeAxesHealthy(const DualRuntimeStatus_s *status, uint32_t now_ms);
#if defined(BENCH_ENABLE_YAW_POS_LOCK_TEST) && BENCH_ENABLE_YAW_POS_LOCK_TEST
/** Firmware 2 test API: request HTDW-5036 internal 3 kHz 0x1D position hold. */
void DualRuntimeSetYawPosLock(DualRuntime_s *runtime, bool enable);
#endif
#endif
