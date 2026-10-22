/** @file feeder_control.h @brief Offline indexer core, prepared for a future M3508 adapter. */
#ifndef FEEDER_CONTROL_H
#define FEEDER_CONTROL_H
#include <stdbool.h>
#include <stdint.h>
typedef enum { FEEDER_OFF, FEEDER_SINGLE, FEEDER_CONTINUOUS } FeederMode_e;
typedef enum { FEEDER_DISABLED, FEEDER_READY, FEEDER_ADVANCE, FEEDER_REVERSE, FEEDER_SETTLE, FEEDER_FAULT } FeederState_e;
enum { FEEDER_CONFIG=1U, FEEDER_INPUT=2U, FEEDER_FEEDBACK=4U, FEEDER_TIMING=8U,
       FEEDER_NUMERIC=16U, FEEDER_HOT=32U, FEEDER_JAM=64U, FEEDER_REFERENCE=128U, FEEDER_MOVE_TIMEOUT=256U };
typedef struct
{
    /* DISK coordinates, never motor rotor radians. Effort is normalized [-1,1],
     * NOT Nm, amperes or C620 raw units. Adapter must validate that conversion. */
    double index_rad;
    float angle_kp_s, rate_kp, rate_ki, integral_limit, effort_limit;
    float max_rate_rad_s, acceleration_rad_s2;
    float position_tolerance_rad, rate_tolerance_rad_s;
    float jam_rate_rad_s, jam_effort, reverse_rate_rad_s, max_temperature_c;
    uint32_t max_step_ms, feedback_timeout_ms, command_timeout_ms;
    uint32_t settle_ms, jam_ms, reverse_ms, move_timeout_ms;
    uint8_t max_retries;
    bool kinematics_confirmed, effort_mapping_confirmed;
} FeederConfig_s;
typedef struct
{
    double angle_rad; /* continuous, calibrated disk angle */
    float rate_rad_s, temperature_c;
    uint32_t received_ms, reference_id;
    bool valid;
} FeederFeedback_s;
typedef struct
{
    FeederMode_e mode;
    uint32_t id, received_ms; /* monotonic transaction ID; duplicates renew lease only */
    bool authorized;         /* independent fresh fire permission, NEVER just wheel ready */
} FeederRequest_s;
typedef struct
{
    FeederState_e state;
    uint32_t fault, completed_indexes, rejected_requests;
    double target_rad;
    float rate_target_rad_s, effort, integral;
    uint8_t retries;
    bool enabled, saturated, needs_off;
} FeederStatus_s;
typedef struct
{
    FeederConfig_s config;
    FeederStatus_s status;
    uint32_t last_ms, last_id, reference_id, stage_ms, move_ms, jam_since_ms;
    FeederMode_e active_mode, last_mode;
    bool configured, have_step, have_id, jam_pending;
} FeederControl_s;
/** Copies configuration, sends nothing. Zero/default config is invalid.
 * Single owner. No HAL, CAN, motor registry or assumed M3508 calibration. */
bool FeederControlInit(FeederControl_s *f, const FeederConfig_s *config);
/** OFF must be a NEW transaction with healthy feedback to clear runtime faults.
 * Repeated SINGLE IDs cannot feed again; continuous mode requires a fresh lease.
 * Missing permission always stops and latches. Restore alone never restarts.
 * Completed indexes are mechanical motion counts, NOT confirmed shots. */
void FeederControlStep(FeederControl_s *f, const FeederRequest_s *request,
                       const FeederFeedback_s *feedback, uint32_t now_ms);
#endif
