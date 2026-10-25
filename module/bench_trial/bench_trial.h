/** @file bench_trial.h @brief Offline bounded RPM trials. No IO or hardware authorization. */
#ifndef BENCH_TRIAL_H
#define BENCH_TRIAL_H
#include <stdbool.h>
#include <stdint.h>
#define BENCH_TRIAL_STAGES 16U
typedef enum { TRIAL_IDLE, TRIAL_RUNNING, TRIAL_DONE, TRIAL_FAULT } BenchTrialState_e;
enum { TRIAL_CONFIG=1U, TRIAL_LEASE=2U, TRIAL_FEEDBACK=4U, TRIAL_HOT=8U,
       TRIAL_CONTROLLER=16U, TRIAL_TIMING=32U, TRIAL_ABORT=64U, TRIAL_TRANSACTION=128U };
typedef struct
{
    float max_abs_rpm, max_temperature_c;
    uint32_t max_duration_ms, max_step_ms, feedback_timeout_ms, lease_timeout_ms;
    uint8_t required_mask;
    bool policy_confirmed; /* Test policy only; NOT motor calibration or permission. */
} BenchTrialConfig_s;
typedef struct { float rpm[3]; uint32_t duration_ms; uint8_t mask; } BenchTrialStage_s;
typedef struct
{
    float rpm[3], temperature_c[3];
    uint32_t feedback_ms[3], lease_ms, request_id, controller_fault;
    uint8_t valid_mask, enabled_mask;
    bool lease_valid, requested, abort;
} BenchTrialInput_s;
typedef struct
{
    BenchTrialState_e state;
    uint32_t fault, elapsed_ms, stage_elapsed_ms;
    float rpm[3];
    uint8_t mask, stage;
    bool needs_off;
} BenchTrialStatus_s;
typedef struct
{
    BenchTrialConfig_s config;
    BenchTrialStage_s stages[BENCH_TRIAL_STAGES];
    BenchTrialStatus_s status;
    uint32_t total_ms, started_ms, stage_ms, last_ms, last_id;
    uint8_t count;
    bool configured, have_time, have_id, last_requested;
} BenchTrial_s;
/** Copies a fixed plan. All-zero/unconfirmed configuration fails closed.
 * Single owner; caller must apply returned mask=0 on EVERY fault/abort/done.
 * No automatic restart: a new healthy explicit OFF while the controller reports
 * disabled, then a new ON transaction are required. Init is not a runtime reset. */
bool BenchTrialInit(BenchTrial_s *trial, const BenchTrialConfig_s *config,
                    const BenchTrialStage_s *stages, unsigned count);
void BenchTrialStep(BenchTrial_s *trial, const BenchTrialInput_s *input, uint32_t now_ms);
#endif
