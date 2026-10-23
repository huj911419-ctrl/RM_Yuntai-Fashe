/** @file friction_recorder.h @brief Bounded motor-task snapshots, not CAN IRQ sampling. */
#ifndef FRICTION_RECORDER_H
#define FRICTION_RECORDER_H
#include <stdbool.h>
#include <stdint.h>
#define FRICTION_RECORD_CAPACITY 256U
#define FRICTION_RECORD_POST 64U
enum { FR_RECORD_VALID=1U, FR_RECORD_FINITE=2U, FR_RECORD_RX_CHANGED=4U, FR_RECORD_SAT=8U };
typedef struct
{
    float target_rpm, reference_rpm, measured_rpm, output_raw, p_raw, i_raw, d_raw;
    uint32_t feedback_ms;
    int16_t current_raw;
    uint8_t temperature_c, flags;
    uint32_t rx_count, rejected_count; /* Callback totals modulo 2^32, NOT bus loss counters. */
    int16_t raw_rpm, raw_current; /* Latest unfiltered wire values in physical direction. */
    uint16_t encoder;
    int8_t direction;
} FrictionRecordWheel_s;
typedef struct
{
    uint32_t sequence, time_ms, sample_id, revision, command_generation;
    uint32_t command_age_ms, step_ms, fault, active_fault, source_epoch;
    uint8_t requested, enabled, online, ready, phase, source, rearm;
    FrictionRecordWheel_s wheel[3];
} FrictionRecordSample_s;
typedef struct
{
    uint32_t first, next, overwritten, trigger_sequence, trigger_fault;
    uint16_t count, post_remaining;
    bool available, armed, triggered, frozen, manual, pending;
} FrictionRecordInfo_s;
typedef struct
{
    FrictionRecordSample_s samples[FRICTION_RECORD_CAPACITY];
    FrictionRecordInfo_s info;
    uint32_t last_ms, last_rx_ms[3], previous_fault;
    bool have_sample, have_rx[3];
} FrictionRecorder_s;
/** Single task owner, caller synchronizes readers; no heap, IO or PID mutation. */
void FrictionRecorderInit(FrictionRecorder_s *recorder);
/** At most one snapshot per ms, except an immediate fault edge. armed must only
 * be set after healthy startup. RX_CHANGED means a different ms timestamp,
 * NOT a count of received frames (multiple CAN frames can share that ms).
 * rx_count deltas count accepted callbacks; only the latest raw values survive
 * between task snapshots. This is not a full-rate raw frame recorder. */
void FrictionRecorderPush(FrictionRecorder_s *recorder, const FrictionRecordSample_s *sample, uint32_t trigger_fault);
void FrictionRecorderFreeze(FrictionRecorder_s *recorder);
bool FrictionRecorderRead(const FrictionRecorder_s *recorder, uint32_t sequence, FrictionRecordSample_s *sample);
#endif
