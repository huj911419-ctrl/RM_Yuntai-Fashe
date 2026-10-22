/** @file control_recorder.h
 * @brief Bounded single-owner SI telemetry ring; caller synchronizes readers. */
#ifndef CONTROL_RECORDER_H
#define CONTROL_RECORDER_H
#include <stdbool.h>
#include <stdint.h>
#define CONTROL_RECORD_CAPACITY 256U
#define CONTROL_RECORD_PERIOD_MS 10U
#define CONTROL_RECORD_POST_SAMPLES 16U
#define CONTROL_RECORD_VALID 1U
#define CONTROL_RECORD_FINITE 2U

typedef struct
{
    float target_rad, measured_rad, reference_rate_rad_s, measured_rate_rad_s;
    float torque_nm, integral_nm;
    bool saturated;
} ControlRecordAxis_s;
typedef struct
{
    uint32_t sequence, time_ms, reference_id, fault, flags;
    uint8_t mode, enabled_mask, running_mask;
    ControlRecordAxis_s axis[2];
} ControlRecordSample_s;
typedef struct
{
    uint32_t first, next, overwritten, trigger_sequence, trigger_fault;
    uint16_t count, post_remaining;
    bool triggered, frozen, trigger_ready; /* task may withhold trigger during boot */
} ControlRecordInfo_s;
typedef struct
{
    ControlRecordSample_s samples[CONTROL_RECORD_CAPACITY];
    ControlRecordInfo_s info;
    uint32_t last_ms, previous_fault;
    bool have_sample;
} ControlRecorder_s;
/** No IO, heap or actuator access. First nonzero new trigger fault captures the
 * triggering sample even between decimated samples, then 16 samples and freezes.
 * Sequence starts at 1; overflow freezes instead of aliasing an earlier record.
 * Only owner-side Init (normally boot) resets; no USB reset/rearm command. */
void ControlRecorderInit(ControlRecorder_s *recorder);
void ControlRecorderPush(ControlRecorder_s *recorder, const ControlRecordSample_s *sample, uint32_t trigger_fault);
bool ControlRecorderRead(const ControlRecorder_s *recorder, uint32_t sequence, ControlRecordSample_s *out);
#endif
