/** @file shot_tracker.h @brief Offline single-index / optical passage correlation. */
#ifndef SHOT_TRACKER_H
#define SHOT_TRACKER_H
#include "shot_measurement.h"
enum { SHOT_TRACK_CONFIG=1U, SHOT_TRACK_TRANSACTION=2U, SHOT_TRACK_BUSY=4U,
    SHOT_TRACK_TIMEOUT=8U, SHOT_TRACK_SENSOR=16U, SHOT_TRACK_UNEXPECTED=32U,
    SHOT_TRACK_TIME=64U, SHOT_TRACK_REARM=128U };
typedef struct
{
    uint32_t confirmation_timeout_us, calibration_id, clock_id;
    bool policy_confirmed;
} ShotTrackerConfig_s;
typedef struct
{
    uint32_t request_id, reserved_us, index_us;
    ShotSpeedResult_s passage;
    bool index_complete, passage_seen;
} ShotTransaction_s;
typedef struct
{
    ShotTrackerConfig_s config;
    ShotTransaction_s pending, last_confirmed;
    uint32_t faults, last_request_id, last_measurement_id, last_us;
    uint32_t reservations, completed_indexes, confirmed_passages, unconfirmed, unexpected;
    bool configured, needs_off, active, have_request, have_measurement, have_time;
} ShotTracker_s;
bool ShotTrackerInit(ShotTracker_s *state, const ShotTrackerConfig_s *config);
/** OFF consumes a NEW request ID, abandons any pending reservation WITHOUT a
 * refund, and clears recoverable observer faults. It does NOT authorize a motor.
 * Call only for a verified explicit operator OFF with healthy sources. */
bool ShotTrackerOff(ShotTracker_s *state, uint32_t request_id, uint32_t now_us);
/** One accepted permission grant / SINGLE index, never a continuous lease. */
bool ShotTrackerReserve(ShotTracker_s *state, uint32_t request_id, uint32_t now_us);
bool ShotTrackerIndex(ShotTracker_s *state, uint32_t request_id, uint32_t now_us);
bool ShotTrackerObserve(ShotTracker_s *state, const ShotSpeedResult_s *event, uint32_t now_us);
void ShotTrackerPoll(ShotTracker_s *state, uint32_t now_us);
#endif
