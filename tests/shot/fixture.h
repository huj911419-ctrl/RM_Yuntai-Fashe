#ifndef SHOT_TEST_FIXTURE_H
#define SHOT_TEST_FIXTURE_H
#include "shot_measurement.h"
#include "shot_tracker.h"
/* Synthetic geometry and timing, NOT hardware measurements or competition rules. */
static inline ShotSpeedConfig_s SpeedFixture(void)
{
    return (ShotSpeedConfig_s){.distance_m=0.2f, .min_transit_us=1000U,
        .max_transit_us=50000U, .debounce_us=50U, .quiet_us=1000U,
        .calibration_id=1U, .clock_id=1U, .geometry_confirmed=true, .timer_confirmed=true};
}
static inline ShotTrackerConfig_s TrackerFixture(void)
{
    return (ShotTrackerConfig_s){.confirmation_timeout_us=1000000U,
        .calibration_id=1U, .clock_id=1U, .policy_confirmed=true};
}
#endif
