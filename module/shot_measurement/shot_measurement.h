/** @file shot_measurement.h @brief Portable two-gate timing; no timer or GPIO ownership. */
#ifndef SHOT_MEASUREMENT_H
#define SHOT_MEASUREMENT_H
#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    SHOT_SPEED_VALID = 0, SHOT_SPEED_ORPHAN, SHOT_SPEED_OVERLAP,
    SHOT_SPEED_TIMEOUT, SHOT_SPEED_RANGE, SHOT_SPEED_TIME,
    SHOT_SPEED_INPUT_LOSS, SHOT_SPEED_CONFIG
} ShotSpeedReason_e;
typedef struct
{
    float distance_m; /* Measured distance between detection planes, metres. */
    uint32_t min_transit_us, max_transit_us, debounce_us, quiet_us;
    uint32_t calibration_id, clock_id;
    bool geometry_confirmed, timer_confirmed;
} ShotSpeedConfig_s;
typedef struct
{
    uint32_t sequence, calibration_id, clock_id;
    uint32_t first_us, second_us, reported_us, transit_us;
    float speed_m_s; /* Average between planes; zero for invalid results. */
    ShotSpeedReason_e reason;
} ShotSpeedResult_s;
typedef struct
{
    ShotSpeedConfig_s config;
    ShotSpeedResult_s result;
    uint32_t last_us, first_us, last_edge_us, gate_us[2], bounces;
    bool configured, have_time, waiting, quarantined, have_edge, seen_gate[2];
} ShotSpeed_s;

bool ShotSpeedInit(ShotSpeed_s *state, const ShotSpeedConfig_s *config);
/** Feed selected blocking edges, gate 1 upstream, gate 2 downstream, in capture
 * time order. Both gates use the SAME uint32 microsecond clock. Drain queued
 * edges before Poll(now). Call at least once per half wrap (about 35 minutes).
 * True means a new result, including invalid measurements. One object in flight
 * only; ambiguity discards the pair and requires a quiet interval. */
bool ShotSpeedEdge(ShotSpeed_s *state, unsigned gate, uint32_t captured_us);
bool ShotSpeedPoll(ShotSpeed_s *state, uint32_t now_us);
/** Adapter MUST report queue overflow or lost capture as loss. A known timer
 * reset invalidates the clock: stop delivery and Init with a NEW clock_id. */
bool ShotSpeedInputLost(ShotSpeed_s *state, uint32_t now_us);
#endif
