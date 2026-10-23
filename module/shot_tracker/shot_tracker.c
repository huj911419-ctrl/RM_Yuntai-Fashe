#include "shot_tracker.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static void Increment(uint32_t *value) { if (*value != UINT32_MAX) ++*value; }
static void Fault(ShotTracker_s *s, uint32_t fault)
{
    s->faults |= fault;
    s->needs_off = true;
    if (s->active) Increment(&s->unconfirmed);
    s->active = false;
}
bool ShotTrackerInit(ShotTracker_s *s, const ShotTrackerConfig_s *c)
{
    if (s == NULL) return false;
    memset(s, 0, sizeof(*s)); s->needs_off = true;
    if (c == NULL || !c->policy_confirmed || c->calibration_id == 0U || c->clock_id == 0U ||
        c->confirmation_timeout_us == 0U || c->confirmation_timeout_us >= 0x80000000U)
    { s->faults = SHOT_TRACK_CONFIG; return false; }
    s->config = *c; s->configured = true; return true;
}
static bool Time(ShotTracker_s *s, uint32_t now)
{
    if (s == NULL || !s->configured) return false;
    if (s->have_time && now - s->last_us >= 0x80000000U)
    { Fault(s, SHOT_TRACK_TIME); s->configured = false; return false; }
    s->have_time = true; s->last_us = now;
    if (s->active && now - s->pending.reserved_us > s->config.confirmation_timeout_us)
        Fault(s, SHOT_TRACK_TIMEOUT);
    return true;
}
static bool Request(ShotTracker_s *s, uint32_t id)
{
    if (id == 0U || (s->have_request && (id == s->last_request_id || id - s->last_request_id >= 0x80000000U)))
    { Fault(s, SHOT_TRACK_TRANSACTION); return false; }
    s->have_request = true; s->last_request_id = id; return true;
}
bool ShotTrackerOff(ShotTracker_s *s, uint32_t id, uint32_t now)
{
    if (!Time(s, now) || !Request(s, id)) return false;
    if (s->active) Increment(&s->unconfirmed);
    s->active = false; s->needs_off = false; s->faults = 0U;
    return true;
}
bool ShotTrackerReserve(ShotTracker_s *s, uint32_t id, uint32_t now)
{
    if (!Time(s, now) || !Request(s, id)) return false;
    if (s->needs_off) { Fault(s, SHOT_TRACK_REARM); return false; }
    if (s->active) { Fault(s, SHOT_TRACK_BUSY); return false; }
    s->pending = (ShotTransaction_s){.request_id = id, .reserved_us = now};
    s->active = true; Increment(&s->reservations); return true;
}
static bool Complete(ShotTracker_s *s)
{
    if (!s->pending.index_complete || !s->pending.passage_seen) return false;
    s->last_confirmed = s->pending; Increment(&s->confirmed_passages); s->active = false;
    return true;
}
bool ShotTrackerIndex(ShotTracker_s *s, uint32_t id, uint32_t now)
{
    if (!Time(s, now)) return false;
    if (!s->active || id != s->pending.request_id || s->pending.index_complete)
    { Fault(s, SHOT_TRACK_TRANSACTION); return false; }
    s->pending.index_complete = true; s->pending.index_us = now;
    Increment(&s->completed_indexes); (void)Complete(s); return true;
}
bool ShotTrackerObserve(ShotTracker_s *s, const ShotSpeedResult_s *e, uint32_t now)
{
    if (!Time(s, now)) return false;
    if (e == NULL || e->sequence == 0U ||
        (s->have_measurement && e->sequence <= s->last_measurement_id))
    { Fault(s, SHOT_TRACK_SENSOR); return false; }
    bool contiguous = s->have_measurement ? e->sequence == s->last_measurement_id + 1U : e->sequence == 1U;
    s->have_measurement = true; s->last_measurement_id = e->sequence;
    if (!contiguous) { Fault(s, SHOT_TRACK_SENSOR); return false; }
    if (e->reason != SHOT_SPEED_VALID || e->calibration_id != s->config.calibration_id ||
        e->clock_id != s->config.clock_id || !isfinite(e->speed_m_s) || e->speed_m_s <= 0.0f ||
        e->transit_us == 0U || e->second_us - e->first_us != e->transit_us ||
        e->transit_us >= 0x80000000U || e->reported_us != e->second_us ||
        now - e->reported_us > s->config.confirmation_timeout_us)
    { Fault(s, SHOT_TRACK_SENSOR); return false; }
    if (!s->active || s->pending.passage_seen)
    { Increment(&s->unexpected); Fault(s, SHOT_TRACK_UNEXPECTED); return false; }
    uint32_t first_offset = e->first_us - s->pending.reserved_us;
    uint32_t second_offset = e->second_us - s->pending.reserved_us;
    if (first_offset > second_offset || second_offset > now - s->pending.reserved_us)
    { Fault(s, SHOT_TRACK_SENSOR); return false; }
    s->pending.passage = *e; s->pending.passage_seen = true;
    (void)Complete(s); return true;
}
void ShotTrackerPoll(ShotTracker_s *s, uint32_t now) { (void)Time(s, now); }
