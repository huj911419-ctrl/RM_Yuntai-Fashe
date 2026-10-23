#include "shot_measurement.h"
#include <float.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

static bool Span(uint32_t value) { return value > 0U && value < 0x80000000U; }
bool ShotSpeedInit(ShotSpeed_s *s, const ShotSpeedConfig_s *c)
{
    if (s == NULL) return false;
    memset(s, 0, sizeof(*s));
    s->result.reason = SHOT_SPEED_CONFIG;
    if (c == NULL || !c->geometry_confirmed || !c->timer_confirmed ||
        c->calibration_id == 0U || c->clock_id == 0U ||
        !isfinite(c->distance_m) || c->distance_m <= 0.0f ||
        !Span(c->min_transit_us) || !Span(c->max_transit_us) ||
        c->min_transit_us > c->max_transit_us || !Span(c->debounce_us) ||
        !Span(c->quiet_us) || c->quiet_us < c->debounce_us ||
        c->debounce_us >= c->min_transit_us ||
        !isfinite((double)c->distance_m * 1e6 / c->min_transit_us) ||
        (double)c->distance_m * 1e6 / c->min_transit_us > FLT_MAX ||
        (float)((double)c->distance_m * 1e6 / c->max_transit_us) <= 0.0f)
        return false;
    s->config = *c;
    s->configured = true;
    s->result.calibration_id = c->calibration_id;
    s->result.clock_id = c->clock_id;
    return true;
}
static bool Emit(ShotSpeed_s *s, ShotSpeedReason_e reason, uint32_t now)
{
    /* Exhaustion fails closed rather than aliasing old measurement IDs. */
    if (s->result.sequence == UINT32_MAX) { s->configured = false; return false; }
    s->result = (ShotSpeedResult_s){
        .sequence = s->result.sequence + 1U, .calibration_id = s->config.calibration_id,
        .clock_id = s->config.clock_id, .reason = reason, .first_us = s->first_us,
        .second_us = now, .reported_us = now,
        .transit_us = s->waiting ? now - s->first_us : 0U};
    if (reason == SHOT_SPEED_VALID)
        s->result.speed_m_s = (float)((double)s->config.distance_m * 1e6 / s->result.transit_us);
    s->waiting = false;
    s->quarantined = true;
    s->have_edge = true;
    s->last_edge_us = now;
    return true;
}
static bool Time(ShotSpeed_s *s, uint32_t now)
{
    if (s->have_time && now - s->last_us >= 0x80000000U)
    {
        /* A clock discontinuity cannot be repaired by subsequent good edges. */
        (void)Emit(s, SHOT_SPEED_TIME, now);
        s->configured = false;
        return false;
    }
    s->have_time = true;
    s->last_us = now;
    return true;
}
bool ShotSpeedPoll(ShotSpeed_s *s, uint32_t now)
{
    if (s == NULL || !s->configured) return false;
    if (!Time(s, now)) return true;
    if (s->waiting && now - s->first_us > s->config.max_transit_us)
        return Emit(s, SHOT_SPEED_TIMEOUT, now);
    return false;
}
bool ShotSpeedEdge(ShotSpeed_s *s, unsigned gate, uint32_t now)
{
    if (s == NULL || !s->configured) return false;
    if (!Time(s, now)) return true;
    if (gate != 1U && gate != 2U) return Emit(s, SHOT_SPEED_INPUT_LOSS, now);
    unsigned index = gate - 1U;
    bool bounce = s->seen_gate[index] && now - s->gate_us[index] < s->config.debounce_us;
    s->seen_gate[index] = true;
    s->gate_us[index] = now;
    if (bounce)
    {
        if (s->bounces != UINT32_MAX) ++s->bounces;
        s->last_edge_us = now; /* Bouncing must not shorten the quiet interval. */
        return false;
    }
    if (s->waiting && now - s->first_us > s->config.max_transit_us)
        return Emit(s, SHOT_SPEED_TIMEOUT, now); /* Consume late edge; never pair it again. */
    if (s->quarantined && s->have_edge && now - s->last_edge_us < s->config.quiet_us)
        return Emit(s, SHOT_SPEED_OVERLAP, now);
    s->quarantined = false;
    s->last_edge_us = now;
    s->have_edge = true;
    if (!s->waiting)
    {
        s->first_us = now;
        if (gate == 2U) return Emit(s, SHOT_SPEED_ORPHAN, now);
        s->waiting = true;
        return false;
    }
    if (gate == 1U) return Emit(s, SHOT_SPEED_OVERLAP, now);
    uint32_t transit = now - s->first_us;
    return Emit(s, transit < s->config.min_transit_us ? SHOT_SPEED_RANGE : SHOT_SPEED_VALID, now);
}
bool ShotSpeedInputLost(ShotSpeed_s *s, uint32_t now)
{
    if (s == NULL || !s->configured) return false;
    if (!Time(s, now)) return true;
    return Emit(s, SHOT_SPEED_INPUT_LOSS, now);
}
