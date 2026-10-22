#include "feeder_control.h"
#include <math.h>
#include <string.h>
static float Clamp(float x, float limit) { return fmaxf(-limit, fminf(limit,x)); }
static bool Positive(float x) { return isfinite(x) && x > 0.0f; }
static bool Duration(uint32_t x) { return x > 0U && x < 0x80000000U; }
static void Zero(FeederControl_s *f)
{
    f->status.effort = f->status.integral = f->status.rate_target_rad_s = 0.0f;
    f->status.enabled = f->status.saturated = false;
    f->jam_pending = false;
}
static void Fault(FeederControl_s *f, uint32_t reason)
{
    Zero(f); f->status.fault |= reason; f->status.state = FEEDER_FAULT; f->status.needs_off = true;
}
bool FeederControlInit(FeederControl_s *f, const FeederConfig_s *c)
{
    if (f == NULL) return false;
    memset(f,0,sizeof(*f)); f->status.needs_off = true;
    if (c == NULL || !c->kinematics_confirmed || !c->effort_mapping_confirmed ||
        !isfinite(c->index_rad) || c->index_rad <= 0.0 || c->index_rad > 6.283185307179586 ||
        !Positive(c->angle_kp_s) || !Positive(c->rate_kp) || !isfinite(c->rate_ki) || c->rate_ki < 0.0f ||
        !isfinite(c->integral_limit) || c->integral_limit < 0.0f || !Positive(c->effort_limit) ||
        c->effort_limit > 1.0f || c->integral_limit > c->effort_limit ||
        !Positive(c->max_rate_rad_s) || !Positive(c->acceleration_rad_s2) ||
        !Positive(c->position_tolerance_rad) || c->position_tolerance_rad >= c->index_rad / 2.0 ||
        !Positive(c->rate_tolerance_rad_s) || !Positive(c->jam_rate_rad_s) ||
        !Positive(c->jam_effort) || c->jam_effort > c->effort_limit || !Positive(c->reverse_rate_rad_s) ||
        c->reverse_rate_rad_s > c->max_rate_rad_s || !Positive(c->max_temperature_c) ||
        c->max_step_ms == 0U || c->max_step_ms > 100U ||
        !Duration(c->feedback_timeout_ms) || !Duration(c->command_timeout_ms) ||
        !Duration(c->settle_ms) || !Duration(c->jam_ms) || !Duration(c->reverse_ms) ||
        c->move_timeout_ms <= c->jam_ms || !Duration(c->move_timeout_ms) || c->max_retries > 3U)
    { Fault(f,FEEDER_CONFIG); return false; }
    f->config = *c; f->configured = true;
    return true;
}
static void Begin(FeederControl_s *f, FeederMode_e mode, uint32_t now)
{
    f->status.target_rad += f->config.index_rad;
    f->status.state = FEEDER_ADVANCE; f->active_mode = mode;
    f->status.retries = 0U; f->move_ms = now; f->jam_pending = false;
}
void FeederControlStep(FeederControl_s *f, const FeederRequest_s *r, const FeederFeedback_s *b, uint32_t now)
{
    if (f == NULL) return;
    if (!f->configured) { Fault(f,FEEDER_CONFIG); return; }
    const FeederConfig_s *c = &f->config;
    uint32_t dt = f->have_step ? now - f->last_ms : 1U;
    f->last_ms = now; f->have_step = true;
    uint32_t bad = 0U;
    if (dt == 0U || dt > c->max_step_ms) bad |= FEEDER_TIMING;
    if (r == NULL || (unsigned)r->mode > FEEDER_CONTINUOUS || now - r->received_ms > c->command_timeout_ms)
        bad |= FEEDER_INPUT;
    if (b == NULL || !b->valid || b->reference_id == 0U || now - b->received_ms > c->feedback_timeout_ms) bad |= FEEDER_FEEDBACK;
    if (b != NULL && (!isfinite(b->angle_rad) || !isfinite(b->rate_rad_s) || !isfinite(b->temperature_c))) bad |= FEEDER_NUMERIC;
    if (b != NULL && b->temperature_c >= c->max_temperature_c) bad |= FEEDER_HOT;
    bool fresh_id = r != NULL && (!f->have_id || (r->id != f->last_id && r->id - f->last_id < 0x80000000U));
    if (r != NULL && f->have_id && r->id != f->last_id && !fresh_id) bad |= FEEDER_INPUT;
    if (r != NULL && f->have_id && r->id == f->last_id && r->mode != f->last_mode) bad |= FEEDER_INPUT;
    if (bad != 0U)
    {
        /* Consume even a fresh failed OFF so fixing data cannot clear the fault
         * by replaying that old OFF request. A new explicit transaction is needed. */
        if (fresh_id) { f->last_id = r->id; f->last_mode = r->mode; f->have_id = true; }
        Fault(f,bad); return;
    }
    if (fresh_id) { f->last_id = r->id; f->last_mode = r->mode; f->have_id = true; }
    if (r->mode == FEEDER_OFF)
    {
        Zero(f);
        if (fresh_id)
        {
            f->status.fault = 0U; f->status.needs_off = false; f->status.retries = 0U;
            f->status.state = FEEDER_READY; f->status.target_rad = b->angle_rad;
            f->reference_id = b->reference_id;
        }
        return;
    }
    if (!r->authorized) { Fault(f,FEEDER_INPUT); return; }
    if (b->reference_id != f->reference_id) { Fault(f,FEEDER_REFERENCE); return; }
    if (f->status.needs_off || f->status.fault) { Zero(f); return; }
    bool started = false;
    if (fresh_id)
    {
        if (f->status.state == FEEDER_READY) { Begin(f,r->mode,now); started = true; }
        else if (r->mode == FEEDER_SINGLE) ++f->status.rejected_requests;
    }
    if (f->status.state == FEEDER_READY) { Zero(f); return; }
    if (r->mode != f->active_mode) { Fault(f,FEEDER_INPUT); return; }
    if (now - f->move_ms > c->move_timeout_ms) { Fault(f,FEEDER_MOVE_TIMEOUT); return; }
    if (f->status.state == FEEDER_REVERSE && now - f->stage_ms >= c->reverse_ms)
    {
        f->status.state = FEEDER_ADVANCE; f->status.integral = 0.0f; f->jam_pending = false;
    }
    double error = f->status.target_rad - b->angle_rad;
    if (!isfinite(error) || !isfinite(f->status.target_rad)) { Fault(f,FEEDER_NUMERIC); return; }
    bool at_target = fabs(error) <= c->position_tolerance_rad && fabsf(b->rate_rad_s) <= c->rate_tolerance_rad_s;
    if (f->status.state != FEEDER_REVERSE)
    {
        if (!at_target && f->status.state == FEEDER_SETTLE) f->status.state = FEEDER_ADVANCE;
        if (at_target && f->status.state == FEEDER_ADVANCE) { f->status.state = FEEDER_SETTLE; f->stage_ms = now; }
        if (f->status.state == FEEDER_SETTLE && now - f->stage_ms >= c->settle_ms)
        {
            if (f->status.completed_indexes != UINT32_MAX) ++f->status.completed_indexes;
            if (r->mode == FEEDER_CONTINUOUS) { Begin(f,r->mode,now); error = f->status.target_rad - b->angle_rad; }
            else { f->status.state = FEEDER_READY; Zero(f); return; }
        }
    }
    float desired = f->status.state == FEEDER_REVERSE ? -c->reverse_rate_rad_s :
        (float)fmax(-(double)c->max_rate_rad_s, fmin((double)c->max_rate_rad_s, error * c->angle_kp_s));
    float seconds = dt * 0.001f;
    if (started) f->status.integral = f->status.rate_target_rad_s = 0.0f;
    f->status.rate_target_rad_s += Clamp(desired - f->status.rate_target_rad_s, c->acceleration_rad_s2 * seconds);
    float rate_error = f->status.rate_target_rad_s - b->rate_rad_s;
    float integration = f->status.integral + c->rate_ki * rate_error * seconds;
    if (!isfinite(integration)) { Fault(f,FEEDER_NUMERIC); return; }
    float candidate = Clamp(integration, c->integral_limit);
    float raw = c->rate_kp * rate_error + candidate;
    if (!isfinite(rate_error) || !isfinite(raw) || !isfinite(candidate)) { Fault(f,FEEDER_NUMERIC); return; }
    if (fabsf(raw) <= c->effort_limit || raw * rate_error < 0.0f) f->status.integral = candidate;
    raw = c->rate_kp * rate_error + f->status.integral;
    f->status.effort = Clamp(raw,c->effort_limit);
    f->status.saturated = fabsf(raw) > c->effort_limit;
    f->status.enabled = true;
    bool blocked = f->status.state == FEEDER_ADVANCE && fabs(error) > c->position_tolerance_rad &&
        fabsf(b->rate_rad_s) < c->jam_rate_rad_s && fabsf(f->status.effort) >= c->jam_effort;
    if (!blocked) f->jam_pending = false;
    else if (!f->jam_pending) { f->jam_pending = true; f->jam_since_ms = now; }
    else if (now - f->jam_since_ms >= c->jam_ms)
    {
        if (f->status.retries >= c->max_retries) { Fault(f,FEEDER_JAM); return; }
        ++f->status.retries; f->status.state = FEEDER_REVERSE; f->stage_ms = now;
        Zero(f); /* First reverse step sends zero, then ramps safely negative. */
    }
}
