#include "friction_recorder.h"
#include <math.h>
#include <stddef.h>
#include <string.h>
void FrictionRecorderInit(FrictionRecorder_s *r)
{
    if (r == NULL) return;
    memset(r, 0, sizeof(*r));
    r->info.first = r->info.next = 1U;
    r->info.available = true;
}
void FrictionRecorderPush(FrictionRecorder_s *r, const FrictionRecordSample_s *s, uint32_t fault)
{
    if (r == NULL || s == NULL || r->info.frozen) return;
    bool trigger = r->info.armed && !r->info.triggered && (fault & ~r->previous_fault) != 0U;
    r->previous_fault = fault;
    if (!trigger && r->have_sample && s->time_ms == r->last_ms) return;
    if (r->info.next == UINT32_MAX) { r->info.frozen = true; return; }
    FrictionRecordSample_s copy = *s;
    copy.sequence = r->info.next++;
    for (unsigned i = 0U; i < 3U; ++i)
    {
        FrictionRecordWheel_s *w = &copy.wheel[i];
        w->flags &= (FR_RECORD_VALID | FR_RECORD_SAT);
        if (isfinite(w->target_rpm) && isfinite(w->reference_rpm) && isfinite(w->measured_rpm) &&
            isfinite(w->output_raw) && isfinite(w->p_raw) && isfinite(w->i_raw) && isfinite(w->d_raw))
            w->flags |= FR_RECORD_FINITE;
        if (w->flags & FR_RECORD_VALID)
        {
            if (!r->have_rx[i] || w->feedback_ms != r->last_rx_ms[i]) w->flags |= FR_RECORD_RX_CHANGED;
            r->last_rx_ms[i] = w->feedback_ms;
            r->have_rx[i] = true;
        }
    }
    r->samples[(copy.sequence - 1U) % FRICTION_RECORD_CAPACITY] = copy;
    if (r->info.count < FRICTION_RECORD_CAPACITY) ++r->info.count;
    else { ++r->info.first; ++r->info.overwritten; }
    r->have_sample = true; r->last_ms = s->time_ms;
    if (trigger)
    {
        r->info.triggered = true;
        r->info.trigger_sequence = copy.sequence;
        r->info.trigger_fault = fault;
        r->info.post_remaining = FRICTION_RECORD_POST;
    }
    else if (r->info.triggered && --r->info.post_remaining == 0U) r->info.frozen = true;
}
void FrictionRecorderFreeze(FrictionRecorder_s *r)
{
    if (r == NULL) return;
    r->info.pending = false;
    if (r->info.frozen) return;
    r->info.frozen = true; r->info.manual = true;
}
bool FrictionRecorderRead(const FrictionRecorder_s *r, uint32_t sequence, FrictionRecordSample_s *sample)
{
    if (r == NULL || sample == NULL || sequence < r->info.first || sequence >= r->info.next) return false;
    *sample = r->samples[(sequence - 1U) % FRICTION_RECORD_CAPACITY];
    return sample->sequence == sequence;
}
