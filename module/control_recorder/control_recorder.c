#include "control_recorder.h"
#include <math.h>
#include <string.h>
void ControlRecorderInit(ControlRecorder_s *r)
{
    if (r == NULL) return;
    memset(r, 0, sizeof(*r));
    r->info.first = r->info.next = 1U;
    r->info.trigger_ready = true;
}
void ControlRecorderPush(ControlRecorder_s *r, const ControlRecordSample_s *s, uint32_t fault)
{
    if (r == NULL || s == NULL || r->info.frozen) return;
    bool trigger = !r->info.triggered && (fault & ~r->previous_fault) != 0U;
    r->previous_fault = fault;
    if (!trigger && r->have_sample && s->time_ms - r->last_ms < CONTROL_RECORD_PERIOD_MS) return;
    if (r->info.next == UINT32_MAX) { r->info.frozen = true; return; }
    ControlRecordSample_s copy = *s;
    copy.sequence = r->info.next++;
    copy.flags &= ~CONTROL_RECORD_FINITE;
    bool finite = true;
    for (unsigned i = 0U; i < 2U; ++i)
    {
        const ControlRecordAxis_s *a = &copy.axis[i];
        finite = finite && isfinite(a->target_rad) && isfinite(a->measured_rad) &&
            isfinite(a->reference_rate_rad_s) && isfinite(a->measured_rate_rad_s) &&
            isfinite(a->torque_nm) && isfinite(a->integral_nm);
    }
    if (finite) copy.flags |= CONTROL_RECORD_FINITE;
    r->samples[(copy.sequence - 1U) % CONTROL_RECORD_CAPACITY] = copy;
    if (r->info.count < CONTROL_RECORD_CAPACITY) ++r->info.count;
    else { ++r->info.first; ++r->info.overwritten; }
    r->last_ms = s->time_ms;
    r->have_sample = true;
    if (trigger)
    {
        r->info.triggered = true;
        r->info.trigger_sequence = copy.sequence;
        r->info.trigger_fault = fault;
        r->info.post_remaining = CONTROL_RECORD_POST_SAMPLES;
    }
    else if (r->info.triggered && --r->info.post_remaining == 0U) r->info.frozen = true;
}
bool ControlRecorderRead(const ControlRecorder_s *r, uint32_t sequence, ControlRecordSample_s *out)
{
    if (r == NULL || out == NULL || sequence < r->info.first || sequence >= r->info.next) return false;
    *out = r->samples[(sequence - 1U) % CONTROL_RECORD_CAPACITY];
    return out->sequence == sequence;
}
