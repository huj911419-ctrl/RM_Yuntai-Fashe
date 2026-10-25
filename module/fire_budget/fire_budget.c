#include "fire_budget.h"
#include <stddef.h>
#include <string.h>
#define HARD_FAULTS (BUDGET_CONFIG|BUDGET_SEQUENCE|BUDGET_ACCOUNTING|BUDGET_TIME)
static void Deny(FireBudget_s *s,uint32_t fault)
{
    s->status.faults|=fault; s->status.healthy=false; s->status.needs_off=true;
    s->status.remaining=0U;
}
static bool Clock(FireBudget_s *s,uint32_t now)
{
    if (s->have_time && now-s->last_ms>=0x80000000U) { Deny(s,BUDGET_TIME); return false; }
    s->last_ms=now; s->have_time=true; return true;
}
static bool Fresh(FireBudget_s *s,uint32_t now)
{
    if (!Clock(s,now)) return false;
    if (!s->configured || (s->status.faults & HARD_FAULTS)) return false;
    if (!s->source_available || !s->have_source || !s->source.valid || !s->source.healthy || now-s->source.received_ms>s->config.timeout_ms)
    { s->source_available=false; Deny(s,BUDGET_SOURCE); return false; }
    s->status.outstanding=s->status.reserved-s->source.accounted_reservations;
    s->status.remaining=s->status.outstanding>=s->source.available_indexes?0U:
        s->source.available_indexes-(uint32_t)s->status.outstanding;
    s->status.healthy=true;
    return true;
}
bool FireBudgetInit(FireBudget_s *s,const FireBudgetConfig_s *c)
{
    if (s==NULL) return false;
    memset(s,0,sizeof(*s)); s->status.needs_off=true;
    if (c==NULL || !c->policy_confirmed || !c->source_epoch || !c->max_indexes ||
        !c->timeout_ms || c->timeout_ms>=0x80000000U)
    { Deny(s,BUDGET_CONFIG); return false; }
    s->config=*c; s->configured=true; return true;
}
void FireBudgetUpdate(FireBudget_s *s,const FireBudgetSnapshot_s *in,uint32_t now)
{
    if (s==NULL || !Clock(s,now)) return;
    if (!s->configured || (s->status.faults & HARD_FAULTS)) return;
    if (in==NULL || !in->valid || !in->healthy || now-in->received_ms>s->config.timeout_ms)
    { s->source_available=false; Deny(s,BUDGET_SOURCE); return; }
    if (in->epoch!=s->config.source_epoch || (s->have_source && in->sequence!=s->source.sequence &&
        in->sequence-s->source.sequence>=0x80000000U))
    { Deny(s,BUDGET_SEQUENCE); return; }
    if (in->available_indexes>s->config.max_indexes || in->accounted_reservations>s->status.reserved ||
        (s->have_source && in->accounted_reservations<s->source.accounted_reservations))
    { Deny(s,BUDGET_ACCOUNTING); return; }
    bool new_frame=!s->have_source || in->sequence!=s->source.sequence;
    if (!new_frame)
    {
        if (in->received_ms!=s->source.received_ms || in->available_indexes!=s->source.available_indexes ||
            in->accounted_reservations!=s->source.accounted_reservations)
        { Deny(s,BUDGET_SEQUENCE); return; }
    }
    else
    {
        if (s->status.budget_id==UINT32_MAX) { Deny(s,BUDGET_ACCOUNTING); return; }
        if (s->have_source && in->received_ms-s->source.received_ms>=0x80000000U)
        { Deny(s,BUDGET_TIME); return; }
        s->source=*in; s->have_source=true;
        ++s->status.budget_id;
    }
    s->source_available=true;
    if (Fresh(s,now) && new_frame) s->status.budget_indexes=s->status.remaining;
}
static bool NewRequest(FireBudget_s *s,uint32_t id)
{
    if (s->have_request && (id==s->last_request_id || id-s->last_request_id>=0x80000000U)) return false;
    s->last_request_id=id; s->have_request=true; s->last_reserved=false; return true;
}
bool FireBudgetOff(FireBudget_s *s,uint32_t id,uint32_t now)
{
    if (s==NULL) return false;
    if (!NewRequest(s,id)) { Deny(s,BUDGET_REARM); return false; }
    if (!Fresh(s,now)) return false;
    s->status.faults=0U; s->status.needs_off=false; return true;
}
FireBudgetResult_e FireBudgetReserve(FireBudget_s *s,uint32_t id,uint32_t now)
{
    if (s==NULL) return BUDGET_DENIED;
    bool duplicate=s->have_request && id==s->last_request_id && s->last_reserved;
    if (!duplicate && !NewRequest(s,id)) { Deny(s,BUDGET_REARM); return BUDGET_DENIED; }
    if (!Fresh(s,now)) return BUDGET_DENIED;
    if (s->status.needs_off) { Deny(s,BUDGET_REARM); return BUDGET_DENIED; }
    if (duplicate) return BUDGET_DUPLICATE;
    if (!s->status.remaining) { Deny(s,BUDGET_EMPTY); return BUDGET_DENIED; }
    if (s->status.reserved==UINT64_MAX) { Deny(s,BUDGET_ACCOUNTING); return BUDGET_DENIED; }
    ++s->status.reserved; ++s->status.outstanding; --s->status.remaining; s->last_reserved=true;
    return BUDGET_RESERVED;
}
