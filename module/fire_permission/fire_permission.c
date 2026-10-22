#include "fire_permission.h"
#include <string.h>
static bool Timeout(uint32_t value) { return value > 0U && value <= 1000U; }
bool FirePermissionInit(FirePermission_s *s, const FirePermissionConfig_s *c)
{
    if (s == NULL) return false;
    memset(s,0,sizeof(*s)); s->status.needs_off=true;
    if (c == NULL || !c->policy_confirmed || !Timeout(c->operator_timeout_ms) ||
        !Timeout(c->source_timeout_ms) || !Timeout(c->referee_timeout_ms) || (c->require_vision && !c->require_gimbal))
    { s->status.reasons=FIRE_CONFIG; return false; }
    s->config=*c; s->configured=true; return true;
}
static bool Healthy(const FireCondition_s *c, uint32_t now, uint32_t timeout)
{
    return c->valid && c->healthy && now-c->received_ms<=timeout;
}
static void Deny(FirePermission_s *s, uint32_t reasons)
{
    s->status.permitted=s->status.new_grant=s->granted=false;
    s->status.reasons=reasons; s->status.needs_off=true;
}
void FirePermissionStep(FirePermission_s *s, const FireRequest_s *r, const FireInputs_s *in, uint32_t now)
{
    if (s==NULL) return;
    s->status.permitted=s->status.new_grant=false;
    if (!s->configured) { Deny(s,FIRE_CONFIG); return; }
    const FirePermissionConfig_s *c=&s->config;
    uint32_t bad=0U;
    bool new_id=r!=NULL && (!s->have_request || (r->id!=s->last_request_id && r->id-s->last_request_id<0x80000000U));
    if (r==NULL || !r->valid || now-r->received_ms>c->operator_timeout_ms) bad|=FIRE_OPERATOR;
    if (r!=NULL && s->have_request && ((r->id!=s->last_request_id && !new_id) ||
        (r->id==s->last_request_id && r->requested!=s->last_requested))) bad|=FIRE_TRANSACTION;
    if (new_id) { s->have_request=true; s->last_request_id=r->id; s->last_requested=r->requested; }
    if (in==NULL) bad|=FIRE_FRICTION|FIRE_FEEDER;
    else
    {
        if (!Healthy(&in->friction,now,c->source_timeout_ms)) bad|=FIRE_FRICTION;
        if (!Healthy(&in->feeder,now,c->source_timeout_ms)) bad|=FIRE_FEEDER;
        if (c->require_gimbal && !Healthy(&in->gimbal,now,c->source_timeout_ms)) bad|=FIRE_GIMBAL;
        if (c->require_vision && !Healthy(&in->vision,now,c->source_timeout_ms)) bad|=FIRE_VISION;
        if (c->require_referee && !Healthy(&in->referee,now,c->referee_timeout_ms)) bad|=FIRE_REFEREE;
    }
    if (bad) { Deny(s,bad); return; }
    if (c->require_referee)
    {
        if (!s->have_budget || (in->budget_id!=s->budget_id && in->budget_id-s->budget_id<0x80000000U))
        {
            s->have_budget=true; s->budget_id=in->budget_id; s->budget_indexes=in->budget_indexes; s->budget_spent=0U;
        }
        else if (in->budget_id!=s->budget_id || in->budget_indexes!=s->budget_indexes)
        { Deny(s,FIRE_BUDGET|FIRE_TRANSACTION); return; }
        s->status.budget_remaining=s->budget_indexes-s->budget_spent;
    }
    if (!r->requested)
    {
        s->granted=false;
        if (new_id) { s->status.needs_off=false; s->status.reasons=0U; }
        return;
    }
    if (s->status.needs_off) { s->status.reasons|=FIRE_REARM; return; }
    if (!in->friction.ready || (c->require_gimbal && !in->gimbal.ready) ||
        (c->require_vision && !in->vision.ready) || (c->require_referee && !in->referee.ready) ||
        (new_id && !in->feeder.ready))
    { Deny(s,FIRE_NOT_READY); return; }
    if (new_id)
    {
        if (c->require_referee && s->status.budget_remaining==0U) { Deny(s,FIRE_BUDGET); return; }
        if (c->require_referee) { ++s->budget_spent; --s->status.budget_remaining; }
        s->granted=true; s->status.new_grant=true;
    }
    s->status.permitted=s->granted; s->status.reasons=s->granted?0U:FIRE_TRANSACTION;
}
