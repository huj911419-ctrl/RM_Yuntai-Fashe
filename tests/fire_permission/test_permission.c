#include "fire_permission.h"
#include <assert.h>
#include <stdio.h>
static FireInputs_s Inputs(void)
{
    FireCondition_s ready={.valid=true,.healthy=true,.ready=true};
    return (FireInputs_s){.friction=ready,.feeder=ready,.gimbal=ready,.vision=ready,.referee=ready,
        .budget_id=1U,.budget_indexes=2U};
}
static void Step(FirePermission_s *s, FireRequest_s *r, FireInputs_s *i, uint32_t t)
{
    r->received_ms=t; i->friction.received_ms=i->feeder.received_ms=i->gimbal.received_ms=i->vision.received_ms=i->referee.received_ms=t;
    FirePermissionStep(s,r,i,t);
}
int main(void)
{
    FirePermission_s s; FirePermissionConfig_s c={0};
    assert(!FirePermissionInit(&s,&c));
    c=(FirePermissionConfig_s){.operator_timeout_ms=50U,.source_timeout_ms=30U,.referee_timeout_ms=100U,
        .policy_confirmed=true,.require_gimbal=true,.require_vision=true,.require_referee=true};
    assert(FirePermissionInit(&s,&c));
    FireInputs_s i=Inputs(); FireRequest_s r={.valid=true,.id=1U,.requested=true};
    Step(&s,&r,&i,0U); assert(!s.status.permitted && s.status.needs_off); /* ready alone insufficient */
    r.id=2U; r.requested=false; Step(&s,&r,&i,2U); assert(!s.status.needs_off && !s.status.permitted);
    r.id=3U; r.requested=true; Step(&s,&r,&i,4U); assert(s.status.permitted && s.status.new_grant && s.status.budget_remaining==1U);
    i.feeder.ready=false; Step(&s,&r,&i,6U); assert(s.status.permitted && !s.status.new_grant && s.status.budget_remaining==1U);
    i.vision.valid=false; Step(&s,&r,&i,8U); assert(!s.status.permitted && s.status.reasons==FIRE_VISION);
    i.vision.valid=true; Step(&s,&r,&i,10U); assert(!s.status.permitted && s.status.needs_off);
    r.id=4U; r.requested=false; Step(&s,&r,&i,12U); assert(!s.status.needs_off);
    assert(s.status.budget_remaining==1U); /* OFF never refunds credits */
    i.feeder.ready=true; r.id=5U; r.requested=true; Step(&s,&r,&i,14U); assert(s.status.permitted);
    r.id=6U; Step(&s,&r,&i,16U); assert(!s.status.permitted && s.status.reasons==FIRE_BUDGET);
    ++i.budget_id; Step(&s,&r,&i,18U); assert(!s.status.permitted); /* new budget is not reauthorization */
    r.id=7U; r.requested=false; Step(&s,&r,&i,20U);
    r.id=8U; r.requested=true; Step(&s,&r,&i,22U); assert(s.status.permitted);
    ++i.budget_indexes; Step(&s,&r,&i,24U); assert(s.status.reasons & FIRE_TRANSACTION);
    /* Every required link failure denies independently. */
    for (unsigned n=0U;n<5U;++n)
    {
        assert(FirePermissionInit(&s,&c)); i=Inputs(); r=(FireRequest_s){.valid=true,.id=1U};
        Step(&s,&r,&i,0U); r.id=2U; r.requested=true;
        FireCondition_s *conditions[]={&i.friction,&i.feeder,&i.gimbal,&i.vision,&i.referee};
        conditions[n]->healthy=false; Step(&s,&r,&i,2U); assert(!s.status.permitted && s.status.needs_off);
        conditions[n]->healthy=true; Step(&s,&r,&i,4U); assert(!s.status.permitted);
    }
    assert(FirePermissionInit(&s,&c)); i=Inputs(); r=(FireRequest_s){.valid=true,.id=1U};
    Step(&s,&r,&i,0U); r.id=2U; r.requested=true;
    r.received_ms=100U; FirePermissionStep(&s,&r,&i,100U); assert(s.status.reasons & FIRE_FRICTION);
    puts("PASS offline fire permission: readiness insufficient, explicit OFF, one credit per ID, fresh links, no automatic restart");
}
