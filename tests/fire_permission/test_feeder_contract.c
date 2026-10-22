/* OFFLINE contract composition; no friction/gimbal runtime or physical adapter. */
#include "fire_permission.h"
#include "virtual_feeder.h"
#include <assert.h>
#include <stdio.h>
int main(void)
{
    FirePermission_s permit;
    FirePermissionConfig_s pc={.policy_confirmed=true,.require_referee=true,
        .operator_timeout_ms=40U,.source_timeout_ms=30U,.referee_timeout_ms=100U};
    assert(FirePermissionInit(&permit,&pc));
    FeederControl_s feeder; FeederConfig_s fc=FeederAssumedConfig(); assert(FeederControlInit(&feeder,&fc));
    VirtualFeeder_s plant=FeederAssumedPlant();
    FireRequest_s request={.valid=true,.id=1U,.requested=false};
    FireCondition_s healthy={.valid=true,.healthy=true,.ready=true};
    FireInputs_s in={.friction=healthy,.feeder=healthy,.referee=healthy,.budget_id=1U,.budget_indexes=2U};
    unsigned grants=0U;
    for (unsigned t=0U;t<=12000U;t+=2U)
    {
        request.received_ms=t;
        if (t==2U) { request.id=2U; request.requested=true; }
        if (t==3000U) request.id=3U;
        if (t==6000U) request.id=4U; /* third index must fail budget */
        if (t==7000U) ++in.budget_id; /* available again, but still must not auto-rearm */
        if (t==8000U) { request.id=5U; request.requested=false; }
        if (t==8002U) { request.id=6U; request.requested=true; }
        in.friction.received_ms=in.feeder.received_ms=in.referee.received_ms=t;
        in.feeder.ready=feeder.status.state==FEEDER_READY;
        FirePermissionStep(&permit,&request,&in,t);
        grants+=permit.status.new_grant?1U:0U;
        FeederRequest_s command={.mode=request.requested?FEEDER_SINGLE:FEEDER_OFF,.id=request.id,
            .received_ms=t,.authorized=permit.status.permitted};
        FeederFeedback_s feedback={.valid=true,.reference_id=1U,.received_ms=t,
            .angle_rad=plant.angle,.rate_rad_s=(float)plant.rate,.temperature_c=25.f};
        FeederControlStep(&feeder,&command,&feedback,t);
        if (t>=6000U && t<8000U) assert(!permit.status.permitted && !feeder.status.enabled && feeder.status.completed_indexes==2U);
        VirtualFeederTick(&plant,feeder.status.enabled?feeder.status.effort:0.f,.002);
    }
    assert(grants==3U && feeder.status.completed_indexes==3U);
    puts("PASS offline per-index lease: one ID one motion, budget consumed once, recovery needs explicit OFF");
}
