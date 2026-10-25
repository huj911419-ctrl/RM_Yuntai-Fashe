/* Offline composition only: no gimbal/friction tasks or real referee input. */
#include "fire_budget.h"
#include "fire_permission.h"
#include "virtual_feeder.h"
#include <assert.h>
#include <stdio.h>
int main(void)
{
    FireBudget_s budget;
    FireBudgetConfig_s bc={.source_epoch=1U,.timeout_ms=100U,.max_indexes=10U,.policy_confirmed=true};
    assert(FireBudgetInit(&budget,&bc));
    FirePermission_s permit;
    FirePermissionConfig_s pc={.policy_confirmed=true,.require_referee=true,
        .operator_timeout_ms=40U,.source_timeout_ms=30U,.referee_timeout_ms=100U};
    assert(FirePermissionInit(&permit,&pc));
    FeederControl_s feeder; FeederConfig_s fc=FeederAssumedConfig(); assert(FeederControlInit(&feeder,&fc));
    VirtualFeeder_s plant=FeederAssumedPlant();
    FireBudgetSnapshot_s snapshot={.epoch=1U,.available_indexes=2U,.valid=true,.healthy=true};
    FireRequest_s request={.valid=true,.id=1U};
    unsigned grants=0U;
    for (uint32_t t=0U;t<=8000U;t+=2U)
    {
        if (t%20U==0U) { ++snapshot.sequence; snapshot.received_ms=t; }
        if (t==5000U) snapshot.accounted_reservations=2U; /* TEST certificate, not inferred from time. */
        FireBudgetUpdate(&budget,&snapshot,t);
        request.received_ms=t;
        if (t==2U) { request.requested=true; request.id=2U; }
        if (t==2000U) request.id=3U;
        if (t==4000U) request.id=4U;
        if (t==5002U) { request.requested=false; request.id=5U; }
        if (t==5004U) { request.requested=true; request.id=6U; }
        if (t==0U || t==5002U) assert(FireBudgetOff(&budget,request.id,t));
        FireCondition_s healthy={.valid=true,.healthy=true,.ready=true,.received_ms=t};
        FireInputs_s in={.friction=healthy,.feeder=healthy,.referee=healthy,
            .budget_id=budget.status.budget_id,.budget_indexes=budget.status.budget_indexes};
        in.feeder.ready=feeder.status.state==FEEDER_READY;
        in.referee.received_ms=snapshot.received_ms;
        in.referee.healthy=budget.status.healthy;
        FirePermissionStep(&permit,&request,&in,t);
        if (permit.status.new_grant)
        {
            assert(FireBudgetReserve(&budget,request.id,t)==BUDGET_RESERVED); ++grants;
        }
        FeederRequest_s cmd={.mode=request.requested?FEEDER_SINGLE:FEEDER_OFF,.id=request.id,
            .received_ms=t,.authorized=permit.status.permitted};
        FeederFeedback_s fb={.valid=true,.reference_id=1U,.received_ms=t,.angle_rad=plant.angle,
            .rate_rad_s=(float)plant.rate,.temperature_c=25.f};
        FeederControlStep(&feeder,&cmd,&fb,t);
        if (t>=4000U && t<5002U) assert(!permit.status.permitted && !feeder.status.enabled);
        VirtualFeederTick(&plant,feeder.status.enabled?feeder.status.effort:0.f,.002);
    }
    assert(grants==3U && budget.status.reserved==3U && feeder.status.completed_indexes==3U);
    assert(budget.status.outstanding==1U && budget.status.remaining==1U);
    puts("budget + permission + virtual feeder: 401 snapshots, 3 reservations, 3 mechanical indexes, debt survives rollover, no automatic rearm");
}
