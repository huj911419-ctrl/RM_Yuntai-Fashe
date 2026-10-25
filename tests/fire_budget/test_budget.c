#include "fire_budget.h"
#include <assert.h>
#include <stdio.h>
static FireBudgetConfig_s Config(void)
{ return (FireBudgetConfig_s){.source_epoch=7U,.timeout_ms=30U,.max_indexes=100U,.policy_confirmed=true}; }
static FireBudgetSnapshot_s Input(uint32_t seq,uint32_t now)
{ return (FireBudgetSnapshot_s){.epoch=7U,.sequence=seq,.received_ms=now,.available_indexes=3U,.valid=true,.healthy=true}; }
int main(void)
{
    FireBudget_s s; FireBudgetConfig_s c=Config(); FireBudgetSnapshot_s in=Input(1U,0U);
    assert(!FireBudgetInit(&s,NULL)); c.policy_confirmed=false; assert(!FireBudgetInit(&s,&c)); c=Config();
    assert(FireBudgetInit(&s,&c)); FireBudgetUpdate(&s,&in,0U);
    assert(FireBudgetReserve(&s,1U,0U)==BUDGET_DENIED);
    assert(FireBudgetOff(&s,2U,0U));
    assert(FireBudgetReserve(&s,3U,0U)==BUDGET_RESERVED);
    assert(FireBudgetReserve(&s,3U,0U)==BUDGET_DUPLICATE);
    assert(s.status.reserved==1U && s.status.budget_indexes==3U);
    for (unsigned i=2U;i<=10000U;++i)
    { in=Input(i,i); FireBudgetUpdate(&s,&in,i); assert(s.status.remaining==2U && s.status.budget_indexes==2U); }
    assert(FireBudgetReserve(&s,4U,10000U)==BUDGET_RESERVED);
    assert(FireBudgetReserve(&s,5U,10000U)==BUDGET_RESERVED);
    assert(FireBudgetReserve(&s,6U,10000U)==BUDGET_DENIED);
    in=Input(10001U,10001U); in.accounted_reservations=2U;
    FireBudgetUpdate(&s,&in,10001U); assert(s.status.remaining==2U && s.status.needs_off);
    assert(FireBudgetReserve(&s,7U,10001U)==BUDGET_DENIED);
    assert(FireBudgetOff(&s,8U,10001U)); assert(s.status.reserved==3U);
    assert(FireBudgetReserve(&s,9U,10001U)==BUDGET_RESERVED);
    /* Disconnect recovery is not implicit, even if an old snapshot was fresh. */
    FireBudgetUpdate(&s,NULL,10002U); assert(!FireBudgetOff(&s,10U,10002U));
    in=Input(10002U,10003U); in.accounted_reservations=2U; FireBudgetUpdate(&s,&in,10003U);
    assert(!FireBudgetOff(&s,10U,10003U)); assert(FireBudgetOff(&s,11U,10003U));
    assert(s.status.reserved==4U);
    /* Timeout cannot be refreshed by replaying a previously received frame. */
    FireBudgetUpdate(&s,&in,10034U); assert(!s.status.healthy && s.status.needs_off);
    for (unsigned n=0U;n<6U;++n)
    {
        assert(FireBudgetInit(&s,&c)); in=Input(5U,10U); FireBudgetUpdate(&s,&in,10U);
        assert(FireBudgetOff(&s,1U,10U)); assert(FireBudgetReserve(&s,2U,10U)==BUDGET_RESERVED);
        uint32_t now=11U;
        switch(n)
        {
        case 0: in.epoch=8U; break;
        case 1: in.sequence=4U; break;
        case 2: ++in.available_indexes; break; /* same sequence mutation */
        case 3: in.sequence=6U; in.accounted_reservations=2U; break;
        case 4: in.sequence=6U; in.available_indexes=101U; break;
        default: now=9U; break;
        }
        FireBudgetUpdate(&s,&in,now); assert(s.status.faults && !s.status.healthy);
        in=Input(6U,12U); FireBudgetUpdate(&s,&in,12U);
        assert(!FireBudgetOff(&s,3U,12U)); /* Hard accounting/time faults require external reconciliation. */
    }
    assert(FireBudgetInit(&s,&c)); in=Input(UINT32_MAX,UINT32_MAX-1U);
    FireBudgetUpdate(&s,&in,UINT32_MAX-1U); assert(FireBudgetOff(&s,UINT32_MAX,UINT32_MAX-1U));
    in=Input(0U,0U); FireBudgetUpdate(&s,&in,0U);
    assert(FireBudgetReserve(&s,0U,0U)==BUDGET_RESERVED && s.status.remaining==2U);
    s.status.reserved=UINT64_MAX; in=Input(1U,1U); in.accounted_reservations=UINT64_MAX;
    FireBudgetUpdate(&s,&in,1U); assert(FireBudgetReserve(&s,1U,1U)==BUDGET_DENIED);
    assert(s.status.faults & BUDGET_ACCOUNTING);
    assert(FireBudgetInit(&s,&c)); in=Input(1U,0U); FireBudgetUpdate(&s,&in,0U);
    assert(FireBudgetOff(&s,1U,0U)); assert(FireBudgetReserve(&s,2U,0U)==BUDGET_RESERVED);
    in=Input(2U,1U); in.accounted_reservations=1U; FireBudgetUpdate(&s,&in,1U);
    in=Input(3U,2U); FireBudgetUpdate(&s,&in,2U); /* Accounting watermark cannot go backwards. */
    assert(s.status.faults & BUDGET_ACCOUNTING);
    assert(FireBudgetInit(&s,&c)); in=Input(1U,0U); FireBudgetUpdate(&s,&in,0U);
    s.status.budget_id=UINT32_MAX; in=Input(2U,1U); FireBudgetUpdate(&s,&in,1U);
    assert(s.status.faults & BUDGET_ACCOUNTING); /* Never reuse an immutable envelope ID. */
    puts("budget ledger: 10000 snapshots preserve debt, immutable credits, causal watermark, hard faults, lease and counter wrap passed");
}
