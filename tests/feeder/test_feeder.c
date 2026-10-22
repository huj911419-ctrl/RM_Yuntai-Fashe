#include "virtual_feeder.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void Input(FeederControl_s *f, FeederRequest_s *r, FeederFeedback_s *b, uint32_t t)
{
    r->received_ms=b->received_ms=t;
    FeederControlStep(f,r,b,t);
}
static void Setup(FeederControl_s *f, FeederRequest_s *r, FeederFeedback_s *b)
{
    FeederConfig_s c=FeederAssumedConfig(); assert(FeederControlInit(f,&c));
    *r=(FeederRequest_s){.mode=FEEDER_OFF,.id=1U};
    *b=(FeederFeedback_s){.valid=true,.temperature_c=25,.reference_id=1U};
    Input(f,r,b,0U); assert(!f->status.needs_off && f->status.state==FEEDER_READY);
    *r=(FeederRequest_s){.mode=FEEDER_SINGLE,.id=2U,.authorized=true};
}
int main(void)
{
    FeederControl_s f; FeederRequest_s r; FeederFeedback_s b;
    FeederConfig_s c={0}; assert(!FeederControlInit(&f,&c));
    Setup(&f,&r,&b); Input(&f,&r,&b,2U); assert(f.status.enabled);
    /* Stale feedback latches; data recovery and active lease do not restart. */
    r.received_ms=40U; FeederControlStep(&f,&r,&b,40U);
    assert(f.status.fault & FEEDER_FEEDBACK);
    Input(&f,&r,&b,42U); assert(!f.status.enabled && f.status.needs_off);
    r.mode=FEEDER_OFF; Input(&f,&r,&b,44U); assert(f.status.needs_off); /* same ID cannot mutate */
    r.id=3U; Input(&f,&r,&b,46U); assert(!f.status.needs_off);
    r.mode=FEEDER_SINGLE; r.id=4U; r.authorized=true; Input(&f,&r,&b,48U); assert(f.status.enabled);
    b.angle_rad=NAN; Input(&f,&r,&b,50U); assert(f.status.fault & FEEDER_NUMERIC);
    Setup(&f,&r,&b); b.reference_id=2U; Input(&f,&r,&b,2U); assert(f.status.fault & FEEDER_REFERENCE);
    Setup(&f,&r,&b); b.temperature_c=70; Input(&f,&r,&b,2U); assert(f.status.fault & FEEDER_HOT);
    Setup(&f,&r,&b); r.authorized=false; Input(&f,&r,&b,2U); assert(f.status.fault & FEEDER_INPUT);
    Setup(&f,&r,&b); Input(&f,&r,&b,20U); assert(f.status.fault & FEEDER_TIMING);
    Setup(&f,&r,&b); Input(&f,&r,&b,2U); r.id=1U; Input(&f,&r,&b,4U); assert(f.status.fault & FEEDER_INPUT);
    /* A permanently stuck mechanism has bounded retries and a latched fault. */
    Setup(&f,&r,&b);
    bool reverse=false;
    for (unsigned t=2U;t<4000U;t+=2U)
    {
        Input(&f,&r,&b,t);
        reverse=reverse || f.status.state==FEEDER_REVERSE;
        assert(fabsf(f.status.effort)<=f.config.effort_limit);
        assert(fabsf(f.status.integral)<=.2f);
    }
    assert(reverse && f.status.retries==2U && (f.status.fault & FEEDER_JAM) && !f.status.enabled);
    /* Failed OFF cannot become a successful reset just because feedback returns. */
    r.mode=FEEDER_OFF; ++r.id; b.valid=false; Input(&f,&r,&b,4000U);
    b.valid=true; Input(&f,&r,&b,4002U); assert(f.status.needs_off);
    ++r.id; Input(&f,&r,&b,4004U); assert(!f.status.needs_off);
    /* Actual assumed plant recovers after a temporary jam, without adding an index. */
    Setup(&f,&r,&b);
    VirtualFeeder_s plant=FeederAssumedPlant();
    bool recovered_reverse=false;
    for (unsigned t=2U;t<6000U;t+=2U)
    {
        plant.jammed=t<450U;
        b.angle_rad=plant.angle; b.rate_rad_s=(float)plant.rate;
        Input(&f,&r,&b,t);
        recovered_reverse=recovered_reverse || f.status.state==FEEDER_REVERSE;
        VirtualFeederTick(&plant,f.status.enabled?f.status.effort:0.f,.002);
        assert(f.status.fault==0U);
    }
    assert(recovered_reverse && f.status.completed_indexes==1U);
    /* UINT32 timestamp and ID wrap, without accepting reordering. */
    Setup(&f,&r,&b); f.last_ms=UINT32_MAX-1U; f.last_id=UINT32_MAX;
    r.mode=FEEDER_OFF; r.id=0U; Input(&f,&r,&b,0U); assert(!f.status.needs_off);
    puts("PASS feeder: zero defaults, fresh OFF, idempotent transaction contract, timeout/numeric/hot/reference, bounded jam recovery");
}
