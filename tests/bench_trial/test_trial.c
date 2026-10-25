#include "bench_trial.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static BenchTrialConfig_s Config(void)
{
    return (BenchTrialConfig_s){.max_abs_rpm=1000.f,.max_temperature_c=70.f,.max_duration_ms=200U,
        .max_step_ms=5U,.feedback_timeout_ms=20U,.lease_timeout_ms=30U,.required_mask=7U,.policy_confirmed=true};
}
static BenchTrialInput_s Input(uint32_t now,uint32_t id,bool run)
{
    return (BenchTrialInput_s){.temperature_c={25.f,25.f,25.f},.feedback_ms={now,now,now},
        .lease_ms=now,.request_id=id,.valid_mask=7U,.lease_valid=true,.requested=run};
}
int main(void)
{
    BenchTrial_s t; BenchTrialConfig_s c=Config();
    BenchTrialStage_s p[3]={ {.rpm={200.f,-200.f,200.f},.duration_ms=40U,.mask=7U},
        {.rpm={600.f,-600.f,0.f},.duration_ms=40U,.mask=3U}, {.duration_ms=20U} };
    assert(!BenchTrialInit(&t,NULL,p,3U)); assert(!BenchTrialInit(&t,&c,p,0U));
    c.policy_confirmed=false; assert(!BenchTrialInit(&t,&c,p,3U)); c=Config();
    p[0].rpm[0]=NAN; assert(!BenchTrialInit(&t,&c,p,3U)); p[0].rpm[0]=200.f;
    p[0].duration_ms=UINT32_MAX; assert(!BenchTrialInit(&t,&c,p,3U)); p[0].duration_ms=40U;
    p[2].rpm[0]=1.f; assert(!BenchTrialInit(&t,&c,p,3U)); p[2].rpm[0]=0.f;
    for (unsigned wrap=0;wrap<2U;++wrap)
    {
        uint32_t base=wrap?UINT32_MAX-50U:0U;
        assert(BenchTrialInit(&t,&c,p,3U));
        BenchTrialInput_s in=Input(base,1U,true);
        BenchTrialStep(&t,&in,base); assert(t.status.mask==0U);
        in=Input(base+1U,2U,false); BenchTrialStep(&t,&in,base+1U); assert(!t.status.needs_off);
        BenchTrialStep(&t,&in,base+1U); assert(!t.status.needs_off); /* OFF lease renewal stays ready. */
        for (uint32_t i=0U;i<=110U;++i)
        {
            in=Input(base+2U+i,3U,true); BenchTrialStep(&t,&in,base+2U+i);
            if (i<40U) assert(t.status.mask==7U && t.status.rpm[0]==200.f);
            else if (i<80U) assert(t.status.mask==3U && t.status.rpm[0]==600.f);
            else assert(t.status.mask==0U);
            if (i>=100U) assert(t.status.state==TRIAL_DONE && t.status.needs_off);
        }
        in=Input(base+113U,4U,true); BenchTrialStep(&t,&in,base+113U); assert(!t.status.mask);
    }
    const uint32_t expected[]={TRIAL_LEASE,TRIAL_FEEDBACK,TRIAL_HOT,TRIAL_CONTROLLER,TRIAL_TIMING,TRIAL_ABORT,TRIAL_FEEDBACK,TRIAL_TRANSACTION};
    for (unsigned n=0U;n<8U;++n)
    {
        assert(BenchTrialInit(&t,&c,p,3U)); BenchTrialInput_s in=Input(0U,1U,false);
        BenchTrialStep(&t,&in,0U); in=Input(1U,2U,true); BenchTrialStep(&t,&in,1U); assert(t.status.mask==7U);
        in=Input(2U,2U,true); uint32_t now=2U;
        switch(n)
        {
        case 0: in.lease_valid=false; break;
        case 1: in.feedback_ms[1]=UINT32_MAX-30U; break;
        case 2: in.temperature_c[2]=70.f; break;
        case 3: in.controller_fault=1U; break;
        case 4: now=20U; in=Input(now,2U,true); break;
        case 5: in.abort=true; break;
        case 6: in.rpm[0]=NAN; break;
        default: in.request_id=3U; break;
        }
        BenchTrialStep(&t,&in,now); assert(t.status.fault & expected[n]); assert(!t.status.mask);
        in=Input(now+1U,4U,true); BenchTrialStep(&t,&in,now+1U); assert(!t.status.mask);
        in=Input(now+2U,5U,false); in.enabled_mask=7U; BenchTrialStep(&t,&in,now+2U); assert(t.status.needs_off);
        in=Input(now+3U,5U,false); BenchTrialStep(&t,&in,now+3U); assert(t.status.needs_off);
        in=Input(now+4U,6U,false); BenchTrialStep(&t,&in,now+4U); assert(!t.status.needs_off);
        in=Input(now+5U,7U,true); BenchTrialStep(&t,&in,now+5U); assert(t.status.mask==7U);
    }
    puts("bounded trial: 8 independent abort/fault classes, immutable plan, duration, wrap and explicit OFF/restart passed");
}
