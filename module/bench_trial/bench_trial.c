#include "bench_trial.h"
#include <math.h>
#include <stddef.h>
#include <string.h>
static bool Interval(uint32_t x) { return x>0U && x<0x80000000U; }
static void Stop(BenchTrial_s *s, uint32_t fault)
{
    s->status.mask=0U; memset(s->status.rpm,0,sizeof(s->status.rpm));
    s->status.needs_off=true; s->status.fault|=fault;
    if (fault) s->status.state=TRIAL_FAULT;
}
bool BenchTrialInit(BenchTrial_s *s,const BenchTrialConfig_s *c,const BenchTrialStage_s *p,unsigned count)
{
    if (s==NULL) return false;
    memset(s,0,sizeof(*s)); Stop(s,TRIAL_CONFIG);
    if (c==NULL || p==NULL || !c->policy_confirmed || count==0U || count>BENCH_TRIAL_STAGES ||
        !c->required_mask || c->required_mask>7U || !isfinite(c->max_abs_rpm) || c->max_abs_rpm<=0.f ||
        !isfinite(c->max_temperature_c) || c->max_temperature_c<=0.f ||
        !Interval(c->max_duration_ms) || !Interval(c->max_step_ms) || !Interval(c->feedback_timeout_ms) ||
        !Interval(c->lease_timeout_ms)) return false;
    uint32_t total=0U;
    for (unsigned n=0U;n<count;++n)
    {
        if (p[n].duration_ms<c->max_step_ms || p[n].duration_ms>c->max_duration_ms-total ||
            (p[n].mask & ~c->required_mask)) return false;
        total+=p[n].duration_ms;
        for (unsigned i=0U;i<3U;++i)
            if (!isfinite(p[n].rpm[i]) || fabsf(p[n].rpm[i])>c->max_abs_rpm ||
                (!(p[n].mask & (1U<<i)) && p[n].rpm[i]!=0.f)) return false;
    }
    s->config=*c; memcpy(s->stages,p,count*sizeof(*p)); s->count=(uint8_t)count;
    s->total_ms=total; s->configured=true; s->status.fault=0U; s->status.state=TRIAL_IDLE;
    return true;
}
void BenchTrialStep(BenchTrial_s *s,const BenchTrialInput_s *in,uint32_t now)
{
    if (s==NULL) return;
    if (!s->configured) { Stop(s,TRIAL_CONFIG); return; }
    uint32_t bad=0U;
    if (s->have_time && now-s->last_ms>s->config.max_step_ms) bad|=TRIAL_TIMING;
    s->last_ms=now; s->have_time=true;
    if (in==NULL) { Stop(s,bad|TRIAL_LEASE|TRIAL_FEEDBACK); return; }
    bool fresh_id=!s->have_id || (in->request_id!=s->last_id && in->request_id-s->last_id<0x80000000U);
    if (s->have_id && ((in->request_id!=s->last_id && !fresh_id) ||
        (in->request_id==s->last_id && in->requested!=s->last_requested))) bad|=TRIAL_TRANSACTION;
    if (fresh_id) { s->have_id=true; s->last_id=in->request_id; s->last_requested=in->requested; }
    if (!in->lease_valid || now-in->lease_ms>s->config.lease_timeout_ms) bad|=TRIAL_LEASE;
    if (in->abort) bad|=TRIAL_ABORT;
    if (in->controller_fault) bad|=TRIAL_CONTROLLER;
    if (in->enabled_mask & ~s->config.required_mask) bad|=TRIAL_CONTROLLER;
    for (unsigned i=0U;i<3U;++i) if (s->config.required_mask & (1U<<i))
    {
        if (!(in->valid_mask & (1U<<i)) || now-in->feedback_ms[i]>s->config.feedback_timeout_ms ||
            !isfinite(in->rpm[i]) || !isfinite(in->temperature_c[i])) bad|=TRIAL_FEEDBACK;
        if (in->temperature_c[i]>=s->config.max_temperature_c) bad|=TRIAL_HOT;
    }
    if (bad) { Stop(s,bad); return; }
    if (!in->requested)
    {
        bool was_ready=s->status.state==TRIAL_IDLE && !s->status.needs_off;
        Stop(s,0U);
        if ((fresh_id || was_ready) && !in->enabled_mask)
        {
            s->status=(BenchTrialStatus_s){.state=TRIAL_IDLE};
        }
        return;
    }
    if (s->status.needs_off) { Stop(s,0U); return; }
    if (s->status.state==TRIAL_IDLE)
    {
        if (!fresh_id || in->enabled_mask) { Stop(s,TRIAL_TRANSACTION); return; }
        s->started_ms=s->stage_ms=now; s->status.state=TRIAL_RUNNING; s->status.stage=0U;
    }
    else if (fresh_id) { Stop(s,TRIAL_TRANSACTION); return; } /* A new RUN cannot restart a live plan. */
    s->status.elapsed_ms=now-s->started_ms;
    if (s->status.elapsed_ms>=s->total_ms)
    { s->status.state=TRIAL_DONE; Stop(s,0U); return; }
    while (now-s->stage_ms>=s->stages[s->status.stage].duration_ms)
    {
        s->stage_ms+=s->stages[s->status.stage].duration_ms; ++s->status.stage;
    }
    s->status.stage_elapsed_ms=now-s->stage_ms;
    s->status.mask=s->stages[s->status.stage].mask;
    memcpy(s->status.rpm,s->stages[s->status.stage].rpm,sizeof(s->status.rpm));
}
