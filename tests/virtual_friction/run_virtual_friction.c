/* Production task/controller/CAN adapter with a bounded OFFLINE trial producer. */
#include "bench_trial.h"
#include "friction.h"
#include "virtual_friction.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
typedef struct
{
    double sum_sq,peak,overshoot;
    uint32_t samples,saturated,response_ms,settling_ms,band_since;
    bool responded,in_band,settled;
} Metrics_s;
static unsigned Number(const char *s,unsigned lo,unsigned hi)
{
    char *end; unsigned long x=strtoul(s,&end,10);
    if (!*s || *end || x<lo || x>hi) { fputs("invalid virtual scenario argument\n",stderr); exit(2); }
    return (unsigned)x;
}
int main(int argc,char **argv)
{
    if (argc!=4 && argc!=5) { fputs("usage: friction_virtual TUNING[0..2] INERTIA[1..2] SCENARIO[0..9] [new-trace.csv]\n",stderr); return 2; }
    unsigned tuning=Number(argv[1],0U,2U),inertia=Number(argv[2],1U,2U),scenario=Number(argv[3],0U,9U);
    FILE *trace=NULL;
    if (argc==5) { trace=fopen(argv[4],"wx"); if(trace==NULL) return 2; }
    if(trace) fputs("time_ms,stage,requested,enabled,trial_fault,control_fault,reference1_rpm,rpm1,truth1_rpm,output1_raw,command1_raw,reference2_rpm,rpm2,truth2_rpm,output2_raw,command2_raw,reference3_rpm,rpm3,truth3_rpm,output3_raw,command3_raw\n",trace);
    VirtualFrictionInit(inertia,scenario==8U);
    assert(FrictionInit()); assert(FrictionSelectSource(FRICTION_SOURCE_RTT)==FRICTION_SUBMIT_ACCEPTED);
    Friction_Telemetry_s telemetry; FrictionGetTelemetry(&telemetry);
    static const float kp[]={.5f,.8f,1.2f},ki[]={.1f,.3f,.6f},ramp[]={500.f,1000.f,2000.f};
    for (unsigned i=0U;i<3U;++i) { telemetry.tuning.motor[i].kp=kp[tuning]; telemetry.tuning.motor[i].ki=ki[tuning]; }
    telemetry.tuning.ramp_rpm_s=ramp[tuning];
    assert(FrictionQueueTuning(&telemetry.tuning,1U,0U)==FRICTION_TUNE_QUEUED);
    BenchTrialStage_s plan[]={ {.rpm={1000.f,1000.f,1000.f},.duration_ms=3500U,.mask=7U},
        {.rpm={3000.f,3000.f,3000.f},.duration_ms=4500U,.mask=7U},
        {.rpm={1000.f,1000.f,1000.f},.duration_ms=3500U,.mask=7U},{.duration_ms=500U} };
    BenchTrialConfig_s config={.max_abs_rpm=3500.f,.max_temperature_c=70.f,.max_duration_ms=15000U,
        .max_step_ms=5U,.feedback_timeout_ms=25U,.lease_timeout_ms=30U,.required_mask=7U,.policy_confirmed=true};
    BenchTrial_s trial; assert(BenchTrialInit(&trial,&config,plan,4U));
    Metrics_s m[3][3]={0};
    uint32_t fault_ms=0U,control_faults=0U,control_cycle_anomalies=0U;
    for (uint32_t now=0U;now<=12500U;++now)
    {
        VirtualFrictionInputs(now,scenario);
        if (scenario==4U && now>=1500U && now<1510U) { VirtualFrictionTick(); continue; }
        FrictionGetTelemetry(&telemetry);
        BenchTrialInput_s in={.lease_ms=now,.request_id=now<100U?1U:2U,.lease_valid=true,.requested=now>=100U,
            .enabled_mask=telemetry.status.enabled_mask,.controller_fault=telemetry.status.fault};
        for (unsigned i=0U;i<3U;++i)
        {
            assert(isfinite(telemetry.i[i]) && fabsf(telemetry.i[i])<=1500.f);
            in.rpm[i]=telemetry.status.feedback[i].rpm; in.temperature_c[i]=telemetry.status.feedback[i].temperature_c;
            in.feedback_ms[i]=telemetry.status.feedback[i].last_rx_ms;
            if (telemetry.status.feedback[i].valid) in.valid_mask|=1U<<i;
        }
        /* Initial preflight reads fresh driver feedback via one stopped owner step. */
        if (now<20U) { Friction_Command_s off={0}; FrictionSubmit(&off); FrictionTask(); VirtualFrictionTick(); continue; }
        if (scenario==5U && now>=1500U && now<1600U) in.lease_valid=false;
        if (scenario==6U && now==1500U) in.abort=true;
        if (scenario==7U && now==1500U) in.rpm[1]=NAN;
        BenchTrialStep(&trial,&in,now);
        Friction_Command_s command={.enable_mask=trial.status.mask};
        for (unsigned i=0U;i<3U;++i) command.target_rpm[i]=trial.status.rpm[i];
        FrictionSubmit(&command); FrictionTask(); FrictionGetTelemetry(&telemetry);
        if (now==1000U) assert(trial.status.state==TRIAL_RUNNING && telemetry.status.enabled_mask==7U);
        control_faults|=telemetry.status.fault;
        if (telemetry.status.step_ms>5U) ++control_cycle_anomalies;
        if (trial.status.fault && !fault_ms) fault_ms=now;
        if (fault_ms) assert(!telemetry.status.enabled_mask); /* recovery never restarts the trial */
        unsigned stage=trial.status.stage;
        if(trace) fprintf(trace,"%u,%u,%u,%u,%u,%u",now,stage,command.enable_mask,telemetry.status.enabled_mask,trial.status.fault,telemetry.status.fault);
        for (unsigned i=0U;i<3U;++i)
        {
            double actual=vf_wheel[i].rate_rad_s*60./6.283185307179586*(i==1U?-1.:1.);
            if(trace) fprintf(trace,",%.6f,%.6f,%.6f,%.6f,%.0f",telemetry.status.reference_rpm[i],telemetry.status.feedback[i].rpm,actual,telemetry.output[i],vf_wheel[i].raw_command*(i==1U?-1.:1.));
            if (trial.status.state==TRIAL_RUNNING && stage<3U && telemetry.status.enabled_mask==7U)
            {
                Metrics_s *a=&m[stage][i]; double error=telemetry.status.reference_rpm[i]-actual;
                a->sum_sq+=error*error; a->peak=fmax(a->peak,fabs(error)); ++a->samples;
                a->saturated+=fabs(telemetry.output[i])>=1499.f;
                double target=plan[stage].rpm[i],from=stage==0U?0.:plan[stage-1U].rpm[i];
                double direction=target>from?1.:-1.,progress=(actual-from)/(target-from);
                a->overshoot=fmax(a->overshoot,(actual-target)*direction);
                if (!a->responded && progress>=.9) { a->responded=true; a->response_ms=trial.status.stage_elapsed_ms; }
                bool band=fabs(actual-target)<=fmax(10.,fabs(target)*.02) && fabs(telemetry.status.reference_rpm[i]-target)<=1.;
                if (!band) { a->in_band=false; a->settled=false; }
                else
                {
                    if (!a->in_band) { a->in_band=true; a->band_since=trial.status.stage_elapsed_ms; }
                    if (trial.status.stage_elapsed_ms-a->band_since>=200U)
                    { a->settled=true; a->settling_ms=a->band_since; }
                }
            }
        }
        if(trace) fputc('\n',trace);
        VirtualFrictionTick();
    }
    if (scenario==0U || scenario==8U || scenario==9U) assert(trial.status.state==TRIAL_DONE && !trial.status.fault);
    else assert(fault_ms>0U && fault_ms<=1530U && trial.status.state==TRIAL_FAULT);
    if (scenario==9U) assert(m[1][0].saturated>m[1][0].samples/2U);
    if(trace && fclose(trace)!=0) return 2;
    printf("{\"assumed_model_not_measured\":true,\"tuning\":%u,\"inertia_factor\":%u,\"scenario\":%u,\"kp\":%.4f,\"ki\":%.4f,\"ramp_rpm_s\":%.1f,\"trial_fault\":%u,\"fault_ms\":%u,\"controller_faults\":%u,\"control_cycle_anomalies\":%u,\"final_enabled\":%u,\"stages\":[",tuning,inertia,scenario,kp[tuning],ki[tuning],ramp[tuning],trial.status.fault,fault_ms,control_faults,control_cycle_anomalies,telemetry.status.enabled_mask);
    for (unsigned n=0U;n<3U;++n) for (unsigned i=0U;i<3U;++i)
    {
        Metrics_s *a=&m[n][i];
        printf("%s{\"stage\":%u,\"wheel\":%u,\"samples\":%u,",(n||i)?",":"",n,i+1U,a->samples);
        if(a->samples) printf("\"rmse_rpm\":%.6f,\"peak_rpm\":%.6f,\"overshoot_rpm\":%.6f,\"saturation_ratio\":%.6f,",sqrt(a->sum_sq/a->samples),a->peak,a->overshoot,(double)a->saturated/a->samples);
        else printf("\"rmse_rpm\":null,\"peak_rpm\":null,\"overshoot_rpm\":null,\"saturation_ratio\":null,");
        printf("\"response_ms\":");
        if(a->responded) printf("%u",a->response_ms); else printf("null");
        printf(",\"settling_ms\":"); if(a->settled) printf("%u",a->settling_ms); else printf("null"); printf("}");
    }
    puts("]}"); return 0;
}
