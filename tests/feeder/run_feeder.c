/* Deterministic model sweep: assumed SI parameters only. Optional JSON output. */
#include "virtual_feeder.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
int main(int argc, char **argv)
{
    FILE *out=stdout;
    if (argc==2) { out=fopen(argv[1],"w"); if (out==NULL) return 2; }
    fprintf(out,"{\"assumed_model_not_motor_measurements\":true,\"scenarios\":[\n");
    unsigned scenario=0U;
    for (unsigned disturbed=0U;disturbed<2U;++disturbed)
    for (unsigned load=0U;load<3U;++load)
    for (unsigned inertia=0U;inertia<2U;++inertia)
    for (unsigned continuous=0U;continuous<2U;++continuous)
    {
        FeederConfig_s c=FeederAssumedConfig(); FeederControl_s f;
        VirtualFeeder_s plant=FeederAssumedPlant();
        plant.inertia*=inertia?2.0:1.0; plant.load=load*.02;
        FeederRequest_s r={.mode=FEEDER_OFF,.id=1U};
        FeederFeedback_s b={.valid=true,.temperature_c=25,.reference_id=1U};
        assert(FeederControlInit(&f,&c)); FeederControlStep(&f,&r,&b,0U);
        r.mode=continuous?FEEDER_CONTINUOUS:FEEDER_SINGLE; r.id=2U; r.authorized=true;
        FeederFeedback_s history[4]={b,b,b,b};
        unsigned active=0U,saturated=0U,first_done=0U; double error_sum=0.,peak=0.;
        for (unsigned t=2U;t<=6000U;t+=2U)
        {
            unsigned slot=(t/2U)%4U;
            history[slot]=(FeederFeedback_s){.valid=true,.temperature_c=25,.reference_id=1U,.received_ms=t,
                .angle_rad=plant.angle+(disturbed?.001*sin(t*.17):0.),
                .rate_rad_s=(float)(plant.rate+(disturbed?.005*sin(t*.11):0.))};
            if (!disturbed || (t/2U)%7U!=0U) b=history[(slot+(disturbed?1U:0U))%4U];
            r.received_ms=t;
            FeederControlStep(&f,&r,&b,t);
            assert(f.status.fault==0U);
            if (f.status.enabled)
            {
                double e=f.status.target_rad-plant.angle;
                error_sum+=e*e; peak=fmax(peak,fabs(e)); ++active;
                saturated+=f.status.saturated?1U:0U;
            }
            if (!first_done && f.status.completed_indexes) first_done=t;
            VirtualFeederTick(&plant,f.status.enabled?f.status.effort:0.f,.002);
        }
        assert(first_done>0U && active>0U);
        assert(continuous?f.status.completed_indexes>=3U:f.status.completed_indexes==1U);
        fprintf(out,"%s{\"delay_noise_drop\":%u,\"inertia_kg_m2\":%.5f,\"load_nm\":%.3f,\"continuous\":%u,\"indexes\":%u,\"first_index_ms\":%u,\"active_rmse_rad\":%.6f,\"peak_error_rad\":%.6f,\"saturation_ratio\":%.6f}",
            scenario++?",\n":"",disturbed,plant.inertia,plant.load,continuous,f.status.completed_indexes,first_done,sqrt(error_sum/active),peak,(double)saturated/active);
    }
    fprintf(out,"\n]}\n"); if(out!=stdout) fclose(out);
    return 0;
}
