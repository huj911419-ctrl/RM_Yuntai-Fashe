#include "fixture.h"
#include "virtual_feeder.h"
#include <assert.h>
#include <stdio.h>
int main(int argc,char **argv)
{
    ShotSpeed_s speed; ShotSpeedConfig_s sc=SpeedFixture();
    ShotTracker_s tracker; ShotTrackerConfig_s tc=TrackerFixture();
    FeederControl_s feeder; FeederConfig_s fc=FeederAssumedConfig();
    VirtualFeeder_s motor=FeederAssumedPlant();
    assert(ShotSpeedInit(&speed,&sc)); assert(ShotTrackerInit(&tracker,&tc));
    assert(FeederControlInit(&feeder,&fc)); assert(ShotTrackerOff(&tracker,1U,0U));
    unsigned previous_indexes=0U,events=0U; uint32_t first_gate=0U,second_gate=0U;
    for (uint32_t ms=0U;ms<6000U;++ms)
    {
        uint32_t id=ms<10U?1U:(ms<2000U?2U:(ms<4000U?3U:4U));
        if (ms==10U || ms==2000U || ms==4000U) assert(ShotTrackerReserve(&tracker,id,ms*1000U));
        FeederFeedback_s feedback={.valid=true,.reference_id=1U,.received_ms=ms,
            .angle_rad=motor.angle,.rate_rad_s=(float)motor.rate,.temperature_c=25.f};
        FeederRequest_s request={.id=id,.received_ms=ms,.mode=ms<10U?FEEDER_OFF:FEEDER_SINGLE,.authorized=true};
        FeederControlStep(&feeder,&request,&feedback,ms); assert(feeder.status.fault==0U);
        if (feeder.status.completed_indexes!=previous_indexes)
        {
            previous_indexes=feeder.status.completed_indexes;
            assert(ShotTrackerIndex(&tracker,id,ms*1000U));
            first_gate=ms*1000U+2000U; second_gate=first_gate+12500U;
        }
        uint32_t now=ms*1000U;
        if (first_gate!=0U && first_gate<=now)
        { assert(!ShotSpeedEdge(&speed,1U,first_gate)); first_gate=0U; }
        if (second_gate!=0U && second_gate<=now)
        {
            assert(ShotSpeedEdge(&speed,2U,second_gate)); assert(speed.result.reason==SHOT_SPEED_VALID);
            assert(ShotTrackerObserve(&tracker,&speed.result,now)); ++events; second_gate=0U;
        }
        assert(!ShotSpeedPoll(&speed,now)); ShotTrackerPoll(&tracker,now);
        VirtualFeederTick(&motor,feeder.status.effort,0.001);
    }
    assert(previous_indexes==3U && events==3U && tracker.confirmed_passages==3U && tracker.faults==0U);
    FILE *output=stdout;
    if (argc==2) { output=fopen(argv[1],"w"); assert(output!=NULL); }
    fprintf(output,"{\"assumed_model\":true,\"hardware_validated\":false,\"mechanical_indexes\":%u,"
        "\"optical_pairs\":%u,\"correlated_passages\":%lu,\"transit_us\":%lu,\"speed_m_s\":%.6f}\n",
        previous_indexes,events,(unsigned long)tracker.confirmed_passages,
        (unsigned long)speed.result.transit_us,(double)speed.result.speed_m_s);
    if (output!=stdout) assert(fclose(output)==0);
    return 0;
}
