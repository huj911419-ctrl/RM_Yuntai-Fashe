#include "fixture.h"
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
int main(void)
{
    ShotSpeed_s s;
    ShotSpeedConfig_s c=SpeedFixture(), bad=c;
    assert(!ShotSpeedInit(&s,NULL)); assert(!ShotSpeedEdge(&s,1U,0U));
    bad.geometry_confirmed=false; assert(!ShotSpeedInit(&s,&bad));
    bad=c; bad.timer_confirmed=false; assert(!ShotSpeedInit(&s,&bad));
    bad=c; bad.distance_m=NAN; assert(!ShotSpeedInit(&s,&bad));
    bad=c; bad.distance_m=FLT_MAX; assert(!ShotSpeedInit(&s,&bad));
    bad=c; bad.debounce_us=bad.min_transit_us; assert(!ShotSpeedInit(&s,&bad));
    bad=c; bad.clock_id=0U; assert(!ShotSpeedInit(&s,&bad));
    bad=c; bad.max_transit_us=0x80000000U; assert(!ShotSpeedInit(&s,&bad));
    assert(ShotSpeedInit(&s,&c));
    assert(!ShotSpeedEdge(&s,1U,100U));
    assert(!ShotSpeedEdge(&s,1U,120U)); assert(s.bounces==1U);
    assert(ShotSpeedEdge(&s,2U,12600U));
    assert(s.result.reason==SHOT_SPEED_VALID && s.result.transit_us==12500U);
    assert(fabsf(s.result.speed_m_s-16.0f)<1e-5f);
    assert(ShotSpeedEdge(&s,1U,13000U)); assert(s.result.reason==SHOT_SPEED_OVERLAP);
    assert(!ShotSpeedEdge(&s,1U,20000U));
    assert(ShotSpeedEdge(&s,1U,21000U)); assert(s.result.reason==SHOT_SPEED_OVERLAP);
    assert(ShotSpeedEdge(&s,2U,23000U)); assert(s.result.reason==SHOT_SPEED_ORPHAN);
    assert(!ShotSpeedEdge(&s,1U,25000U));
    assert(ShotSpeedEdge(&s,2U,25999U)); assert(s.result.reason==SHOT_SPEED_RANGE);
    assert(!ShotSpeedEdge(&s,1U,28000U));
    assert(!ShotSpeedPoll(&s,78000U)); /* Inclusive maximum transit. */
    assert(ShotSpeedPoll(&s,78001U)); assert(s.result.reason==SHOT_SPEED_TIMEOUT);
    assert(s.result.speed_m_s==0.0f);
    assert(ShotSpeedEdge(&s,2U,80000U)); assert(s.result.reason==SHOT_SPEED_ORPHAN);
    assert(!ShotSpeedEdge(&s,1U,82000U));
    assert(ShotSpeedInputLost(&s,83000U)); assert(s.result.reason==SHOT_SPEED_INPUT_LOSS);
    assert(ShotSpeedEdge(&s,2U,95000U)); assert(s.result.reason==SHOT_SPEED_ORPHAN);
    assert(ShotSpeedEdge(&s,3U,97000U)); assert(s.result.reason==SHOT_SPEED_INPUT_LOSS);
    assert(ShotSpeedPoll(&s,96000U)); assert(s.result.reason==SHOT_SPEED_TIME);
    assert(!s.configured && !ShotSpeedEdge(&s,1U,99000U));
    assert(ShotSpeedInit(&s,&c));
    assert(!ShotSpeedEdge(&s,1U,UINT32_MAX-100U));
    assert(ShotSpeedEdge(&s,2U,12399U));
    assert(s.result.reason==SHOT_SPEED_VALID && s.result.transit_us==12500U);
    double max_error=0.0; unsigned samples=0U;
    for (uint32_t transit=c.min_transit_us;transit<=c.max_transit_us;transit+=137U)
    {
        assert(ShotSpeedInit(&s,&c));
        uint32_t start=UINT32_MAX-transit/2U;
        assert(!ShotSpeedEdge(&s,1U,start)); assert(ShotSpeedEdge(&s,2U,start+transit));
        assert(s.result.reason==SHOT_SPEED_VALID);
        double error=fabs(s.result.speed_m_s-(double)c.distance_m*1e6/transit);
        if (error>max_error) max_error=error;
        ++samples;
    }
    assert(max_error<0.00002);
    s.result.sequence=UINT32_MAX;
    assert(!ShotSpeedInputLost(&s,100000U) && !s.configured);
    printf("Synthetic timing sweep: %u pairs; maximum numeric error %.9g m/s (not sensor accuracy)\n",samples,max_error);
    return 0;
}
