#include "fixture.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static ShotSpeedResult_s Event(uint32_t id,uint32_t start)
{
    return (ShotSpeedResult_s){.sequence=id,.calibration_id=1U,.clock_id=1U,
        .first_us=start,.second_us=start+12500U,.reported_us=start+12500U,
        .transit_us=12500U,.speed_m_s=16.0f,.reason=SHOT_SPEED_VALID};
}
static void Begin(ShotTracker_s *s)
{
    ShotTrackerConfig_s c=TrackerFixture(); assert(ShotTrackerInit(s,&c));
    assert(ShotTrackerOff(s,1U,0U)); assert(ShotTrackerReserve(s,2U,100U));
}
int main(void)
{
    ShotTracker_s s; ShotTrackerConfig_s c=TrackerFixture(), bad=c;
    bad.policy_confirmed=false; assert(!ShotTrackerInit(&s,&bad)); assert(!ShotTrackerReserve(&s,1U,0U));
    assert(ShotTrackerInit(&s,&c)); assert(!ShotTrackerReserve(&s,1U,0U));
    assert(s.needs_off); assert(!ShotTrackerOff(&s,1U,0U));
    Begin(&s); ShotSpeedResult_s e=Event(1U,200U);
    assert(ShotTrackerObserve(&s,&e,12700U)); assert(s.confirmed_passages==0U);
    assert(ShotTrackerIndex(&s,2U,13000U)); assert(s.confirmed_passages==1U && !s.active);
    assert(!ShotTrackerObserve(&s,&e,13001U)); assert(s.needs_off);
    assert(ShotTrackerOff(&s,3U,14000U)); assert(ShotTrackerReserve(&s,4U,15000U));
    assert(ShotTrackerIndex(&s,4U,16000U));
    e=Event(2U,17000U); assert(ShotTrackerObserve(&s,&e,29500U));
    assert(s.confirmed_passages==2U && s.reservations==2U);
    assert(ShotTrackerReserve(&s,5U,30000U)); assert(ShotTrackerIndex(&s,5U,40000U));
    ShotTrackerPoll(&s,1030001U); assert(s.faults&SHOT_TRACK_TIMEOUT); assert(s.unconfirmed==1U);
    e=Event(3U,1031000U); assert(!ShotTrackerObserve(&s,&e,1043500U));
    assert(s.unexpected==1U && s.confirmed_passages==2U);
    assert(!ShotTrackerReserve(&s,6U,1044000U)); assert(ShotTrackerOff(&s,7U,1045000U));
    assert(s.reservations==3U && s.unconfirmed==1U); /* No refund on OFF. */
    Begin(&s); assert(!ShotTrackerReserve(&s,3U,200U)); assert(s.faults&SHOT_TRACK_BUSY);
    assert(s.unconfirmed==1U); assert(!ShotTrackerReserve(&s,3U,300U));
    Begin(&s); assert(!ShotTrackerIndex(&s,3U,200U)); assert(s.needs_off);
    Begin(&s); e=Event(1U,0U); assert(!ShotTrackerObserve(&s,&e,12500U));
    Begin(&s); e=Event(1U,200U); assert(!ShotTrackerObserve(&s,&e,1000U));
    Begin(&s); e=Event(1U,200U); e.clock_id=2U; assert(!ShotTrackerObserve(&s,&e,12700U));
    Begin(&s); e=Event(1U,200U); e.speed_m_s=NAN; assert(!ShotTrackerObserve(&s,&e,12700U));
    Begin(&s); e=Event(1U,200U); e.reason=SHOT_SPEED_INPUT_LOSS; assert(!ShotTrackerObserve(&s,&e,12700U));
    Begin(&s); e=Event(2U,200U); assert(!ShotTrackerObserve(&s,&e,12700U));
    assert(s.needs_off && s.confirmed_passages==0U); /* A missing result may hide a sensor fault. */
    assert(ShotTrackerOff(&s,3U,13000U)); assert(ShotTrackerReserve(&s,4U,14000U));
    e=Event(3U,15000U); assert(ShotTrackerObserve(&s,&e,27500U));
    assert(ShotTrackerIndex(&s,4U,28000U)); assert(s.confirmed_passages==1U);
    Begin(&s); assert(!ShotTrackerOff(&s,3U,99U)); assert(!s.configured);
    assert(!ShotTrackerOff(&s,4U,300U));
    assert(ShotTrackerInit(&s,&c)); assert(ShotTrackerOff(&s,1U,UINT32_MAX-1000U));
    assert(ShotTrackerReserve(&s,2U,UINT32_MAX-100U)); e=Event(1U,UINT32_MAX-50U);
    assert(ShotTrackerObserve(&s,&e,12449U)); assert(ShotTrackerIndex(&s,2U,13000U));
    assert(s.confirmed_passages==1U);
    c.confirmation_timeout_us=0x7fffffffU;
    assert(ShotTrackerInit(&s,&c)); assert(ShotTrackerOff(&s,1U,0U));
    assert(ShotTrackerReserve(&s,2U,0U));
    e=Event(1U,2000000000U); e.second_us=e.reported_us=4000000000U; e.transit_us=2000000000U;
    assert(!ShotTrackerObserve(&s,&e,1U)); /* Two large spans cannot disguise future captures as a wrap. */
    puts("Shot observer: timeout, replay, busy, stale/future, sensor loss, clock wrap and explicit OFF passed");
    return 0;
}
