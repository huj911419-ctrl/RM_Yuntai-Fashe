#include "friction_recorder.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
int main(void)
{
    FrictionRecorder_s r;
    FrictionRecorderInit(&r);
    FrictionRecordSample_s s={0}, out;
    s.wheel[0].flags=FR_RECORD_VALID;
    s.wheel[0].feedback_ms=0U;
    FrictionRecorderPush(&r,&s,2U); /* Unhealthy boot must not freeze history. */
    assert(!r.info.triggered && r.info.next==2U);
    assert(FrictionRecorderRead(&r,1U,&out));
    assert((out.wheel[0].flags & 7U)==7U);
    FrictionRecorderPush(&r,&s,0U); assert(r.info.next==2U);
    ++s.time_ms; s.wheel[1].measured_rpm=NAN;
    FrictionRecorderPush(&r,&s,0U);
    assert(FrictionRecorderRead(&r,2U,&out));
    assert(!(out.wheel[0].flags & FR_RECORD_RX_CHANGED));
    assert(!(out.wheel[1].flags & FR_RECORD_FINITE));
    r.info.armed=true;
    FrictionRecorderPush(&r,&s,4U); /* Fault captured even in the same ms. */
    assert(r.info.triggered && r.info.trigger_sequence==3U);
    for (unsigned i=0;i<FRICTION_RECORD_POST;++i) { ++s.time_ms; FrictionRecorderPush(&r,&s,4U); }
    assert(r.info.frozen && r.info.post_remaining==0U);
    uint32_t next=r.info.next;
    ++s.time_ms; FrictionRecorderPush(&r,&s,0U); assert(r.info.next==next);
    r.info.pending=true; FrictionRecorderFreeze(&r); assert(!r.info.pending && !r.info.manual);
    FrictionRecorderInit(&r);
    for (unsigned i=0;i<300U;++i)
    {
        s.time_ms=UINT32_MAX-200U+i;
        FrictionRecorderPush(&r,&s,0U);
    }
    assert(r.info.count==256U && r.info.first==45U && r.info.overwritten==44U);
    assert(!FrictionRecorderRead(&r,44U,&out) && FrictionRecorderRead(&r,45U,&out));
    FrictionRecorderFreeze(&r); assert(r.info.frozen && r.info.manual);
    FrictionRecorderInit(&r); r.info.next=UINT32_MAX;
    FrictionRecorderPush(&r,&s,0U); assert(r.info.frozen);
    printf("friction recorder: %zu bytes, 256 entries, 64 post-fault samples; wrap/overwrite/freeze/finite/freshness passed\n",sizeof(r));
    return 0;
}
