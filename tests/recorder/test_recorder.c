#include "control_recorder.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static ControlRecorder_s recorder;
int main(void)
{
    ControlRecorderInit(&recorder);
    ControlRecordSample_s s = {.flags = CONTROL_RECORD_VALID}, out;
    assert(!ControlRecorderRead(&recorder, 0U, &out));
    for (unsigned i = 0; i < 3000U; ++i) { s.time_ms = i; ControlRecorderPush(&recorder, &s, 0U); }
    assert(recorder.info.count == 256U && recorder.info.overwritten == 44U);
    assert(!ControlRecorderRead(&recorder, 44U, &out));
    assert(ControlRecorderRead(&recorder, 45U, &out) && out.time_ms == 440U);
    s.time_ms = 2999U; s.axis[1].torque_nm = NAN;
    ControlRecorderPush(&recorder, &s, 4U);
    assert(recorder.info.trigger_sequence == 301U);
    assert(ControlRecorderRead(&recorder, 301U, &out) && !(out.flags & CONTROL_RECORD_FINITE));
    for (unsigned i = 0U; i < 200U; ++i) { ++s.time_ms; ControlRecorderPush(&recorder, &s, 0U); }
    assert(recorder.info.frozen && recorder.info.next == 318U);
    ControlRecordInfo_s info = recorder.info;
    s.time_ms += 1000; ControlRecorderPush(&recorder, &s, 0U);
    assert(recorder.info.next == info.next);
    ControlRecorderInit(&recorder);
    s.time_ms = UINT32_MAX - 5U; ControlRecorderPush(&recorder, &s, 0U);
    s.time_ms = 4U; ControlRecorderPush(&recorder, &s, 0U);
    assert(recorder.info.count == 2U);
    puts("PASS recorder: bounded history, decimation, immediate fault, post capture, wrap, invalid data, frozen recovery");
}
