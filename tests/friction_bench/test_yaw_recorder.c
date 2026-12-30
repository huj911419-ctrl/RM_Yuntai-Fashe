/* Host unit test for pure-C11 YawRecorder (500 Hz read-only ring buffer). */
#include "yaw_recorder.h"
#include <assert.h>
#include <stdio.h>

static YawRecSample_s MakeSample(uint32_t t_ms, int16_t ch0, uint8_t flags)
{
    return (YawRecSample_s){
        .t_ms = t_ms,
        .ht_fb_cnt = t_ms / 2U,
        .y_ref_mrad = (int32_t)t_ms,
        .y_imu_mrad = (int32_t)t_ms - 5,
        .y_mech_mrad = (int32_t)t_ms + 100,
        .ch0_milli = ch0,
        .y_wrate_mrad_s = 123,
        .y_jvel_mrad_s = 120,
        .y_vcmd_mrad_s = 100,
        .y_vref_mrad_s = 95,
        .ht_fb_age_ms = 2U,
        .imu_age_ms = 1U,
        .flags = flags,
        .ht_mode = 28U
    };
}

int main(void)
{
    static YawRecorder_s rec;
    YawRecInfo_s info;
    YawRecSample_s out;

    YawRecorderInit(&rec);
    YawRecorderGetInfo(&rec, &info);
    assert(info.state == YAW_REC_IDLE && info.count == 0U && info.sequence == 0U);
    assert(!YawRecorderRead(&rec, 0U, &out));

    /* Push 2000 samples while IDLE (wraps ring multiple times). */
    for (uint32_t i = 0U; i < 2000U; ++i)
    {
        YawRecSample_s s = MakeSample(i * 2U, 0, YAW_REC_FLAG_EN);
        YawRecorderPush(&rec, &s);
    }
    YawRecorderGetInfo(&rec, &info);
    assert(info.state == YAW_REC_IDLE && info.count == YAW_REC_CAPACITY);
    assert(!YawRecorderRead(&rec, 0U, &out)); /* Not frozen yet. */

    /* Arm move->release trigger. */
    YawRecorderArmRelease(&rec, 150, 65);
    YawRecorderGetInfo(&rec, &info);
    assert(info.state == YAW_REC_ARMED_WAIT_MOVE);

    /* Stick below threshold or disabled must NOT trigger move. */
    YawRecSample_s s = MakeSample(4000U, 200, 0U);
    YawRecorderPush(&rec, &s);
    YawRecorderGetInfo(&rec, &info);
    assert(info.state == YAW_REC_ARMED_WAIT_MOVE);

    s = MakeSample(4002U, 100, YAW_REC_FLAG_EN);
    YawRecorderPush(&rec, &s);
    YawRecorderGetInfo(&rec, &info);
    assert(info.state == YAW_REC_ARMED_WAIT_MOVE);

    /* Enabled deflection >= 150 enters WAIT_RELEASE. */
    for (uint32_t k = 0U; k < 20U; ++k)
    {
        s = MakeSample(4004U + k * 2U, -300, YAW_REC_FLAG_EN);
        YawRecorderPush(&rec, &s);
    }
    YawRecorderGetInfo(&rec, &info);
    assert(info.state == YAW_REC_ARMED_WAIT_RELEASE);

    /* Release triggers capturing YAW_REC_POST_TICKS post samples. */
    const uint32_t trig_ms = 4044U;
    s = MakeSample(trig_ms, 50, YAW_REC_FLAG_EN);
    YawRecorderPush(&rec, &s);
    YawRecorderGetInfo(&rec, &info);
    assert(info.state == YAW_REC_CAPTURING_POST && info.trigger_ms == trig_ms);

    for (uint32_t k = 1U; k <= YAW_REC_POST_TICKS; ++k)
    {
        s = MakeSample(trig_ms + k * 2U, 0, YAW_REC_FLAG_EN);
        YawRecorderPush(&rec, &s);
    }
    YawRecorderGetInfo(&rec, &info);
    assert(info.state == YAW_REC_FROZEN);
    assert(info.count == YAW_REC_CAPACITY);
    assert(info.sequence == 1U);
    assert(info.trigger_ms == trig_ms);
    assert(info.trigger_index == YAW_REC_CAPACITY - 1U - YAW_REC_POST_TICKS);

    /* Verify strict chronological order and exact trigger timestamp alignment. */
    YawRecSample_s prev;
    assert(YawRecorderRead(&rec, 0U, &prev));
    for (uint16_t idx = 1U; idx < info.count; ++idx)
    {
        assert(YawRecorderRead(&rec, idx, &out));
        assert(out.t_ms == prev.t_ms + 2U);
        prev = out;
    }
    assert(YawRecorderRead(&rec, info.trigger_index, &out));
    assert(out.t_ms == trig_ms);
    assert(!YawRecorderRead(&rec, YAW_REC_CAPACITY, &out));

    /* Pushes while FROZEN must be ignored. */
    uint32_t last_t = prev.t_ms;
    s = MakeSample(99999U, 0, YAW_REC_FLAG_EN);
    YawRecorderPush(&rec, &s);
    assert(YawRecorderRead(&rec, YAW_REC_CAPACITY - 1U, &out));
    assert(out.t_ms == last_t);

    /* Re-arm and test FreezeNow. */
    YawRecorderArmRelease(&rec, 150, 65);
    s = MakeSample(10000U, 0, YAW_REC_FLAG_EN);
    YawRecorderPush(&rec, &s);
    YawRecorderFreezeNow(&rec);
    YawRecorderGetInfo(&rec, &info);
    assert(info.state == YAW_REC_FROZEN && info.sequence == 2U && info.trigger_ms == 10000U);
    assert(YawRecorderRead(&rec, info.trigger_index, &out) && out.t_ms == 10000U);

    puts("PASS yaw_recorder: wrap, arm->move->release->post->freeze, chronological read, frozen guard, re-arm");
    return 0;
}
