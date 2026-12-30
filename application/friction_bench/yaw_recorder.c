/** @file yaw_recorder.c
 * @brief Pure-C11 500 Hz read-only ring-buffer recorder for Yaw release diagnosis. */
#include "yaw_recorder.h"

#include <string.h>

static int32_t AbsMilli(int16_t v)
{
    int32_t x = (int32_t)v;
    return x < 0 ? -x : x;
}

void YawRecorderInit(YawRecorder_s *rec)
{
    if (rec == NULL)
    {
        return;
    }
    memset(rec, 0, sizeof(*rec));
    rec->state = YAW_REC_IDLE;
}

void YawRecorderArmRelease(YawRecorder_s *rec, int16_t move_thr_milli, int16_t release_thr_milli)
{
    if (rec == NULL)
    {
        return;
    }
    if (move_thr_milli < 1)
    {
        move_thr_milli = 150;
    }
    if (release_thr_milli < 0)
    {
        release_thr_milli = 0;
    }
    if (release_thr_milli >= move_thr_milli)
    {
        release_thr_milli = (int16_t)(move_thr_milli - 1);
    }
    rec->move_threshold_milli = move_thr_milli;
    rec->release_threshold_milli = release_thr_milli;
    rec->post_remaining = 0U;
    rec->trigger_index = 0U;
    rec->trigger_ms = 0U;
    rec->state = YAW_REC_ARMED_WAIT_MOVE;
}

void YawRecorderFreezeNow(YawRecorder_s *rec)
{
    if (rec == NULL || rec->state == YAW_REC_FROZEN)
    {
        return;
    }
    rec->post_remaining = 0U;
    rec->trigger_index = rec->count > 0U ? (uint16_t)(rec->count - 1U) : 0U;
    if (rec->count > 0U)
    {
        uint16_t last = (uint16_t)((rec->head + YAW_REC_CAPACITY - 1U) % YAW_REC_CAPACITY);
        rec->trigger_ms = rec->ring[last].t_ms;
    }
    else
    {
        rec->trigger_ms = 0U;
    }
    ++rec->sequence;
    rec->state = YAW_REC_FROZEN;
}

void YawRecorderPush(YawRecorder_s *rec, const YawRecSample_s *sample)
{
    if (rec == NULL || sample == NULL || rec->state == YAW_REC_FROZEN)
    {
        return;
    }
    rec->ring[rec->head] = *sample;
    rec->head = (uint16_t)((rec->head + 1U) % YAW_REC_CAPACITY);
    if (rec->count < YAW_REC_CAPACITY)
    {
        ++rec->count;
    }

    switch (rec->state)
    {
        case YAW_REC_ARMED_WAIT_MOVE:
            if ((sample->flags & YAW_REC_FLAG_EN) != 0U &&
                AbsMilli(sample->ch0_milli) >= (int32_t)rec->move_threshold_milli)
            {
                rec->state = YAW_REC_ARMED_WAIT_RELEASE;
            }
            break;

        case YAW_REC_ARMED_WAIT_RELEASE:
            if (AbsMilli(sample->ch0_milli) <= (int32_t)rec->release_threshold_milli)
            {
                rec->trigger_ms = sample->t_ms;
                rec->post_remaining = YAW_REC_POST_TICKS;
                rec->state = YAW_REC_CAPTURING_POST;
            }
            break;

        case YAW_REC_CAPTURING_POST:
            if (rec->post_remaining > 0U)
            {
                --rec->post_remaining;
            }
            if (rec->post_remaining == 0U)
            {
                rec->trigger_index = (rec->count > YAW_REC_POST_TICKS)
                                         ? (uint16_t)(rec->count - 1U - YAW_REC_POST_TICKS)
                                         : 0U;
                ++rec->sequence;
                rec->state = YAW_REC_FROZEN;
            }
            break;

        case YAW_REC_IDLE:
        case YAW_REC_FROZEN:
        default:
            break;
    }
}

void YawRecorderGetInfo(const YawRecorder_s *rec, YawRecInfo_s *info)
{
    if (rec == NULL || info == NULL)
    {
        return;
    }
    info->state = rec->state;
    info->count = rec->count;
    info->trigger_index = rec->trigger_index;
    info->trigger_ms = rec->trigger_ms;
    info->sequence = rec->sequence;
}

bool YawRecorderRead(const YawRecorder_s *rec, uint16_t chronological_index, YawRecSample_s *out)
{
    if (rec == NULL || out == NULL || rec->state != YAW_REC_FROZEN ||
        chronological_index >= rec->count)
    {
        return false;
    }
    uint16_t start = (rec->count == YAW_REC_CAPACITY) ? rec->head : 0U;
    uint16_t slot = (uint16_t)((start + chronological_index) % YAW_REC_CAPACITY);
    *out = rec->ring[slot];
    return true;
}
