/** @file yaw_recorder.h
 * @brief Pure-C11 500 Hz read-only ring-buffer recorder for Yaw release diagnosis. */
#ifndef YAW_RECORDER_H
#define YAW_RECORDER_H

#include <stdbool.h>
#include <stdint.h>

#define YAW_REC_CAPACITY    768U /* 1.536 s at 2 ms period */
#define YAW_REC_PRE_TICKS   128U /* 256 ms before trigger */
#define YAW_REC_POST_TICKS  640U /* 1280 ms after trigger */

typedef enum
{
    YAW_REC_IDLE = 0,
    YAW_REC_ARMED_WAIT_MOVE = 1,
    YAW_REC_ARMED_WAIT_RELEASE = 2,
    YAW_REC_CAPTURING_POST = 3,
    YAW_REC_FROZEN = 4
} YawRecState_e;

enum
{
    YAW_REC_FLAG_EN         = 1U << 0,
    YAW_REC_FLAG_SAT        = 1U << 1,
    YAW_REC_FLAG_VEL_MODE   = 1U << 2,
    YAW_REC_FLAG_CTRL_FAULT = 1U << 3,
    YAW_REC_FLAG_HT_FAULT   = 1U << 4
};

typedef struct
{
    uint32_t t_ms;
    uint32_t ht_fb_cnt;
    int32_t y_ref_mrad;
    int32_t y_imu_mrad;
    int32_t y_mech_mrad;
    int16_t ch0_milli;
    int16_t y_wrate_mrad_s;
    int16_t y_jvel_mrad_s;
    int16_t y_vcmd_mrad_s;
    int16_t y_vref_mrad_s;
    uint16_t ht_fb_age_ms;
    uint16_t imu_age_ms;
    uint8_t flags;
    uint8_t ht_mode;
} YawRecSample_s;

typedef struct
{
    YawRecState_e state;
    uint16_t count;
    uint16_t trigger_index;
    uint32_t trigger_ms;
    uint32_t sequence;
} YawRecInfo_s;

typedef struct
{
    YawRecSample_s ring[YAW_REC_CAPACITY];
    uint16_t head;
    uint16_t count;
    uint16_t post_remaining;
    uint16_t trigger_index;
    uint32_t trigger_ms;
    uint32_t sequence;
    YawRecState_e state;
    int16_t move_threshold_milli;
    int16_t release_threshold_milli;
} YawRecorder_s;

/** Initialize/reset recorder to IDLE (continuous ring buffering, not frozen). */
void YawRecorderInit(YawRecorder_s *rec);
/** Arm one-shot move->release trigger capturing YAW_REC_POST_TICKS post-release. */
void YawRecorderArmRelease(YawRecorder_s *rec, int16_t move_thr_milli, int16_t release_thr_milli);
/** Freeze currently buffered chronological window immediately. */
void YawRecorderFreezeNow(YawRecorder_s *rec);
/** Push one 2 ms sample; ignored while FROZEN. */
void YawRecorderPush(YawRecorder_s *rec, const YawRecSample_s *sample);
/** Copy current metadata snapshot. */
void YawRecorderGetInfo(const YawRecorder_s *rec, YawRecInfo_s *info);
/** Read chronological sample (0 = oldest) when state == YAW_REC_FROZEN. */
bool YawRecorderRead(const YawRecorder_s *rec, uint16_t chronological_index, YawRecSample_s *out);

#endif
