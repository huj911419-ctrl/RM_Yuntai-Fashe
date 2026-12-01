/** @file lqr_replay.h
 * @brief Selected controller diagnostics for fixed and recorded board inputs. */
#ifndef GIMBAL_LQR_REPLAY_H
#define GIMBAL_LQR_REPLAY_H
#include "gimbal_imu_window.h"

typedef struct {
    unsigned samples_checked;
    unsigned yaw_matched;
    unsigned pitch_matched;
    unsigned first_mismatch; /**< One-based index, zero when no checked sample differs. */
} GimbalLqrReplayResult_s;

/** Run both reference axes from reset. Zero checked samples indicates initialization failure. */
GimbalLqrReplayResult_s GimbalLqrReplayRun(void);

typedef struct
{
    const char *status;
    unsigned intervals;
    float feedback_peak_nm;
    float disturbance_peak_nm;
} GimbalLqrAxisSummary_s;

/** Analyze a completed board recording. Result order is yaw, pitch. Peaks are
 * magnitudes under the simulation model. The first sample sets the local zero. */
void GimbalLqrAnalyzeImu(const GimbalImuWindow_s *window, GimbalLqrAxisSummary_s axes[2]);

#endif
