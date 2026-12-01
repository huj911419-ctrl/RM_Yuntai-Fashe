/** @file lqr_replay.h
 * @brief Known-answer replay of the selected controller with fixed synthetic inputs. */
#ifndef GIMBAL_LQR_REPLAY_H
#define GIMBAL_LQR_REPLAY_H

typedef struct {
    unsigned samples_checked;
    unsigned yaw_matched;
    unsigned pitch_matched;
    unsigned first_mismatch; /**< One-based index, zero when no checked sample differs. */
} GimbalLqrReplayResult_s;

/** Run both reference axes from reset. Zero checked samples indicates initialization failure. */
GimbalLqrReplayResult_s GimbalLqrReplayRun(void);

#endif
