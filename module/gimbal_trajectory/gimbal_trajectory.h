/** @file gimbal_trajectory.h
 * @brief Continuous joint target generation, independent of IO and scheduling. */
#ifndef GIMBAL_TRAJECTORY_H
#define GIMBAL_TRAJECTORY_H

#include <stdbool.h>

typedef struct
{
    float max_rate_rad_s;
    float acceleration_rad_s2;
    float deceleration_rad_s2;
    float tracking_window_rad; /* Bound manual target accumulation during blockage. */
} GimbalTrajectoryConfig_s;

typedef struct
{
    double angle_rad;
    float rate_rad_s;
    float acceleration_rad_s2;
} GimbalTrajectory_s;

/** Zero inside deadband; then mix linear/cubic response. expo in [0,1].
 * Input normalized [-1,1]; invalid values return false and set output zero. */
bool GimbalStickCurve(float stick, float deadband, float expo, float *normalized);
bool GimbalTrajectoryConfigValid(const GimbalTrajectoryConfig_s *config);
void GimbalTrajectoryCapture(GimbalTrajectory_s *trajectory, double measured_rad);
/** Integrate a bounded desired rate with separate accel/braking limits.
 * Measured and target are continuous radians in ONE coordinate/reference.
 * Soft target window is a recovery aid, not a physical hard limit. */
bool GimbalTrajectoryManual(GimbalTrajectory_s *trajectory, const GimbalTrajectoryConfig_s *config,
                            float requested_rate, double measured_rad, float dt_s);
/** Optional manual trajectory with braking before the target reaches the
 * tracking window. Measured angle and rate must refer to the same frame. */
bool GimbalTrajectoryManualBraked(GimbalTrajectory_s *trajectory, const GimbalTrajectoryConfig_s *config,
                                  float requested_rate, double measured_rad, float measured_rate_rad_s, float dt_s);
/** Slew toward an absolute continuous target; rate changes are slew-limited and
 * acceleration is bounded, but jerk is not limited. Optional trusted velocity
 * supplies a pursuit feedforward. Single owner; dt in (0,0.1] seconds.
 * False requires caller to stop; do not consume partially advanced state. */
bool GimbalTrajectoryTrack(GimbalTrajectory_s *trajectory, const GimbalTrajectoryConfig_s *config,
                           double target_rad, float target_rate_rad_s, float dt_s);

#endif
