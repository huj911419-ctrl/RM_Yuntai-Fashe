#include "gimbal_trajectory.h"
#include <math.h>
#include <stddef.h>

bool GimbalStickCurve(float stick, float deadband, float expo, float *normalized)
{
    if (normalized == NULL)
    {
        return false;
    }
    *normalized = 0.0f;
    if (!isfinite(stick) || fabsf(stick) > 1.0f || !isfinite(deadband) ||
        deadband < 0.0f || deadband >= 1.0f || !isfinite(expo) || expo < 0.0f || expo > 1.0f)
    {
        return false;
    }
    float x = fmaxf(0.0f, (fabsf(stick) - deadband) / (1.0f - deadband));
    *normalized = copysignf((1.0f - expo) * x + expo * x * x * x, stick);
    return true;
}

bool GimbalTrajectoryConfigValid(const GimbalTrajectoryConfig_s *c)
{
    return c != NULL && isfinite(c->max_rate_rad_s) && c->max_rate_rad_s > 0.0f &&
           isfinite(c->acceleration_rad_s2) && c->acceleration_rad_s2 > 0.0f &&
           isfinite(c->deceleration_rad_s2) && c->deceleration_rad_s2 > 0.0f &&
           isfinite(c->tracking_window_rad) && c->tracking_window_rad > 0.0f;
}

void GimbalTrajectoryCapture(GimbalTrajectory_s *t, double measured_rad)
{
    if (t != NULL)
    {
        *t = (GimbalTrajectory_s){.angle_rad = measured_rad};
    }
}

static bool Advance(GimbalTrajectory_s *t, const GimbalTrajectoryConfig_s *c, double requested, float dt_s)
{
    if (t == NULL || !GimbalTrajectoryConfigValid(c) || !isfinite(t->angle_rad) ||
        !isfinite(t->rate_rad_s) || !isfinite(requested) || !isfinite(dt_s) || dt_s <= 0.0f || dt_s > 0.1f)
    {
        return false;
    }
    requested = fmin(c->max_rate_rad_s, fmax(-c->max_rate_rad_s, requested));
    double old = t->rate_rad_s;
    bool reverse = requested * old < 0.0;
    bool braking = reverse || fabs(requested) < fabs(old);
    /* Brake to zero before accelerating in the opposite direction. */
    double next = reverse ? 0.0 : requested;
    double step = (braking ? c->deceleration_rad_s2 : c->acceleration_rad_s2) * (double)dt_s;
    next = old + fmin(step, fmax(-step, next - old));
    double angle = t->angle_rad + 0.5 * (old + next) * dt_s;
    if (!isfinite(angle) || !isfinite(next))
    {
        return false;
    }
    t->angle_rad = angle;
    t->rate_rad_s = (float)next;
    t->acceleration_rad_s2 = (float)((next - old) / dt_s);
    return true;
}

static bool Manual(GimbalTrajectory_s *t, const GimbalTrajectoryConfig_s *c, double requested,
                   double measured, float dt_s, bool stick_active)
{
    if (!isfinite(measured) || !Advance(t, c, requested, dt_s))
    {
        return false;
    }
    double error = t->angle_rad - measured;
    if (!isfinite(error))
    {
        return false;
    }
    if ((stick_active || t->rate_rad_s != 0.0f) && fabs(error) > c->tracking_window_rad)
    {
        t->angle_rad = measured + copysign(c->tracking_window_rad, error);
        if (t->rate_rad_s * error > 0.0)
        {
            t->rate_rad_s = 0.0f;
            t->acceleration_rad_s2 = 0.0f;
        }
    }
    return true;
}

bool GimbalTrajectoryManual(GimbalTrajectory_s *t, const GimbalTrajectoryConfig_s *c,
                            float requested, double measured, float dt_s)
{
    return Manual(t, c, requested, measured, dt_s, requested != 0.0f);
}

bool GimbalTrajectoryManualBraked(GimbalTrajectory_s *t, const GimbalTrajectoryConfig_s *c,
                                  float requested, double measured, float measured_rate, float dt_s)
{
    if (t == NULL || !GimbalTrajectoryConfigValid(c) || !isfinite(measured) ||
        !isfinite(measured_rate) || !isfinite(requested) || !isfinite(dt_s))
    {
        return false;
    }
    /* Release and reversals already brake to zero in Advance(). */
    if (requested == 0.0f || (double)requested * t->rate_rad_s < 0.0)
    {
        return GimbalTrajectoryManual(t, c, requested, measured, dt_s);
    }

    /* Reserve one tick of travel. Limit only the rate at which the reference
     * pulls ahead of the camera. A 25 ms linear taper near the edge avoids
     * the square root's high sensitivity to small changes in measured angle. */
    const double sign = copysign(1.0, requested);
    const double lead = sign * (t->angle_rad - measured);
    const double room = fmax(0.0, c->tracking_window_rad - lead - (double)c->max_rate_rad_s * dt_s);
    const double closing = fmin(sqrt(2.0 * c->deceleration_rad_s2 * room), room / 0.025);
    const double limit = fmax(0.0, sign * measured_rate) + closing;
    const double target = sign * fmin(fabs(requested), limit);
    /* An outward request capped at zero must still run the hard window check. */
    return Manual(t, c, target, measured, dt_s, true);
}

bool GimbalTrajectoryTrack(GimbalTrajectory_s *t, const GimbalTrajectoryConfig_s *c,
                           double target, float velocity, float dt_s)
{
    if (t == NULL || !GimbalTrajectoryConfigValid(c) || !isfinite(target) || !isfinite(velocity))
    {
        return false;
    }
    double error = target - t->angle_rad;
    if (!isfinite(error))
    {
        return false;
    }
    /* Linear taper near zero avoids the square root's infinite slope and
     * keeps phase margin positive under camera/UART7 vision transport delay. */
    double abs_err = fabs(error);
    double speed = fmin(sqrt(2.0 * c->deceleration_rad_s2 * abs_err), abs_err / 0.080);
    double approach = copysign(speed, error);
    return Advance(t, c, approach + velocity, dt_s);
}
