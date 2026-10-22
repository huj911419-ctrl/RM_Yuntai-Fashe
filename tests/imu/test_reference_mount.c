/* Reference-mount study only: synthetic sensor data, no actual mounting claim.
 * Production AttitudeUpdate -> DualGimbalSetAttitude is exercised with a TEST
 * mapping; this does not change GIMBAL_ATTITUDE_CONFIG or enable hardware. */
#include "attitude.h"
#include "dual_gimbal.h"
#include "gimbal_imu_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void SensorSample(ImuSample_s *sample, float pitch_x, float pitch_rate, float yaw_rate)
{
    /* Reference R = Rz(yaw) Rx(pitch_x), with its Roll-Y = 0.
     * Body angular velocity and specific force derived from that rotation. */
    sample->accel_m_s2[0] = 0.0f;
    sample->accel_m_s2[1] = 9.80665f * sinf(pitch_x);
    sample->accel_m_s2[2] = 9.80665f * cosf(pitch_x);
    sample->gyro_rad_s[0] = pitch_rate;
    sample->gyro_rad_s[1] = yaw_rate * sinf(pitch_x);
    sample->gyro_rad_s[2] = yaw_rate * cosf(pitch_x);
}

static void Calibrate(Attitude_s *attitude, ImuSample_s *sample)
{
    for (unsigned i = 0U; i < attitude->config.calibration_samples; ++i)
    {
        sample->timestamp_ms += 2U;
        (void)AttitudeUpdate(attitude, sample, sample->timestamp_ms, true);
    }
    assert(attitude->output.valid);
}

int main(void)
{
    AttitudeConfig_s config = GIMBAL_ATTITUDE_CONFIG;
    config.calibration_samples = 32U;
    ImuSample_s sample = {.temperature_c = 25.0f};
    Attitude_s attitude;
    SensorSample(&sample, 0.4f, 0.0f, 0.0f);
    assert(AttitudeInit(&attitude, &config));
    Calibrate(&attitude, &sample);
    /* Current identity reports a source X tilt as Roll, not gimbal Pitch. */
    assert(fabsf(attitude.output.roll_rad - 0.4f) < 0.0001f);
    assert(fabsf(attitude.output.pitch_rad) < 0.0001f);

    /* Candidate only: body X=-sensor Y, body Y=+sensor X, body Z=+sensor Z.
     * Swapping X/Y without a minus sign would be an invalid reflection. */
    config.axis_map[0] = -2;
    config.axis_map[1] = 1;
    config.axis_map[2] = 3;
    float max_angle_error = 0.0f, max_rate_error = 0.0f;
    unsigned comparisons = 0U;
    const float starting_pitch[] = {-0.8f, 0.0f, 0.8f};
    for (unsigned scenario = 0U; scenario < 3U; ++scenario)
    {
        sample = (ImuSample_s){.temperature_c = 25.0f};
        SensorSample(&sample, starting_pitch[scenario], 0.0f, 0.0f);
        assert(AttitudeInit(&attitude, &config));
        Calibrate(&attitude, &sample);
        assert(fabsf(attitude.output.pitch_rad - starting_pitch[scenario]) < 0.0001f);
        assert(fabsf(attitude.output.roll_rad) < 0.0001f);
        for (unsigned i = 1U; i <= 2000U; ++i)
        {
            float time = (float)i * 0.002f;
            float pitch = starting_pitch[scenario] + 0.1f * sinf(2.0f * time);
            float pitch_rate = 0.2f * cosf(2.0f * time);
            const float yaw_rate = 0.3f;
            SensorSample(&sample, pitch, pitch_rate, yaw_rate);
            sample.timestamp_ms += 2U;
            assert(AttitudeUpdate(&attitude, &sample, sample.timestamp_ms, false));
            DualGimbalFeedback_s feedback = {0};
            assert(DualGimbalSetAttitude(&feedback, &attitude.output, 1U, 0.2f));
            max_angle_error = fmaxf(max_angle_error, fabsf((float)feedback.angle_rad[GIMBAL_YAW] - yaw_rate * time));
            max_angle_error = fmaxf(max_angle_error, fabsf((float)feedback.angle_rad[GIMBAL_PITCH] - pitch));
            max_rate_error = fmaxf(max_rate_error, fabsf(feedback.rate_rad_s[GIMBAL_YAW] - yaw_rate));
            max_rate_error = fmaxf(max_rate_error, fabsf(feedback.rate_rad_s[GIMBAL_PITCH] - pitch_rate));
            ++comparisons;
        }
    }
    assert(max_angle_error < 0.003f && max_rate_error < 0.003f);
    printf("PASS synthetic reference mount: samples=%u max_angle_error_rad=%.9f max_rate_error_rad_s=%.9f; hardware_verified=0\n",
        comparisons, (double)max_angle_error, (double)max_rate_error);
    return 0;
}
