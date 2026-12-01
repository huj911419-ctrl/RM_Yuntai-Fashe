/** @file lqr_replay.c
 * @brief Compare the original LQR/ESO C kernels with a host trace, sample by sample. */
#include "lqr_replay.h"
#include "dm4310/simulation_config.h"
#include "gm6020/pitch_simulation_config.h"
#include <math.h>

typedef struct {
    float position_rad;
    float velocity_rad_s;
    int yaw_torque_uNm;
    int yaw_compensation_uNm;
    int pitch_torque_uNm;
    int pitch_compensation_uNm;
} ReplaySample_s;

/* Fixed synthetic feedback, zero reference, 1 ms between samples. The last four
 * columns are rounded native outputs from gimbal-lqr-eso 3cf6338 in micro-N m. */
static const ReplaySample_s samples[] = {
    {0.000000f,  0.000f,      0,     0,      0,      0},
    {0.000008f,  0.016f, -50061,  -113, 100000,   -195},
    {0.000024f,  0.016f, -51759,  -438, 200000,   -800},
    {0.000047f,  0.030f, -97441, -1041, 300000,  -1928},
    {0.000070f,  0.016f, -57156, -1884, 390094,  -3521},
    {0.000084f,  0.012f, -46961, -2802, 399350,  -5365},
    {0.000087f, -0.006f,   7373, -3628, 452621,  -7239},
    {0.000077f, -0.014f,  32301, -4189, 476408,  -8927},
    {0.000056f, -0.028f,  77030, -4366, 519957, -10273},
    {0.000034f, -0.016f,  42141, -4199, 483877, -11289},
    {0.000015f, -0.022f,  62663, -3781, 503221, -12044},
    {0.000004f,  0.000f,  -3608, -3264, 435803, -12672},
};

static bool Matches(const YawOutput *out, YawStatus status, int torque_uNm, int comp_uNm)
{
    /* 5 micro-N m covers rounding and floating-point differences between targets. */
    return out->status == status &&
           fabsf(out->torque_nm * 1e6f - (float)torque_uNm) <= 5.0f &&
           fabsf(out->compensation_nm * 1e6f - (float)comp_uNm) <= 5.0f;
}

GimbalLqrReplayResult_s GimbalLqrReplayRun(void)
{
    GimbalLqrReplayResult_s result = {0};
    YawController yaw;
    GimbalController pitch;
    const YawConfig yaw_config = dm4310_simulation_config();
    const GimbalConfig pitch_config = gm6020_pitch_simulation_config();
    if (!yaw_controller_init(&yaw, &yaw_config) || !gimbal_controller_init(&pitch, &pitch_config))
    {
        return result;
    }

    const YawReference reference = {.valid = true};
    const float dt_s = 0.001f;
    for (unsigned i = 0U; i < sizeof(samples) / sizeof(samples[0]); ++i)
    {
        const ReplaySample_s *sample = &samples[i];
        const YawFeedback feedback = {.position_rad = sample->position_rad,
                                      .velocity_rad_s = sample->velocity_rad_s, .valid = true};
        const GimbalPose pose = {.joint_position_rad = sample->position_rad,
                                 .joint_velocity_rad_s = sample->velocity_rad_s,
                                 .gravity_angle_rad = sample->position_rad, .valid = true};
        YawOutput yaw_output;
        GimbalOutput pitch_output;
        yaw_controller_step(&yaw, &feedback, &reference, dt_s, &yaw_output);
        gimbal_controller_step(&pitch, &feedback, &reference, &pose, dt_s, &pitch_output);

        const YawStatus expected = i == 0U ? YAW_WARMUP : YAW_OK;
        bool yaw_ok = Matches(&yaw_output, expected, sample->yaw_torque_uNm, sample->yaw_compensation_uNm);
        bool pitch_ok = Matches(&pitch_output.control, expected, sample->pitch_torque_uNm, sample->pitch_compensation_uNm);
        ++result.samples_checked;
        result.yaw_matched += yaw_ok;
        result.pitch_matched += pitch_ok;
        if ((!yaw_ok || !pitch_ok) && result.first_mismatch == 0U)
        {
            result.first_mismatch = i + 1U;
        }
    }
    return result;
}

/* An IMU supplies board angles, not mechanical joint coordinates. Both traces
 * use the original single-axis core, without a joint pose or identified gravity model.
 * Independent windows have no command history. Model applied motor input is zero. */
static GimbalLqrAxisSummary_s AnalyzeAngles(const GimbalImuWindow_s *window, bool pitch)
{
    YawConfig config = pitch ? gm6020_pitch_simulation_config().control : dm4310_simulation_config();
    GimbalLqrAxisSummary_s result = {.status = "bad_config"};
    YawController axis;
    if (!yaw_controller_init(&axis, &config))
    {
        return result;
    }
    result.status = "incomplete";
    if (window->count != GIMBAL_IMU_WINDOW_SAMPLES)
    {
        return result;
    }
    const YawReference reference = {.valid = true};
    const double origin = pitch ? window->samples[0].pitch_rad : window->samples[0].yaw_rad;
    double previous = origin;
    for (unsigned i = 1U; i < window->count; ++i)
    {
        const GimbalImuAngleSample_s *sample = &window->samples[i];
        uint32_t elapsed_ms = sample->sample_ms - window->samples[i - 1U].sample_ms;
        float dt_s = (float)elapsed_ms * 0.001f;
        if (dt_s < config.dt_min_s || dt_s > config.dt_max_s)
        {
            result.status = yaw_status_string(YAW_BAD_TIMING);
            return result;
        }
        double angle = pitch ? sample->pitch_rad : sample->yaw_rad;
        const YawFeedback feedback = {.position_rad = (float)(angle - origin),
            .velocity_rad_s = (float)((angle - previous) / dt_s), .valid = true,
            .applied_torque_nm = 0.0f, .applied_torque_valid = true};
        previous = angle;
        YawOutput output;
        YawStatus status = yaw_controller_step(&axis, &feedback, &reference, dt_s, &output);
        result.status = yaw_status_string(status);
        if (status != (i == 1U ? YAW_WARMUP : YAW_OK))
        {
            return result;
        }
        ++result.intervals;
        result.feedback_peak_nm = fmaxf(result.feedback_peak_nm, fabsf(output.feedback_nm));
        result.disturbance_peak_nm = fmaxf(result.disturbance_peak_nm, fabsf(output.disturbance_nm));
    }
    return result;
}

void GimbalLqrAnalyzeImu(const GimbalImuWindow_s *window, GimbalLqrAxisSummary_s axes[2])
{
    axes[0] = AnalyzeAngles(window, false);
    axes[1] = AnalyzeAngles(window, true);
}
