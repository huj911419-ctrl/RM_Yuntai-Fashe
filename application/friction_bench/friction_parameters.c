#include "friction_parameters.h"
#include "friction.h"
#include "friction_config.h"
#include "../bench_features.h"
#include "parameter_link.h"
static ParameterLink_s parameter_link;
static bool ParameterRead(void *context, float *values, uint32_t *revision, bool *pending)
{
    (void)context;
    Friction_Telemetry_s sample;
    FrictionGetTelemetry(&sample);
    *revision = sample.tuning_revision;
    *pending = sample.profile_pending_now != 0U;
    values[0] = sample.tuning.ramp_rpm_s;
    for (unsigned i = 0; i < 3U; ++i)
    {
        values[1U + 4U * i] = sample.tuning.motor[i].kp;
        values[2U + 4U * i] = sample.tuning.motor[i].ki;
        values[3U + 4U * i] = sample.tuning.motor[i].kd;
        values[4U + 4U * i] = sample.tuning.motor[i].current_limit;
    }
    return BENCH_ENABLE_USB && BENCH_ENABLE_PARAMETERS && FrictionTuningAvailable();
}
static const char *ParameterAdmission(void *context, uint32_t now)
{
    (void)context;
    Friction_Telemetry_s sample;
    FrictionGetTelemetry(&sample);
    if (!BENCH_ENABLE_USB || !BENCH_ENABLE_PARAMETERS || !FrictionTuningAvailable())
        return "UNAVAILABLE";
    const Friction_Control_Config_s config = FRICTION_CONTROL_CONFIG;
    if (sample.sample_id == 0U || now - sample.sample_ms > config.max_step_ms)
        return "BUSY";
    return FrictionProfileAdmission() == FRICTION_TUNE_QUEUED ? NULL : "BUSY";
}
static const char *ParameterQueue(void *context, const float *v, uint32_t token, uint32_t base, uint32_t now)
{
    (void)context;
    (void)now;
    Friction_Tuning_s tuning = {.ramp_rpm_s = v[0]};
    for (unsigned i = 0; i < 3U; ++i)
        tuning.motor[i] =
            (Friction_PID_Tuning_s){v[1U + 4U * i], v[2U + 4U * i], v[3U + 4U * i], v[4U + 4U * i]};
    Friction_Tune_Result_e result = FrictionQueueProfile(&tuning, (uint16_t)(1U + token % 65535U), base);
    return result == FRICTION_TUNE_QUEUED  ? NULL
           : result == FRICTION_TUNE_RANGE ? "RANGE"
           : result == FRICTION_TUNE_BUSY  ? "BUSY"
                                           : "UNAVAILABLE";
}
static bool ParameterEmit(void *context, const char *line)
{
    return TextConsolePrint(context, "%s", line);
}

bool FrictionParameterCommand(TextConsole_s *console, const char *line, uint32_t now_ms)
{
    if (parameter_link.state == NULL)
    {
        const ParameterLinkPort_s port = {.profile = "friction",
                                          .count = 13U,
                                          .read = ParameterRead,
                                          .admit = ParameterAdmission,
                                          .queue = ParameterQueue};
        ParameterLinkInit(&parameter_link, &port);
    }
    return ParameterLinkCommand(&parameter_link, line, now_ms, console->session, ParameterEmit, console);
}
