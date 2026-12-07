#include "gimbal_parameters.h"
#include "gimbal.h"
#include "parameter_link.h"
static ParameterLink_s parameter_link;
static bool ParameterRead(void *context, float *values, uint32_t *revision, bool *pending)
{
    (void)context;
    return GimbalParameterRead(values, revision, pending);
}
static const char *ParameterAdmission(void *context, uint32_t now)
{
    (void)context;
    return GimbalParameterAdmission(now);
}
static const char *ParameterQueue(void *context, const float *values, uint32_t token, uint32_t revision,
                                  uint32_t now)
{
    (void)context;
    return GimbalParameterQueue(values, token, revision, now);
}
static bool ParameterEmit(void *context, const char *line)
{
    return TextConsolePrint(context, "%s", line);
}

bool GimbalParameterCommand(TextConsole_s *out, const char *line, uint32_t now)
{
    if (parameter_link.state == NULL)
    {
        const ParameterLinkPort_s p = {.profile = "gimbal_lqr",
                                       .count = 6U,
                                       .read = ParameterRead,
                                       .admit = ParameterAdmission,
                                       .queue = ParameterQueue};
        ParameterLinkInit(&parameter_link, &p);
    }
    return ParameterLinkCommand(&parameter_link, line, now, out->session, ParameterEmit, out);
}
