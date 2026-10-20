#include "gimbal_remote.h"
#include <math.h>
#include <string.h>

static void RequireOff(GimbalRemote_s *remote)
{
    remote->needs_off = true;
    remote->stop_pending = true;
}

static GimbalRemoteMode_e InputMode(const GimbalRemote_s *remote)
{
    uint8_t value = remote->decoder.input.s2;
    if (value == remote->config.manual_s2_value)
    {
        return GIMBAL_REMOTE_MANUAL;
    }
    if (value == remote->config.hold_s2_value)
    {
        return GIMBAL_REMOTE_HOLD;
    }
    return GIMBAL_REMOTE_OFF;
}

static uint8_t InputAxes(const GimbalRemote_s *remote)
{
    uint8_t value = remote->decoder.input.s1;
    return value >= 1U && value <= 3U ? remote->config.axis_mask_s1[value - 1U] : 0U;
}

static bool SticksCentered(const GimbalRemote_s *remote)
{
    const float *channel = remote->decoder.input.channel;
    return fabsf(channel[remote->config.yaw_channel]) <= remote->config.deadband &&
           fabsf(channel[remote->config.center_channel]) <= remote->config.deadband;
}

static bool MappingValid(const GimbalRemoteConfig_s *config)
{
    const uint8_t switches[] = {config->off_s2_value, config->hold_s2_value, config->manual_s2_value};
    unsigned modes = 0U;
    unsigned axes = 0U;
    for (unsigned i = 0U; i < 3U; ++i)
    {
        if (switches[i] < 1U || switches[i] > 3U ||
            config->axis_mask_s1[i] < GIMBAL_REMOTE_AXIS_YAW ||
            config->axis_mask_s1[i] > GIMBAL_REMOTE_AXIS_BOTH)
        {
            return false;
        }
        modes |= 1U << switches[i];
        axes |= 1U << config->axis_mask_s1[i];
    }
    /* Each wire value has one distinct meaning; no ambiguous OFF mapping. */
    return modes == 0x0EU && axes == 0x0EU;
}

bool GimbalRemoteInit(GimbalRemote_s *remote, const GimbalRemoteConfig_s *config)
{
    if (remote == NULL)
    {
        return false;
    }
    memset(remote, 0, sizeof(*remote));
    remote->needs_off = true;
    if (config == NULL)
    {
        return false;
    }
    remote->config = *config;
    DbusDecoderInit(&remote->decoder);
    remote->configured = config->timeout_ms > 0U && config->timeout_ms < 0x80000000U &&
                         isfinite(config->max_rate_rad_s) && config->max_rate_rad_s > 0.0f &&
                         isfinite(config->deadband) && config->deadband >= 0.0f &&
                         config->deadband < 1.0f && config->yaw_channel < DBUS_CHANNEL_COUNT &&
                         config->center_channel < DBUS_CHANNEL_COUNT &&
                         config->center_channel != config->yaw_channel && MappingValid(config) &&
                         (config->yaw_direction == 1 || config->yaw_direction == -1);
    return remote->configured;
}

void GimbalRemoteReceiveByte(GimbalRemote_s *remote, uint8_t byte, uint32_t received_ms)
{
    if (remote == NULL || !remote->configured)
    {
        return;
    }
    if (remote->decoder.input.valid &&
        received_ms - remote->decoder.input.received_ms > remote->config.timeout_ms)
    {
        /* A later fresh RUN must not hide an expired lease in the RX batch. */
        RequireOff(remote);
    }
    bool complete = DbusDecoderPush(&remote->decoder, byte, received_ms);
    if (!remote->decoder.input.valid)
    {
        RequireOff(remote);
    }
    if (!complete)
    {
        return;
    }

    GimbalRemoteMode_e mode = InputMode(remote);
    uint8_t axes = InputAxes(remote);
    bool centered = SticksCentered(remote);
    if (remote->previous_axes != 0U && axes != remote->previous_axes)
    {
        RequireOff(remote);
    }
    if (mode == GIMBAL_REMOTE_OFF)
    {
        /* Retain OFF even if another frame follows it before TakeCommand. */
        remote->stop_pending = true;
        remote->needs_off = !centered || !(axes & GIMBAL_REMOTE_AXIS_YAW);
    }
    else if (mode == GIMBAL_REMOTE_HOLD || !(axes & GIMBAL_REMOTE_AXIS_YAW) ||
             (remote->previous_mode != GIMBAL_REMOTE_MANUAL && !centered))
    {
        RequireOff(remote);
    }
    remote->previous_mode = mode;
    remote->previous_axes = axes;
}

void GimbalRemoteInvalidate(GimbalRemote_s *remote)
{
    if (remote != NULL)
    {
        DbusDecoderInvalidate(&remote->decoder);
        RequireOff(remote);
    }
}

GimbalCommand_s GimbalRemoteTakeCommand(GimbalRemote_s *remote, uint32_t now_ms)
{
    GimbalCommand_s command = {0};
    if (remote == NULL || !remote->configured)
    {
        return command;
    }
    const DbusInput_s *input = &remote->decoder.input;
    float stick = input->channel[remote->config.yaw_channel];
    float magnitude = fabsf(stick);
    float normalized = magnitude <= remote->config.deadband ? 0.0f :
                       copysignf((magnitude - remote->config.deadband) /
                                 (1.0f - remote->config.deadband), stick);
    bool online = input->valid && now_ms - input->received_ms <= remote->config.timeout_ms;
    if (!online)
    {
        RequireOff(remote);
    }
    GimbalRemoteMode_e mode = InputMode(remote);
    uint8_t axes = InputAxes(remote);
    bool yaw_selected = (axes & GIMBAL_REMOTE_AXIS_YAW) != 0U;
    bool supported = mode != GIMBAL_REMOTE_HOLD;
    bool arm = mode == GIMBAL_REMOTE_MANUAL && yaw_selected;
    command = (GimbalCommand_s)
    {
        .received_ms = input->received_ms,
        .sequence = input->sequence,
        .rate_rad_s = arm ? normalized * remote->config.yaw_direction * remote->config.max_rate_rad_s : 0.0f,
        .valid = online && supported && yaw_selected && !remote->needs_off,
        .arm = arm,
        .stop_requested = remote->stop_pending
    };
    remote->stop_pending = false;
    remote->status = (GimbalRemoteStatus_s)
    {
        .input = *input,
        .stick = stick,
        .mode = mode,
        .axis_mask = axes,
        .online = online,
        .arm_switch = mode == GIMBAL_REMOTE_MANUAL,
        .sticks_centered = SticksCentered(remote),
        .yaw_selected = yaw_selected,
        .mode_supported = supported,
        .needs_off = remote->needs_off
    };
    return command;
}
