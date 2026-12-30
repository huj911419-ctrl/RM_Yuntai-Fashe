#include "dual_remote.h"
#include "gimbal_trajectory.h"
#include <math.h>
#include <string.h>

enum { SWITCH_UP = 1U, SWITCH_DOWN = 2U, SWITCH_MIDDLE = 3U };

static uint8_t Axes(uint8_t value)
{
    return value == SWITCH_UP ? 1U : value == SWITCH_MIDDLE ? 2U : value == SWITCH_DOWN ? GIMBAL_BOTH_AXES : 0U;
}

bool DualRemoteInit(DualRemote_s *r, const DualRemoteConfig_s *c)
{
    if (r == NULL)
    {
        return false;
    }
    memset(r, 0, sizeof(*r));
    float unused;
    if (c == NULL || !GimbalStickCurve(0.0f, c->deadband, c->expo, &unused) ||
        c->timeout_ms == 0U || c->timeout_ms > 1000U || c->channel[0] == c->channel[1])
    {
        return false;
    }
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        if (c->channel[i] >= DBUS_CHANNEL_COUNT || (c->direction[i] != 1 && c->direction[i] != -1) ||
            !isfinite(c->max_rate_rad_s[i]) || c->max_rate_rad_s[i] <= 0.0f)
        {
            return false;
        }
    }
    r->config = *c;
    DbusDecoderInit(&r->decoder);
    r->configured = true;
    return true;
}

void DualRemoteInvalidate(DualRemote_s *r)
{
    if (r != NULL)
    {
        DbusDecoderInvalidate(&r->decoder);
        r->stop_pending = true;
    }
}

void DualRemoteApplyInput(DualRemote_s *r, const DbusInput_s *input)
{
    if (r == NULL || !r->configured || input == NULL)
    {
        return;
    }
    r->decoder.input = *input;
    if (!input->valid)
    {
        r->stop_pending = true;
    }
    else if (r->config.direct_manual_control)
    {
        r->previous_axes = GIMBAL_BOTH_AXES;
    }
}

void DualRemoteReceiveByte(DualRemote_s *r, uint8_t byte, uint32_t stamp)
{
    if (r == NULL || !r->configured)
    {
        return;
    }
    if (r->decoder.input.valid && stamp - r->decoder.input.received_ms > r->config.timeout_ms)
    {
        r->stop_pending = true;
    }
    bool complete = DbusDecoderPush(&r->decoder, byte, stamp);
    if (!r->decoder.input.valid)
    {
        r->stop_pending = true;
    }
    if (complete)
    {
        if (r->config.direct_manual_control)
        {
            r->previous_axes = GIMBAL_BOTH_AXES;
        }
        else
        {
            uint8_t axes = Axes(r->decoder.input.s1);
            if (r->decoder.input.s2 == SWITCH_DOWN || (r->config.manual_only && r->decoder.input.s2 == SWITCH_MIDDLE) ||
                (r->previous_axes != 0U && axes != r->previous_axes))
            {
                r->stop_pending = true;
            }
            r->previous_axes = axes;
        }
    }
}

DualGimbalRequest_s DualRemoteTake(DualRemote_s *r, uint32_t now)
{
    DualGimbalRequest_s out = {.stop_requested = true};
    if (r == NULL || !r->configured)
    {
        return out;
    }
    const DbusInput_s *in = &r->decoder.input;
    out.received_ms = in->received_ms;
    out.sequence = in->sequence;
    out.axes = r->config.direct_manual_control ? GIMBAL_BOTH_AXES : Axes(in->s1);
    out.mode = r->config.direct_manual_control
                   ? DUAL_GIMBAL_MANUAL
                   : (in->s2 == SWITCH_UP ? DUAL_GIMBAL_MANUAL : in->s2 == SWITCH_MIDDLE ? DUAL_GIMBAL_AUTO : DUAL_GIMBAL_OFF);
    out.valid = in->valid && now - in->received_ms <= r->config.timeout_ms;
    out.centered = true;
    out.stop_requested = r->stop_pending || !out.valid;
    r->stop_pending = false;
    if (!r->config.direct_manual_control && r->config.manual_only && in->s2 == SWITCH_MIDDLE)
    {
        /* An unavailable switch position must never count as a healthy OFF. */
        out.mode = DUAL_GIMBAL_OFF;
        out.valid = false;
        out.centered = false;
        out.stop_requested = true;
        return out;
    }
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        float normalized;
        float stick = in->channel[r->config.channel[i]];
        bool valid = GimbalStickCurve(stick, r->config.deadband, r->config.expo, &normalized);
        out.valid = out.valid && valid;
        out.centered = out.centered && fabsf(stick) <= r->config.deadband;
        out.rate_rad_s[i] = out.mode == DUAL_GIMBAL_MANUAL && (out.axes & (1U << i)) ?
            normalized * r->config.direction[i] * r->config.max_rate_rad_s[i] : 0.0f;
    }
    return out;
}
