#include "gimbal_vision.h"
#include <math.h>
#include <string.h>

bool GimbalVisionInit(GimbalVision_s *v, const GimbalVisionConfig_s *c)
{
    if (v == NULL)
    {
        return false;
    }
    memset(v, 0, sizeof(*v));
    if (c == NULL || !c->contract_confirmed || !isfinite(c->radians_per_angle_unit) ||
        c->radians_per_angle_unit <= 0.0f || !isfinite(c->radians_per_rate_unit) ||
        c->radians_per_rate_unit <= 0.0f || c->timeout_ms == 0U || c->timeout_ms > 1000U)
    {
        return false;
    }
    v->config = *c;
    v->configured = true;
    return true;
}

bool GimbalVisionReceiveByte(GimbalVision_s *v, uint8_t byte, uint32_t stamp,
                             uint32_t reference_id, double anchor)
{
    if (v == NULL || !v->configured)
    {
        return false;
    }
    if (reference_id != v->config.reference_id)
    {
        v->target.valid = false;
        v->loss_latched = true;
        return false;
    }
    if (v->count > 0U && stamp - v->last_byte_ms > v->config.timeout_ms)
    {
        v->count = 0U;
    }
    v->last_byte_ms = stamp;
    if (v->count == 0U && byte != VISION_SEND_FRAME_SOF)
    {
        return false;
    }
    v->bytes[v->count++] = byte;
    if (v->count < sizeof(v->bytes))
    {
        return false;
    }
    Vision_Rx_Frame_s raw;
    uint8_t sequence;
    if (!VisionUnpackRxFrameWithSequence(v->bytes, sizeof(v->bytes), &raw, &sequence))
    {
        v->target.valid = false;
        v->loss_latched = true;
        /* Resynchronize without losing a possible SOF inside a corrupt packet. */
        size_t skip = 1U;
        while (skip < v->count && v->bytes[skip] != VISION_SEND_FRAME_SOF)
        {
            ++skip;
        }
        v->count -= skip;
        memmove(v->bytes, v->bytes + skip, v->count);
        return false;
    }
    v->count = 0U;
    uint8_t delta = (uint8_t)(sequence - v->last_sequence);
    if (v->have_sequence && (delta == 0U || delta >= 128U))
    {
        return false; /* Duplicate/reordered packets cannot refresh time. */
    }
    v->have_sequence = true;
    v->last_sequence = sequence;
    if (v->target.valid && stamp - v->target.received_ms > v->config.timeout_ms)
    {
        /* A fresh packet cannot hide expiry between two controller polls. */
        v->loss_latched = true;
    }
    GimbalVisionTarget_s target =
    {
        .angle_rad = {(double)raw.yaw * v->config.radians_per_angle_unit,
                      (double)raw.pitch * v->config.radians_per_angle_unit},
        .received_ms = stamp, .sequence = sequence, .reference_id = reference_id,
        .valid_for_ms = v->config.timeout_ms, .frame = GIMBAL_FRAME_RELATIVE_INERTIAL,
        .valid = raw.if_get == 1
    };
    if (v->config.yaw_wrapped)
    {
        target.angle_rad[GIMBAL_YAW] = anchor + remainder(target.angle_rad[GIMBAL_YAW] - anchor, 6.283185307179586);
    }
    if (v->config.yaw_rate_trusted)
    {
        target.rate_valid_mask = 1U << GIMBAL_YAW;
        target.rate_rad_s[GIMBAL_YAW] = raw.yaw_speed * v->config.radians_per_rate_unit;
        target.valid = target.valid && isfinite(target.rate_rad_s[GIMBAL_YAW]);
    }
    target.valid = target.valid && isfinite(target.angle_rad[0]) && isfinite(target.angle_rad[1]) &&
                   fabs(target.angle_rad[GIMBAL_PITCH]) < 1.5707963267948966;
    v->loss_latched = v->loss_latched || !target.valid;
    target.valid = target.valid && !v->loss_latched;
    v->target = target;
    return true;
}

GimbalVisionTarget_s GimbalVisionSnapshot(const GimbalVision_s *v, uint32_t now)
{
    GimbalVisionTarget_s result = {0};
    if (v != NULL && v->configured)
    {
        result = v->target;
        result.valid = result.valid && now - result.received_ms <= v->config.timeout_ms;
    }
    return result;
}
