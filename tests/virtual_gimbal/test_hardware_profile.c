#include "hardware_config.h"
#include <assert.h>

static bool Forbidden(void *context, const DmMitFrame_s frames[2], uint8_t mask, bool emergency)
{
    (void)context;
    (void)frames;
    (void)mask;
    (void)emergency;
    assert(0 && "uncommissioned production profile attempted output");
    return false;
}

int main(void)
{
    DualRuntimeConfig_s c = GimbalHardwareConfig();
    assert(c.remote.manual_only);
    assert(!c.output_enabled && !c.installation_confirmed && !c.control.hardware_confirmed);
    for (unsigned i = 0U; i < 2U; ++i)
    {
        assert(c.drive[i].protocol.esc_id == UINT16_MAX && c.drive[i].protocol.master_id == UINT16_MAX);
        assert(!c.drive[i].encoder_confirmed && !c.drive[i].protocol.protocol_confirmed);
        assert(c.drive[i].protocol.motor_torque_limit_nm == 0.0f && c.drive[i].protocol.joint_torque_limit_nm == 0.0f);
        assert(!DmMitConfigValid(&c.drive[i].protocol));
    }
    const DmMitConfig_s *pitch = &c.drive[GIMBAL_PITCH].protocol;
    const DmMitConfig_s *yaw = &c.drive[GIMBAL_YAW].protocol;
    assert(pitch->pmax_rad == 12.5f && pitch->vmax_rad_s == 30.0f && pitch->tmax_nm == 10.0f);
    assert(yaw->pmax_rad == 0.0f && yaw->vmax_rad_s == 0.0f && yaw->tmax_nm == 0.0f);
    DualRuntime_s r;
    assert(!DualRuntimeInit(&r, &c, Forbidden, NULL, 0U));
    DualRuntimeVisionByte(&r, 0xA5U, 0U);
    assert(!r.status.vision_bytes && !r.status.vision_updates && !r.vision.configured);
    for (unsigned n = 0U; n < 10000U; n += 2U)
    {
        DualRuntimeStep(&r, n);
        assert(!r.status.output_gate && r.status.control.enabled_mask == 0U);
    }
    return 0;
}
