#include "hardware_config.h"
#include "virtual_hardware.h"
#include <assert.h>
#include <math.h>

static bool SendPitch(void *context, const DmMitFrame_s frames[2], uint8_t mask, bool emergency)
{
    assert(mask == (1U << GIMBAL_PITCH));
    return VirtualSend(context, frames, mask, emergency);
}

static void Advance(VirtualHardware_s *v, unsigned duration, unsigned mode, float stick)
{
    for (unsigned n = 0; n < duration; ++n)
    {
        if (n % 10U == 0U)
        {
            /* DT7 selects both axes. Only the installed Pitch axis may run. */
            VirtualRemote(v, mode, 2U, 0.0f, stick);
        }
        VirtualTick(v);
        if (v->now_ms % 2U == 0U)
        {
            VirtualControl(v, false);
        }
    }
}

int main(void)
{
    static VirtualHardware_s v;
    DualRuntimeConfig_s c = GimbalHardwareConfig();
    VirtualPlantConfig_s plant = VirtualPlantConfig();
    assert(c.control.installed_axes == (1U << GIMBAL_PITCH));
    assert(c.remote.manual_only && c.output_enabled);
    assert(c.drive[GIMBAL_YAW].protocol.esc_id == UINT16_MAX);
    assert(VirtualInit(&v, &c, &plant));
    v.runtime.send = SendPitch;
    assert(!v.runtime.status.motor_configured[GIMBAL_YAW]);
    assert(v.runtime.status.motor_configured[GIMBAL_PITCH]);

    Advance(&v, 3000U, 2U, 0.0f);
    assert(v.runtime.status.control.fault == 0U && v.runtime.status.motors_confirmed_off);
    Advance(&v, 100U, 1U, 0.0f);
    assert(v.runtime.status.control.enabled_mask == (1U << GIMBAL_PITCH));
    assert(v.runtime.status.motor_running_mask == (1U << GIMBAL_PITCH));
    Advance(&v, 400U, 1U, 0.5f);
    assert(v.torque_frames > 100U && fabsf(v.runtime.status.control.axis[GIMBAL_PITCH].torque_nm) > 0.001f);
    assert(v.runtime.status.control.fault == 0U && !v.runtime.status.motor_seen[GIMBAL_YAW]);
    assert(fabs(v.motor[GIMBAL_PITCH].angle) > 0.01);

    v.feedback_loss[GIMBAL_PITCH] = true;
    Advance(&v, 150U, 1U, 0.0f);
    assert(v.runtime.status.control.enabled_mask == 0U && v.runtime.status.control.needs_off);
    assert(v.runtime.status.control.fault && !v.motor[GIMBAL_PITCH].enabled);

    c.drive[GIMBAL_PITCH].protocol.master_id = c.drive[GIMBAL_PITCH].protocol.esc_id;
    assert(!DualRuntimeInit(&v.runtime, &c, SendPitch, &v, 0U));
    assert(!v.runtime.status.output_gate);
    c = GimbalHardwareConfig();
    c.control.axis[GIMBAL_PITCH].mechanical_max_rad = c.control.axis[GIMBAL_PITCH].mechanical_min_rad;
    assert(!DualRuntimeInit(&v.runtime, &c, SendPitch, &v, 0U));
    assert(!v.runtime.status.output_gate);
    return 0;
}
