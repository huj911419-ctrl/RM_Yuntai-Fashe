#include "hardware_config.h"
#include "gimbal_dual_config.h"
#include "bench_features.h"

DualRuntimeConfig_s GimbalHardwareConfig(void)
{
    DualRuntimeConfig_s config = {0};
    config.control = GimbalDualUncommissionedConfig();
    config.remote = (DualRemoteConfig_s){.channel = {0U, 1U}, .direction = {1, 1},
        .max_rate_rad_s = {1.0f, 1.0f}, .deadband = 80.0f / 660.0f, .expo = 0.5f, .timeout_ms = 100U,
        .manual_only = true};
    config.minimum_cos_pitch = 0.2f;
    config.installation_confirmed = false;
    /* Keep false until the separately recorded calibration/commissioning is
     * complete. The observe image additionally compiles OUT hardware sending. */
    config.output_enabled = false;
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        config.drive[i].protocol.esc_id = UINT16_MAX;
        config.drive[i].protocol.master_id = UINT16_MAX;
        config.drive[i].protocol.command_timeout_ms = 10U;
        config.drive[i].feedback_timeout_ms = 100U;
        config.drive[i].setup_timeout_ms = 2000U;
        config.drive[i].retry_ms = 20U;
    }
    config.drive[GIMBAL_PITCH].protocol.pmax_rad = GIMBAL_PITCH_MIT_PMAX_RAD;
    config.drive[GIMBAL_PITCH].protocol.vmax_rad_s = GIMBAL_PITCH_MIT_VMAX_RAD_S;
    config.drive[GIMBAL_PITCH].protocol.tmax_nm = GIMBAL_PITCH_MIT_TMAX_NM;
    if (!BENCH_ENABLE_YAW || !BENCH_ENABLE_PITCH || !BENCH_ENABLE_REMOTE || !BENCH_ATTITUDE_ACTIVE)
    {
        config.control.hardware_confirmed = false;
        config.output_enabled = false;
    }
    return config;
}
