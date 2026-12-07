/* Explicit SYNTHETIC protocol fixture, not a physical motor profile. */
#include "feeder_drive.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static DmMitDriveConfig_s Config(void)
{
    return (DmMitDriveConfig_s){
        .protocol = {.esc_id = 1U, .master_id = 17U, .pmax_rad = 12.5f,
                     .vmax_rad_s = 30.0f, .tmax_nm = 10.0f,
                     .motor_torque_limit_nm = 0.5f, .joint_torque_limit_nm = 0.8f,
                     .motor_rad_per_joint_rad = 2.0f, .direction = 1,
                     .command_timeout_ms = 10U, .protocol_confirmed = true},
        .feedback_timeout_ms = 20U, .setup_timeout_ms = 3000U, .retry_ms = 2U,
        .temperature_limit_c = 80.0f, .position_zero_motor_rad = 0.0f,
        .position_wrap_rad = 0.0f, .encoder_confirmed = true};
}

int main(void)
{
    FeederDrive_s f;
    const DmMitDriveConfig_s c = Config();

    /* Unconfirmed protocol or encoder must fail closed. */
    DmMitDriveConfig_s u = c;
    u.protocol.protocol_confirmed = false;
    assert(!FeederDriveInit(&f, &u, 0.8f, 0U));
    u = c;
    u.encoder_confirmed = false;
    assert(!FeederDriveInit(&f, &u, 0.8f, 0U));

    /* Torque ceiling must be finite, positive and <= joint_torque_limit_nm. */
    assert(!FeederDriveInit(&f, &c, 0.0f, 0U));
    assert(!FeederDriveInit(&f, &c, -0.1f, 0U));
    assert(!FeederDriveInit(&f, &c, NAN, 0U));
    assert(!FeederDriveInit(&f, &c, 0.9f, 0U));

    /* Successful init: nonzero reference_id, ceiling clamped to joint limit. */
    assert(FeederDriveInit(&f, &c, 0.8f, 0U));
    assert(f.configured && f.reference_id == 1U && f.torque_limit_nm == 0.8f);

    /* Disk-domain feedback mapping on an OFF MIT frame at master_id=17.
     * Encoders at midpoint quantize to ~0 position/velocity (1-LSB residue). */
    DmMitFrame_s rx = {.id = 17U, .length = 8U, .data = {0x01, 0x7F, 0xFF, 0x7F, 0xF0, 0x00, 25, 30}};
    FeederDriveReceive(&f, &rx, 100U, 100U);
    FeederFeedback_s fb;
    FeederDriveGetFeedback(&f, &fb);
    assert(fb.valid && fb.reference_id == 1U);
    assert(fb.received_ms == 100U);
    assert(fabs(fb.angle_rad) < 1e-3);
    assert(fabsf(fb.rate_rad_s) < 1e-2f);
    assert(fabsf(fb.temperature_c - 30.0f) < 1e-6f); /* max(mos=25, rotor=30) */

    (void)u;
    puts("PASS feeder_drive: fail-closed config, torque ceiling bounds, nonzero reference_id, disk-domain feedback");
    return 0;
}