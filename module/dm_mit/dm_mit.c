#include "dm_mit.h"
#include <math.h>
#include <string.h>

enum { CAN_STANDARD_MAX = 0x7FFU, POSITION_CODES = 65535U, RATE_TORQUE_CODES = 4095U };

bool DmMitConfigValid(const DmMitConfig_s *c)
{
    return c != NULL && c->protocol_confirmed && c->esc_id < CAN_STANDARD_MAX &&
        c->master_id > 0U && c->master_id < CAN_STANDARD_MAX && c->master_id != c->esc_id &&
        isfinite(c->pmax_rad) && c->pmax_rad > 0.0f &&
        isfinite(c->vmax_rad_s) && c->vmax_rad_s > 0.0f &&
        isfinite(c->tmax_nm) && c->tmax_nm > 0.0f &&
        isfinite(c->motor_torque_limit_nm) && c->motor_torque_limit_nm >= c->tmax_nm / RATE_TORQUE_CODES &&
        c->motor_torque_limit_nm <= c->tmax_nm &&
        isfinite(c->joint_torque_limit_nm) && c->joint_torque_limit_nm > 0.0f &&
        isfinite(c->motor_rad_per_joint_rad) && c->motor_rad_per_joint_rad > 0.0f &&
        c->joint_torque_limit_nm / (double)c->motor_rad_per_joint_rad >= c->tmax_nm / RATE_TORQUE_CODES &&
        (c->direction == 1 || c->direction == -1) &&
        c->command_timeout_ms > 0U && c->command_timeout_ms <= 100U;
}

bool DmMitEncodeTorque(const DmMitConfig_s *c, float joint_torque, bool permitted,
                        uint32_t command_ms, uint32_t now, DmMitFrame_s *frame)
{
    if (frame == NULL)
    {
        return false;
    }
    memset(frame, 0, sizeof(*frame));
    if (!DmMitConfigValid(c) || !permitted || !isfinite(joint_torque) ||
        now - command_ms > c->command_timeout_ms)
    {
        return false;
    }
    double joint = fmin(c->joint_torque_limit_nm, fmax(-c->joint_torque_limit_nm, joint_torque));
    double motor = c->direction * joint / c->motor_rad_per_joint_rad;
    motor = fmin(c->motor_torque_limit_nm, fmax(-c->motor_torque_limit_nm, motor));
    double raw = (motor / c->tmax_nm + 1.0) * (0.5 * RATE_TORQUE_CODES);
    uint16_t torque = (uint16_t)(motor < 0.0 ? ceil(raw) : floor(raw));
    /* Zero position/velocity quantize to the lower midpoint. Kp/Kd exactly zero. */
    uint16_t position = POSITION_CODES / 2U;
    uint16_t rate = RATE_TORQUE_CODES / 2U;
    frame->id = c->esc_id;
    frame->length = 8U;
    frame->data[0] = (uint8_t)(position >> 8);
    frame->data[1] = (uint8_t)position;
    frame->data[2] = (uint8_t)(rate >> 4);
    frame->data[3] = (uint8_t)((rate & 0xFU) << 4);
    frame->data[6] = (uint8_t)(torque >> 8);
    frame->data[7] = (uint8_t)torque;
    return true;
}

static float Decode(uint16_t raw, unsigned codes, float range)
{
    return (float)(((2.0 * raw) / codes - 1.0) * range);
}

bool DmMitDecode(const DmMitConfig_s *c, const DmMitFrame_s *frame,
                  uint32_t stamp, DmMitFeedback_s *feedback)
{
    if (feedback == NULL)
    {
        return false;
    }
    memset(feedback, 0, sizeof(*feedback));
    if (!DmMitConfigValid(c) || frame == NULL || frame->length != 8U ||
        frame->id != c->master_id || (frame->data[0] & 0xFU) != (c->esc_id & 0xFU))
    {
        return false;
    }
    const uint8_t *b = frame->data;
    uint16_t position = ((uint16_t)b[1] << 8) | b[2];
    uint16_t rate = ((uint16_t)b[3] << 4) | (b[4] >> 4);
    uint16_t torque = ((uint16_t)(b[4] & 0xFU) << 8) | b[5];
    *feedback = (DmMitFeedback_s)
    {
        .raw_motor_position_rad = Decode(position, POSITION_CODES, c->pmax_rad),
        .motor_velocity_rad_s = Decode(rate, RATE_TORQUE_CODES, c->vmax_rad_s),
        .motor_torque_nm = Decode(torque, RATE_TORQUE_CODES, c->tmax_nm),
        .received_ms = stamp, .state = b[0] >> 4,
        .mos_temperature_c = b[6], .rotor_temperature_c = b[7], .on = (b[0] >> 4) == 1U
    };
    return true;
}
