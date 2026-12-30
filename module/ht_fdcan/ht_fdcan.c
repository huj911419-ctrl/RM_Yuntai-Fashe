/** @file ht_fdcan.c
 * @brief Portable HighTorque S2 (HTDW-5036-02-CNE) FDCAN codec implementation. */
#include "ht_fdcan.h"

#include <limits.h>
#include <math.h>
#include <string.h>

static uint32_t FormatType(HtFdcanFormat_e format)
{
    if (format == HT_FORMAT_TINT16)
    {
        return HT_FDCAN_TYPE_TINT16;
    }
    if (format == HT_FORMAT_TINT32)
    {
        return HT_FDCAN_TYPE_TINT32;
    }
    return 0UL;
}

static bool FormatValid(HtFdcanFormat_e format)
{
    return format == HT_FORMAT_TINT16 || format == HT_FORMAT_TINT32;
}

static bool ExpectedModelValid(const char *model)
{
    const char *nul = (const char *)memchr(model, '\0', HT_FDCAN_MODEL_MAX_LEN + 1U);
    if (nul == NULL || nul == model)
    {
        return false;
    }
    for (const char *p = model; p < nul; ++p)
    {
        unsigned char ch = (unsigned char)*p;
        if (ch < 0x20U || ch > 0x7EU)
        {
            return false;
        }
    }
    return true;
}

static double ClampDouble(double value, double lo, double hi)
{
    if (value < lo)
    {
        return lo;
    }
    if (value > hi)
    {
        return hi;
    }
    return value;
}

static void WriteU16LE(uint8_t *dst, uint16_t raw)
{
    dst[0] = (uint8_t)(raw & 0xFFU);
    dst[1] = (uint8_t)((raw >> 8U) & 0xFFU);
}

static void WriteU32LE(uint8_t *dst, uint32_t raw)
{
    dst[0] = (uint8_t)(raw & 0xFFU);
    dst[1] = (uint8_t)((raw >> 8U) & 0xFFU);
    dst[2] = (uint8_t)((raw >> 16U) & 0xFFU);
    dst[3] = (uint8_t)((raw >> 24U) & 0xFFU);
}

static int16_t ReadI16LE(const uint8_t *src)
{
    uint16_t raw = (uint16_t)src[0] | ((uint16_t)src[1] << 8U);
    int16_t value;
    memcpy(&value, &raw, sizeof(value));
    return value;
}

static int32_t ReadI32LE(const uint8_t *src)
{
    uint32_t raw = (uint32_t)src[0] | ((uint32_t)src[1] << 8U) |
                   ((uint32_t)src[2] << 16U) | ((uint32_t)src[3] << 24U);
    int32_t value;
    memcpy(&value, &raw, sizeof(value));
    return value;
}

static void WriteI16LE(uint8_t *dst, int16_t value)
{
    uint16_t raw;
    memcpy(&raw, &value, sizeof(raw));
    WriteU16LE(dst, raw);
}

static void WriteI32LE(uint8_t *dst, int32_t value)
{
    uint32_t raw;
    memcpy(&raw, &value, sizeof(raw));
    WriteU32LE(dst, raw);
}

static bool DoubleToI16Rounded(double value, int16_t *out)
{
    if (!isfinite(value))
    {
        return false;
    }
    double rounded = round(value);
    if (rounded < (double)INT16_MIN || rounded > (double)INT16_MAX)
    {
        return false;
    }
    *out = (int16_t)rounded;
    return true;
}

static bool DoubleToI16Trunc(double value, int16_t *out)
{
    if (!isfinite(value))
    {
        return false;
    }
    double truncated = trunc(value);
    if (truncated < (double)INT16_MIN || truncated > (double)INT16_MAX)
    {
        return false;
    }
    *out = (int16_t)truncated;
    return true;
}

static bool DoubleToI32Rounded(double value, int32_t *out)
{
    if (!isfinite(value))
    {
        return false;
    }
    double rounded = round(value);
    if (rounded < (double)INT32_MIN || rounded > (double)INT32_MAX)
    {
        return false;
    }
    *out = (int32_t)rounded;
    return true;
}

static bool DoubleToI32Trunc(double value, int32_t *out)
{
    if (!isfinite(value))
    {
        return false;
    }
    double truncated = trunc(value);
    if (truncated < (double)INT32_MIN || truncated > (double)INT32_MAX)
    {
        return false;
    }
    *out = (int32_t)truncated;
    return true;
}

static bool EncodeShortCommand(const HtFdcanConfig_s *config, HtFdcanFormat_e format,
                               uint8_t mode, uint8_t query, HtFdcanFrame_s *frame)
{
    if (frame == NULL)
    {
        return false;
    }
    memset(frame, 0, sizeof(*frame));
    if (!HtFdcanTransportConfigValid(config) || !FormatValid(format))
    {
        return false;
    }
    frame->id = HtFdcanTxId(FormatType(format), config->motor_id);
    frame->length = 2U;
    frame->fd_frame = !config->classic_can;
    frame->brs = config->classic_can ? false : config->use_brs;
    frame->data[0] = mode;
    frame->data[1] = query;
    /* Bytes [2..3] stay zero for STM32 HAL 32-bit Message RAM word copies. */
    return true;
}

bool HtFdcanTransportConfigValid(const HtFdcanConfig_s *config)
{
    if (config == NULL || !config->transport_confirmed)
    {
        return false;
    }
    if (config->motor_id < HT_FDCAN_MOTOR_ID_MIN || config->motor_id > HT_FDCAN_MOTOR_ID_MAX)
    {
        return false;
    }
    if (!ExpectedModelValid(config->expected_model) || !FormatValid(config->control_format))
    {
        return false;
    }
    if (config->classic_can && (config->control_format != HT_FORMAT_TINT16 || config->use_brs))
    {
        return false;
    }
    if (!isfinite(config->motor_rad_per_joint_rad) || config->motor_rad_per_joint_rad <= 0.0f)
    {
        return false;
    }
    if (config->direction != 1 && config->direction != -1)
    {
        return false;
    }
    if (!isfinite(config->velocity_limit_rad_s) || config->velocity_limit_rad_s <= 0.0f ||
        !isfinite(config->torque_ff_limit_nm) || config->torque_ff_limit_nm <= 0.0f ||
        !isfinite(config->kp_limit) || config->kp_limit < 0.0f ||
        !isfinite(config->kd_limit) || config->kd_limit < 0.0f)
    {
        return false;
    }
    if (config->command_timeout_ms == 0U || config->command_timeout_ms > 1000U)
    {
        return false;
    }

    double vel_scale = (config->control_format == HT_FORMAT_TINT16)
                           ? HT_FDCAN_TINT16_VEL_SCALE
                           : HT_FDCAN_TINT32_VEL_SCALE;
    double tqe_scale = (config->control_format == HT_FORMAT_TINT16)
                           ? HT_FDCAN_TINT16_TQE_SCALE
                           : HT_FDCAN_TINT32_TQE_SCALE;
    double gain_scale = (config->control_format == HT_FORMAT_TINT16)
                            ? HT_FDCAN_TINT16_GAIN_SCALE
                            : HT_FDCAN_TINT32_GAIN_SCALE;
    double int_max = (config->control_format == HT_FORMAT_TINT16)
                         ? (double)INT16_MAX
                         : (double)INT32_MAX;

    double ratio = (double)config->motor_rad_per_joint_rad;
    double ratio2 = ratio * ratio;
    if (!isfinite(ratio2) || ratio2 <= 0.0)
    {
        return false;
    }
    double motor_vel_rps_max = ((double)config->velocity_limit_rad_s * ratio) / HT_FDCAN_TWO_PI;
    double motor_kp_turn_max = ((double)config->kp_limit / ratio2) * HT_FDCAN_TWO_PI;
    double motor_kd_turn_max = ((double)config->kd_limit / ratio2) * HT_FDCAN_TWO_PI;

    if (motor_vel_rps_max * vel_scale > int_max ||
        (double)config->torque_ff_limit_nm * tqe_scale > int_max ||
        motor_kp_turn_max * gain_scale > int_max ||
        motor_kd_turn_max * gain_scale > int_max)
    {
        return false;
    }
    return true;
}

bool HtFdcanVelocityConfigValid(const HtFdcanConfig_s *config)
{
    return HtFdcanTransportConfigValid(config) &&
           config->velocity_protocol_confirmed &&
           config->global_torque_limit_confirmed &&
           config->comm_timeout_confirmed;
}

bool HtFdcanMitConfigValid(const HtFdcanConfig_s *config)
{
    return HtFdcanTransportConfigValid(config) &&
           !config->classic_can &&
           config->mit_protocol_confirmed &&
           config->global_torque_limit_confirmed &&
           config->comm_timeout_confirmed;
}

bool HtFdcanEncodeQueryModel(const HtFdcanConfig_s *config, HtFdcanFrame_s *frame)
{
    return EncodeShortCommand(config, HT_FORMAT_TINT16, HT_MODE_QUERY, HT_QUERY_MODEL, frame);
}

bool HtFdcanEncodeQueryVersion(const HtFdcanConfig_s *config, uint8_t query_code,
                               HtFdcanFrame_s *frame)
{
    if (query_code != HT_QUERY_FW_VERSION && query_code != HT_QUERY_HW_VERSION)
    {
        if (frame != NULL)
        {
            memset(frame, 0, sizeof(*frame));
        }
        return false;
    }
    return EncodeShortCommand(config, HT_FORMAT_TINT16, HT_MODE_QUERY, query_code, frame);
}

bool HtFdcanEncodeQueryState(const HtFdcanConfig_s *config, HtFdcanFormat_e format,
                             HtFdcanFrame_s *frame)
{
    return EncodeShortCommand(config, format, HT_MODE_QUERY, HT_QUERY_STATE, frame);
}

bool HtFdcanEncodeStop(const HtFdcanConfig_s *config, HtFdcanFormat_e format,
                       HtFdcanFrame_s *frame)
{
    return EncodeShortCommand(config, format, HT_MODE_STOP, HT_QUERY_STATE, frame);
}

bool HtFdcanEncodeBrake(const HtFdcanConfig_s *config, HtFdcanFormat_e format,
                        HtFdcanFrame_s *frame)
{
    return EncodeShortCommand(config, format, HT_MODE_BRAKE, HT_QUERY_STATE, frame);
}

bool HtFdcanEncodeVelocity(const HtFdcanConfig_s *config, float joint_velocity_rad_s,
                           bool closed_loop_permitted, uint32_t command_ms,
                           uint32_t now_ms, HtFdcanFrame_s *frame)
{
    if (frame == NULL)
    {
        return false;
    }
    memset(frame, 0, sizeof(*frame));
    if (!HtFdcanVelocityConfigValid(config) || !closed_loop_permitted ||
        !isfinite(joint_velocity_rad_s))
    {
        return false;
    }
    if ((uint32_t)(now_ms - command_ms) > config->command_timeout_ms)
    {
        return false;
    }

    double vlim = (double)config->velocity_limit_rad_s;
    double joint_vel = ClampDouble((double)joint_velocity_rad_s, -vlim, vlim);
    double motor_vel_rps = ((double)config->direction * joint_vel *
                            (double)config->motor_rad_per_joint_rad) / HT_FDCAN_TWO_PI;

    if (config->control_format == HT_FORMAT_TINT16)
    {
        int16_t vel_raw = 0;
        if (!DoubleToI16Trunc(motor_vel_rps * HT_FDCAN_TINT16_VEL_SCALE, &vel_raw))
        {
            memset(frame, 0, sizeof(*frame));
            return false;
        }
        frame->id = HtFdcanTxId(HT_FDCAN_TYPE_TINT16, config->motor_id);
        frame->length = 4U;
        frame->fd_frame = !config->classic_can;
        frame->brs = config->classic_can ? false : config->use_brs;
        frame->data[0] = (uint8_t)HT_MODE_VEL;
        frame->data[1] = (uint8_t)HT_QUERY_STATE;
        WriteI16LE(&frame->data[2], vel_raw);
        return true;
    }

    int32_t vel_raw = 0;
    if (!DoubleToI32Trunc(motor_vel_rps * HT_FDCAN_TINT32_VEL_SCALE, &vel_raw))
    {
        memset(frame, 0, sizeof(*frame));
        return false;
    }
    frame->id = HtFdcanTxId(HT_FDCAN_TYPE_TINT32, config->motor_id);
    frame->length = 6U;
    frame->fd_frame = true;
    frame->brs = config->use_brs;
    frame->data[0] = (uint8_t)HT_MODE_VEL;
    frame->data[1] = (uint8_t)HT_QUERY_STATE;
    WriteI32LE(&frame->data[2], vel_raw);
    /* Bytes [6..7] remain zero for STM32 HAL 32-bit Message RAM word copies. */
    return true;
}

bool HtFdcanEncodePositionRaw(const HtFdcanConfig_s *config, int32_t motor_pos_raw,
                              bool closed_loop_permitted, uint32_t command_ms,
                              uint32_t now_ms, HtFdcanFrame_s *frame)
{
    if (frame == NULL)
    {
        return false;
    }
    memset(frame, 0, sizeof(*frame));
    if (!HtFdcanVelocityConfigValid(config) || !closed_loop_permitted)
    {
        return false;
    }
    if ((uint32_t)(now_ms - command_ms) > config->command_timeout_ms)
    {
        return false;
    }
    if (config->control_format == HT_FORMAT_TINT16)
    {
        if (motor_pos_raw < (int32_t)INT16_MIN || motor_pos_raw > (int32_t)INT16_MAX)
        {
            return false;
        }
        frame->id = HtFdcanTxId(HT_FDCAN_TYPE_TINT16, config->motor_id);
        frame->length = 4U;
        frame->fd_frame = !config->classic_can;
        frame->brs = config->classic_can ? false : config->use_brs;
        frame->data[0] = (uint8_t)HT_MODE_POSITION;
        frame->data[1] = (uint8_t)HT_QUERY_STATE;
        WriteI16LE(&frame->data[2], (int16_t)motor_pos_raw);
        return true;
    }
    frame->id = HtFdcanTxId(HT_FDCAN_TYPE_TINT32, config->motor_id);
    frame->length = 6U;
    frame->fd_frame = true;
    frame->brs = config->use_brs;
    frame->data[0] = (uint8_t)HT_MODE_POSITION;
    frame->data[1] = (uint8_t)HT_QUERY_STATE;
    WriteI32LE(&frame->data[2], motor_pos_raw);
    return true;
}

bool HtFdcanEncodeMit(const HtFdcanConfig_s *config, float position_zero_rad,
                      const HtFdcanMitCommand_s *cmd, bool closed_loop_permitted,
                      uint32_t command_ms, uint32_t now_ms, HtFdcanFrame_s *frame)
{
    if (frame == NULL)
    {
        return false;
    }
    memset(frame, 0, sizeof(*frame));
    if (!HtFdcanMitConfigValid(config) || !closed_loop_permitted || cmd == NULL)
    {
        return false;
    }
    if (!isfinite(position_zero_rad) ||
        !isfinite(cmd->position_rad) || !isfinite(cmd->velocity_rad_s) ||
        !isfinite(cmd->torque_ff_nm) || !isfinite(cmd->kp) || !isfinite(cmd->kd))
    {
        return false;
    }
    if (cmd->kp < 0.0f || cmd->kd < 0.0f)
    {
        return false;
    }
    if ((uint32_t)(now_ms - command_ms) > config->command_timeout_ms)
    {
        return false;
    }

    double ratio = (double)config->motor_rad_per_joint_rad;
    double ratio2 = ratio * ratio;
    double dir = (double)config->direction;
    double limit = (double)config->torque_ff_limit_nm;

    double motor_pos_rad = (double)position_zero_rad + dir * (double)cmd->position_rad * ratio;
    double motor_vel_rad_s = dir * (double)cmd->velocity_rad_s * ratio;
    double joint_tqe = ClampDouble((double)cmd->torque_ff_nm, -limit, limit);
    double motor_tqe_nm = ClampDouble(dir * joint_tqe / ratio, -limit, limit);
    double joint_kp = ClampDouble((double)cmd->kp, 0.0, (double)config->kp_limit);
    double joint_kd = ClampDouble((double)cmd->kd, 0.0, (double)config->kd_limit);

    /* Official SDK v4.1.0: motor expects turn-based gains:
     *   kp_turn = kp_rad * 2*pi,  kd_turn = kd_rad * 2*pi
     * Verified on HTDW-5036-02-CNE bench (1%..3% match across 0.5..3.0 Nm/rad). */
    double motor_kp_turn = (joint_kp / ratio2) * HT_FDCAN_TWO_PI;
    double motor_kd_turn = (joint_kd / ratio2) * HT_FDCAN_TWO_PI;

    double motor_rev = motor_pos_rad / HT_FDCAN_TWO_PI;
    double motor_rev_s = motor_vel_rad_s / HT_FDCAN_TWO_PI;

    if (config->control_format == HT_FORMAT_TINT16)
    {
        int16_t pos_raw = 0;
        int16_t vel_raw = 0;
        int16_t tqe_raw = 0;
        int16_t kp_raw = 0;
        int16_t kd_raw = 0;
        if (!DoubleToI16Rounded(motor_rev * HT_FDCAN_TINT16_POS_SCALE, &pos_raw) ||
            !DoubleToI16Rounded(motor_rev_s * HT_FDCAN_TINT16_VEL_SCALE, &vel_raw) ||
            !DoubleToI16Trunc(motor_tqe_nm * HT_FDCAN_TINT16_TQE_SCALE, &tqe_raw) ||
            !DoubleToI16Trunc(motor_kp_turn * HT_FDCAN_TINT16_GAIN_SCALE, &kp_raw) ||
            !DoubleToI16Trunc(motor_kd_turn * HT_FDCAN_TINT16_GAIN_SCALE, &kd_raw))
        {
            memset(frame, 0, sizeof(*frame));
            return false;
        }
        frame->id = HtFdcanTxId(HT_FDCAN_TYPE_TINT16, config->motor_id);
        frame->length = 12U;
        frame->fd_frame = true;
        frame->brs = config->use_brs;
        frame->data[0] = (uint8_t)HT_MODE_MIT;
        frame->data[1] = (uint8_t)HT_QUERY_STATE;
        WriteI16LE(&frame->data[2], pos_raw);
        WriteI16LE(&frame->data[4], vel_raw);
        WriteI16LE(&frame->data[6], tqe_raw);
        WriteI16LE(&frame->data[8], kp_raw);
        WriteI16LE(&frame->data[10], kd_raw);
        return true;
    }

    int32_t pos_raw = 0;
    int32_t vel_raw = 0;
    int32_t tqe_raw = 0;
    int32_t kp_raw = 0;
    int32_t kd_raw = 0;
    if (!DoubleToI32Rounded(motor_rev * HT_FDCAN_TINT32_POS_SCALE, &pos_raw) ||
        !DoubleToI32Rounded(motor_rev_s * HT_FDCAN_TINT32_VEL_SCALE, &vel_raw) ||
        !DoubleToI32Trunc(motor_tqe_nm * HT_FDCAN_TINT32_TQE_SCALE, &tqe_raw) ||
        !DoubleToI32Trunc(motor_kp_turn * HT_FDCAN_TINT32_GAIN_SCALE, &kp_raw) ||
        !DoubleToI32Trunc(motor_kd_turn * HT_FDCAN_TINT32_GAIN_SCALE, &kd_raw))
    {
        memset(frame, 0, sizeof(*frame));
        return false;
    }
    frame->id = HtFdcanTxId(HT_FDCAN_TYPE_TINT32, config->motor_id);
    frame->length = 24U;
    frame->fd_frame = true;
    frame->brs = config->use_brs;
    frame->data[0] = (uint8_t)HT_MODE_MIT;
    frame->data[1] = (uint8_t)HT_QUERY_STATE;
    WriteI32LE(&frame->data[2], pos_raw);
    WriteI32LE(&frame->data[6], vel_raw);
    WriteI32LE(&frame->data[10], tqe_raw);
    WriteI32LE(&frame->data[14], kp_raw);
    WriteI32LE(&frame->data[18], kd_raw);
    /* Bytes [22..23] remain zero padding for 24-byte CAN-FD DLC. */
    return true;
}

bool HtFdcanDecodeModel(const HtFdcanConfig_s *config, const HtFdcanFrame_s *frame,
                        HtFdcanModelReply_s *out)
{
    if (out == NULL)
    {
        return false;
    }
    memset(out, 0, sizeof(*out));
    if (!HtFdcanTransportConfigValid(config) || config->classic_can || frame == NULL || !frame->fd_frame)
    {
        return false;
    }
    if (frame->id != HtFdcanRxId(HT_FDCAN_TYPE_TINT16, config->motor_id) ||
        frame->length < 4U || frame->length > HT_FDCAN_MAX_DATA_LEN ||
        frame->data[0] != (uint8_t)HT_QUERY_MODEL)
    {
        return false;
    }
    uint8_t name_len = frame->data[1];
    if (name_len == 0U || name_len > HT_FDCAN_MODEL_MAX_LEN ||
        (uint32_t)(2U + name_len) > (uint32_t)frame->length)
    {
        return false;
    }
    out->length = name_len;
    memcpy(out->model, &frame->data[2], name_len);
    out->model[name_len] = '\0';
    out->matches_expected = (strcmp(out->model, config->expected_model) == 0);
    return true;
}

bool HtFdcanDecodeVersion(const HtFdcanConfig_s *config, const HtFdcanFrame_s *frame,
                          uint8_t expected_query, HtFdcanVersion_s *out)
{
    if (out == NULL)
    {
        return false;
    }
    memset(out, 0, sizeof(*out));
    if (expected_query != HT_QUERY_FW_VERSION && expected_query != HT_QUERY_HW_VERSION)
    {
        return false;
    }
    if (!HtFdcanTransportConfigValid(config) || frame == NULL ||
        frame->fd_frame != !config->classic_can)
    {
        return false;
    }
    if (frame->id != HtFdcanRxId(HT_FDCAN_TYPE_TINT16, config->motor_id) ||
        frame->length < 4U || frame->length > HT_FDCAN_MAX_DATA_LEN ||
        frame->data[0] != expected_query)
    {
        return false;
    }
    /* Official SDK v4.1.0 byte order: query | patch | minor | major. */
    out->patch = frame->data[1];
    out->minor = frame->data[2];
    out->major = frame->data[3];
    return true;
}

bool HtFdcanDecodeState(const HtFdcanConfig_s *config, const HtFdcanFrame_s *frame,
                        uint32_t received_ms, HtFdcanFeedback_s *out)
{
    if (out == NULL)
    {
        return false;
    }
    memset(out, 0, sizeof(*out));
    if (!HtFdcanTransportConfigValid(config) || frame == NULL ||
        frame->fd_frame != !config->classic_can ||
        frame->length > HT_FDCAN_MAX_DATA_LEN)
    {
        return false;
    }
    if (frame->id == HtFdcanRxId(HT_FDCAN_TYPE_TINT32, config->motor_id))
    {
        if (frame->length < 16U || frame->data[0] != (uint8_t)HT_QUERY_STATE)
        {
            return false;
        }
        int32_t pos = ReadI32LE(&frame->data[3]);
        int32_t vel = ReadI32LE(&frame->data[7]);
        int32_t tqe = ReadI32LE(&frame->data[11]);
        double pos_rev = (double)pos / HT_FDCAN_TINT32_POS_SCALE;
        double vel_rev_s = (double)vel / HT_FDCAN_TINT32_VEL_SCALE;
        double tqe_nm = (double)tqe / HT_FDCAN_TINT32_TQE_SCALE;
        *out = (HtFdcanFeedback_s){
            .format = HT_FORMAT_TINT32,
            .mode = frame->data[1],
            .fault_code = frame->data[2],
            .position_raw = pos,
            .velocity_raw = vel,
            .torque_raw = tqe,
            .position_rev = pos_rev,
            .position_rad = pos_rev * HT_FDCAN_TWO_PI,
            .velocity_rev_s = (float)vel_rev_s,
            .velocity_rad_s = (float)(vel_rev_s * HT_FDCAN_TWO_PI),
            .torque_nm = (float)tqe_nm,
            .received_ms = received_ms
        };
        return true;
    }
    if (frame->id == HtFdcanRxId(HT_FDCAN_TYPE_TINT16, config->motor_id))
    {
        uint8_t min_len = config->classic_can ? 8U : 12U;
        if (frame->length < min_len || frame->data[0] != (uint8_t)HT_QUERY_STATE)
        {
            return false;
        }
        int16_t pos = ReadI16LE(&frame->data[3]);
        int16_t vel = ReadI16LE(&frame->data[5]);
        int16_t tqe = (frame->length >= 9U) ? ReadI16LE(&frame->data[7]) : 0;
        double pos_rev = (double)pos / HT_FDCAN_TINT16_POS_SCALE;
        double vel_rev_s = (double)vel / HT_FDCAN_TINT16_VEL_SCALE;
        double tqe_nm = (double)tqe / HT_FDCAN_TINT16_TQE_SCALE;
        *out = (HtFdcanFeedback_s){
            .format = HT_FORMAT_TINT16,
            .mode = frame->data[1],
            .fault_code = frame->data[2],
            .position_raw = (int32_t)pos,
            .velocity_raw = (int32_t)vel,
            .torque_raw = (int32_t)tqe,
            .position_rev = pos_rev,
            .position_rad = pos_rev * HT_FDCAN_TWO_PI,
            .velocity_rev_s = (float)vel_rev_s,
            .velocity_rad_s = (float)(vel_rev_s * HT_FDCAN_TWO_PI),
            .torque_nm = (float)tqe_nm,
            .received_ms = received_ms
        };
        return true;
    }
    return false;
}
