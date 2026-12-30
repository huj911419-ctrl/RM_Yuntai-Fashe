/** @file dge_vision.c
 *  @brief Pure C11 codec for the DGE_hero io::CBoard USB CDC binary protocol. */
#include "dge_vision.h"
#include "crc_ref.h"
#include <math.h>
#include <string.h>

#define DGE_TWO_PI 6.28318530717958647692

static int16_t ClampScaledI16(double value, double scale)
{
    double s = value * scale;
    if (!isfinite(s))
    {
        return 0;
    }
    if (s > 32767.0)
    {
        return 32767;
    }
    if (s < -32767.0)
    {
        return -32767;
    }
    return (int16_t)s;
}

static uint16_t ClampU16(uint32_t value)
{
    return value > 65535U ? 65535U : (uint16_t)value;
}

static void WriteI16LE(uint8_t *dst, int16_t value)
{
    uint16_t u = (uint16_t)value;
    dst[0] = (uint8_t)(u & 0xFFU);
    dst[1] = (uint8_t)((u >> 8U) & 0xFFU);
}

static void WriteU16LE(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

static int16_t ReadI16LE(const uint8_t *src)
{
    uint16_t u = (uint16_t)src[0] | ((uint16_t)src[1] << 8U);
    int16_t v;
    memcpy(&v, &u, sizeof(v));
    return v;
}

void DgeVisionQuaternionFromAttitude(const float att_q[4], float dge_q[4])
{
    if (dge_q == NULL)
    {
        return;
    }
    if (att_q == NULL ||
        !isfinite(att_q[0]) || !isfinite(att_q[1]) ||
        !isfinite(att_q[2]) || !isfinite(att_q[3]))
    {
        dge_q[0] = 1.0f;
        dge_q[1] = 0.0f;
        dge_q[2] = 0.0f;
        dge_q[3] = 0.0f;
        return;
    }
    double norm_sq = (double)att_q[0] * att_q[0] + (double)att_q[1] * att_q[1] +
                     (double)att_q[2] * att_q[2] + (double)att_q[3] * att_q[3];
    if (!isfinite(norm_sq) || norm_sq < 0.25)
    {
        dge_q[0] = 1.0f;
        dge_q[1] = 0.0f;
        dge_q[2] = 0.0f;
        dge_q[3] = 0.0f;
        return;
    }
    double inv_n = 1.0 / sqrt(norm_sq);
    dge_q[0] = (float)((double)att_q[0] * inv_n);
    dge_q[1] = (float)(-(double)att_q[1] * inv_n);
    dge_q[2] = (float)(-(double)att_q[2] * inv_n);
    dge_q[3] = (float)((double)att_q[3] * inv_n);
}

bool DgeVisionEncodeImu(const float dge_q[4], uint8_t out[DGE_VISION_IMU_LEN])
{
    if (dge_q == NULL || out == NULL)
    {
        return false;
    }
    if (!isfinite(dge_q[0]) || !isfinite(dge_q[1]) ||
        !isfinite(dge_q[2]) || !isfinite(dge_q[3]))
    {
        return false;
    }
    double norm_sq = (double)dge_q[0] * dge_q[0] + (double)dge_q[1] * dge_q[1] +
                     (double)dge_q[2] * dge_q[2] + (double)dge_q[3] * dge_q[3];
    if (!isfinite(norm_sq) || fabs(norm_sq - 1.0) > 0.1)
    {
        return false;
    }
    out[0] = DGE_VISION_IMU_HEADER;
    WriteI16LE(&out[1], ClampScaledI16(dge_q[0], 10000.0));
    WriteI16LE(&out[3], ClampScaledI16(dge_q[1], 10000.0));
    WriteI16LE(&out[5], ClampScaledI16(dge_q[2], 10000.0));
    WriteI16LE(&out[7], ClampScaledI16(dge_q[3], 10000.0));
    out[9] = DGE_VISION_IMU_TAIL;
    return true;
}

bool DgeVisionEncodeStatus(const DgeVisionStatus_s *st, uint8_t out[DGE_VISION_STATUS_LEN])
{
    if (st == NULL || out == NULL)
    {
        return false;
    }
    out[0] = DGE_VISION_STATUS_HEADER;
    WriteI16LE(&out[1], ClampScaledI16(st->bullet_speed_mps, 100.0));
    WriteI16LE(&out[3], (int16_t)st->mode);
    WriteI16LE(&out[5], 0);
    WriteI16LE(&out[7], ClampScaledI16(st->ft_angle_rad, 10000.0));
    return true;
}

bool DgeVisionEncodeExtStatus(const DgeVisionStatus_s *st, uint8_t out[DGE_VISION_EXT_STATUS_LEN])
{
    if (st == NULL || out == NULL)
    {
        return false;
    }
    out[0] = DGE_VISION_EXT_STATUS_HEADER;
    WriteI16LE(&out[1], ClampScaledI16(st->bullet_speed_mps, 100.0));
    out[3] = st->mode;
    out[4] = st->shooter_ready ? 1U : 0U;
    WriteU16LE(&out[5], ClampU16(st->shot_count));
    WriteI16LE(&out[7], ClampScaledI16(st->vx_self_mps, 1000.0));
    WriteI16LE(&out[9], ClampScaledI16(st->vy_self_mps, 1000.0));
    WriteI16LE(&out[11], ClampScaledI16(st->ft_angle_rad, 10000.0));
    out[13] = 0U;
    out[14] = Get_CRC8_Check_Sum(out, 14U, 0xFFU);
    out[15] = DGE_VISION_EXT_STATUS_TAIL;
    return true;
}

void DgeVisionParserInit(DgeVisionParser_s *p)
{
    if (p != NULL)
    {
        memset(p, 0, sizeof(*p));
    }
}

static void ResyncToNextHeader(DgeVisionParser_s *p)
{
    for (uint8_t i = 1U; i < p->count; ++i)
    {
        if (p->buf[i] == DGE_VISION_CTRL_HEADER || p->buf[i] == DGE_VISION_EXT_CTRL_HEADER)
        {
            p->count = (uint8_t)(p->count - i);
            memmove(p->buf, p->buf + i, p->count);
            return;
        }
    }
    p->count = 0U;
}

DgeVisionParseResult_e DgeVisionParserPush(DgeVisionParser_s *p, uint8_t byte,
                                           uint32_t received_ms, DgeVisionCmd_s *out)
{
    if (p == NULL)
    {
        return DGE_VISION_PARSE_NONE;
    }
    if (p->count == 0U &&
        byte != DGE_VISION_CTRL_HEADER &&
        byte != DGE_VISION_EXT_CTRL_HEADER)
    {
        return DGE_VISION_PARSE_NONE;
    }
    if (p->count < DGE_VISION_EXT_CTRL_LEN)
    {
        p->buf[p->count++] = byte;
    }
    else
    {
        ResyncToNextHeader(p);
        ++p->rx_bad;
        return DGE_VISION_PARSE_REJECTED;
    }

    const uint8_t hdr = p->buf[0];
    if (hdr == DGE_VISION_CTRL_HEADER)
    {
        if (p->count < DGE_VISION_CTRL_LEN)
        {
            return DGE_VISION_PARSE_NONE;
        }
        bool ok = (p->buf[7] == DGE_VISION_CTRL_TAIL) &&
                  (p->buf[1] <= 1U) &&
                  (p->buf[2] <= 1U);
        if (!ok)
        {
            ResyncToNextHeader(p);
            ++p->rx_bad;
            return DGE_VISION_PARSE_REJECTED;
        }
        if (out != NULL)
        {
            *out = (DgeVisionCmd_s){
                .control = (p->buf[1] != 0U),
                .shoot = (p->buf[2] != 0U),
                .extended = false,
                .shoot_seq = 0U,
                .yaw_rad = (float)((double)ReadI16LE(&p->buf[3]) / 10000.0),
                .pitch_rad = (float)((double)ReadI16LE(&p->buf[5]) / 10000.0),
                .yaw_vel_rad_s = 0.0f,
                .pitch_vel_rad_s = 0.0f,
                .received_ms = received_ms
            };
        }
        p->count = 0U;
        ++p->rx_cc;
        return DGE_VISION_PARSE_ACCEPTED;
    }

    if (hdr == DGE_VISION_EXT_CTRL_HEADER)
    {
        if (p->count < DGE_VISION_EXT_CTRL_LEN)
        {
            return DGE_VISION_PARSE_NONE;
        }
        bool ok = (p->buf[13] == DGE_VISION_EXT_CTRL_TAIL) &&
                  (p->buf[1] <= 1U) &&
                  (p->buf[2] <= 1U) &&
                  (Get_CRC8_Check_Sum(p->buf, 12U, 0xFFU) == p->buf[12]);
        if (!ok)
        {
            ResyncToNextHeader(p);
            ++p->rx_bad;
            return DGE_VISION_PARSE_REJECTED;
        }
        if (out != NULL)
        {
            *out = (DgeVisionCmd_s){
                .control = (p->buf[1] != 0U),
                .shoot = (p->buf[2] != 0U),
                .extended = true,
                .shoot_seq = p->buf[3],
                .yaw_rad = (float)((double)ReadI16LE(&p->buf[4]) / 10000.0),
                .pitch_rad = (float)((double)ReadI16LE(&p->buf[6]) / 10000.0),
                .yaw_vel_rad_s = (float)((double)ReadI16LE(&p->buf[8]) / 1000.0),
                .pitch_vel_rad_s = (float)((double)ReadI16LE(&p->buf[10]) / 1000.0),
                .received_ms = received_ms
            };
        }
        p->count = 0U;
        ++p->rx_cd;
        return DGE_VISION_PARSE_ACCEPTED;
    }

    ResyncToNextHeader(p);
    ++p->rx_bad;
    return DGE_VISION_PARSE_REJECTED;
}

bool DgeVisionCmdToImuWorld(const DgeVisionCmd_s *cmd,
                            float pitch_min_rad, float pitch_max_rad,
                            DgeVisionTargetOut_s *out)
{
    if (cmd == NULL || out == NULL)
    {
        return false;
    }
    if (!isfinite(cmd->yaw_rad) || !isfinite(cmd->pitch_rad) ||
        !isfinite(cmd->yaw_vel_rad_s) || !isfinite(cmd->pitch_vel_rad_s) ||
        !isfinite(pitch_min_rad) || !isfinite(pitch_max_rad) ||
        pitch_min_rad > pitch_max_rad)
    {
        return false;
    }
    if (fabsf(cmd->yaw_rad) > 3.30f || fabsf(cmd->pitch_rad) > 1.48f)
    {
        return false;
    }
    /* DGE_hero pitch is negative UP; fashejigou pitch is positive UP. */
    float target_imu_pitch = -cmd->pitch_rad;
    if (target_imu_pitch < pitch_min_rad)
    {
        target_imu_pitch = pitch_min_rad;
    }
    if (target_imu_pitch > pitch_max_rad)
    {
        target_imu_pitch = pitch_max_rad;
    }
    out->yaw_rad = (double)cmd->yaw_rad;
    out->pitch_rad = (double)target_imu_pitch;
    out->vel_valid = cmd->extended;
    out->yaw_vel_rad_s = cmd->extended ? cmd->yaw_vel_rad_s : 0.0f;
    out->pitch_vel_rad_s = cmd->extended ? (-cmd->pitch_vel_rad_s) : 0.0f;
    return isfinite(out->yaw_rad) && isfinite(out->pitch_rad) &&
           isfinite(out->yaw_vel_rad_s) && isfinite(out->pitch_vel_rad_s);
}

bool DgeVisionMapTargetToGimbal(const DgeVisionCmd_s *cmd,
                                float imu_yaw_rad, float imu_pitch_rad,
                                double ctrl_yaw_rad, double ctrl_pitch_rad,
                                float pitch_min_rad, float pitch_max_rad,
                                DgeVisionTargetOut_s *out)
{
    if (cmd == NULL || out == NULL)
    {
        return false;
    }
    if (!isfinite(cmd->yaw_rad) || !isfinite(cmd->pitch_rad) ||
        !isfinite(cmd->yaw_vel_rad_s) || !isfinite(cmd->pitch_vel_rad_s) ||
        !isfinite(imu_yaw_rad) || !isfinite(imu_pitch_rad) ||
        !isfinite(ctrl_yaw_rad) || !isfinite(ctrl_pitch_rad) ||
        !isfinite(pitch_min_rad) || !isfinite(pitch_max_rad) ||
        pitch_min_rad > pitch_max_rad)
    {
        return false;
    }
    if (fabsf(cmd->yaw_rad) > 3.30f || fabsf(cmd->pitch_rad) > 1.48f)
    {
        return false;
    }
    /* DGE_hero pitch is negative UP; fashejigou pitch is positive UP. */
    float target_imu_pitch = -cmd->pitch_rad;
    if (target_imu_pitch < pitch_min_rad)
    {
        target_imu_pitch = pitch_min_rad;
    }
    if (target_imu_pitch > pitch_max_rad)
    {
        target_imu_pitch = pitch_max_rad;
    }
    double yaw_err = remainder((double)cmd->yaw_rad - (double)imu_yaw_rad, DGE_TWO_PI);
    double pitch_err = (double)target_imu_pitch - (double)imu_pitch_rad;
    out->yaw_rad = ctrl_yaw_rad + yaw_err;
    out->pitch_rad = ctrl_pitch_rad + pitch_err;
    out->vel_valid = cmd->extended;
    out->yaw_vel_rad_s = cmd->extended ? cmd->yaw_vel_rad_s : 0.0f;
    out->pitch_vel_rad_s = cmd->extended ? (-cmd->pitch_vel_rad_s) : 0.0f;
    return isfinite(out->yaw_rad) && isfinite(out->pitch_rad) &&
           isfinite(out->yaw_vel_rad_s) && isfinite(out->pitch_vel_rad_s);
}
