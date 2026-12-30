/** @file dge_vision.h
 *  @brief Pure C11 codec for the DGE_hero io::CBoard USB CDC binary protocol.
 *         Zero HAL/RTOS/vendor dependencies. */
#ifndef DGE_VISION_H
#define DGE_VISION_H

#include <stdbool.h>
#include <stdint.h>

enum
{
    DGE_VISION_IMU_HEADER        = 0xAAU,
    DGE_VISION_IMU_TAIL          = 0xDDU,
    DGE_VISION_IMU_LEN           = 10U,

    DGE_VISION_STATUS_HEADER     = 0xBBU,
    DGE_VISION_STATUS_LEN        = 9U,

    DGE_VISION_EXT_STATUS_HEADER = 0xBCU,
    DGE_VISION_EXT_STATUS_TAIL   = 0xEEU,
    DGE_VISION_EXT_STATUS_LEN    = 16U,

    DGE_VISION_CTRL_HEADER       = 0xCCU,
    DGE_VISION_CTRL_TAIL         = 0xEEU,
    DGE_VISION_CTRL_LEN          = 8U,

    DGE_VISION_EXT_CTRL_HEADER   = 0xCDU,
    DGE_VISION_EXT_CTRL_TAIL     = 0xEEU,
    DGE_VISION_EXT_CTRL_LEN      = 14U,

    DGE_VISION_MODE_IDLE         = 0U,
    DGE_VISION_MODE_AUTO_AIM     = 1U,
    DGE_VISION_MODE_OUTPOST      = 4U
};

typedef struct
{
    float bullet_speed_mps;
    uint8_t mode;
    bool shooter_ready;
    uint16_t shot_count;
    float vx_self_mps;
    float vy_self_mps;
    float ft_angle_rad;
} DgeVisionStatus_s;

typedef struct
{
    bool control;
    bool shoot;
    bool extended;
    uint8_t shoot_seq;
    float yaw_rad;
    float pitch_rad;
    float yaw_vel_rad_s;
    float pitch_vel_rad_s;
    uint32_t received_ms;
} DgeVisionCmd_s;

typedef struct
{
    uint8_t buf[DGE_VISION_EXT_CTRL_LEN];
    uint8_t count;
    uint32_t rx_cc;
    uint32_t rx_cd;
    uint32_t rx_bad;
} DgeVisionParser_s;

typedef enum
{
    DGE_VISION_PARSE_NONE = 0,
    DGE_VISION_PARSE_REJECTED,
    DGE_VISION_PARSE_ACCEPTED
} DgeVisionParseResult_e;

typedef struct
{
    double yaw_rad;
    double pitch_rad;
    float yaw_vel_rad_s;
    float pitch_vel_rad_s;
    bool vel_valid;
} DgeVisionTargetOut_s;

/** Convert fashejigou attitude quaternion (w,x,y,z; pitch>0 UP, yaw>0 CCW)
 *  to DGE_hero X_fwd Y_left Z_up frame (pitch<0 UP, yaw>0 CCW) via
 *  exact SO(3) conjugation R_z(pi)^T * R * R_z(pi) => (w, -x, -y, z). */
void DgeVisionQuaternionFromAttitude(const float att_q[4], float dge_q[4]);

/** Pack 10-byte 0xAA IMU frame. Rejects non-finite or |norm^2 - 1| > 0.1. */
bool DgeVisionEncodeImu(const float dge_q[4], uint8_t out[DGE_VISION_IMU_LEN]);

/** Pack 9-byte 0xBB standard status frame. */
bool DgeVisionEncodeStatus(const DgeVisionStatus_s *st, uint8_t out[DGE_VISION_STATUS_LEN]);

/** Pack 16-byte 0xBC extended status frame with CRC8 and 0xEE tail. */
bool DgeVisionEncodeExtStatus(const DgeVisionStatus_s *st, uint8_t out[DGE_VISION_EXT_STATUS_LEN]);

/** Reset sliding-window parser state and counters. */
void DgeVisionParserInit(DgeVisionParser_s *p);

/** Feed one RX byte; accepts both 0xCC (8B) and 0xCD (14B CRC8) frames. */
DgeVisionParseResult_e DgeVisionParserPush(DgeVisionParser_s *p, uint8_t byte,
                                           uint32_t received_ms, DgeVisionCmd_s *out);

/** Convert a DGE_hero command (yaw CCW+, pitch UP-) into fashejigou IMU world frame
 *  (yaw CCW+, pitch UP+ clamped to [pitch_min_rad, pitch_max_rad]). */
bool DgeVisionCmdToImuWorld(const DgeVisionCmd_s *cmd,
                            float pitch_min_rad, float pitch_max_rad,
                            DgeVisionTargetOut_s *out);

/** Map a DGE_hero command (yaw CCW+, pitch UP-) into controller-frame targets. */
bool DgeVisionMapTargetToGimbal(const DgeVisionCmd_s *cmd,
                                float imu_yaw_rad, float imu_pitch_rad,
                                double ctrl_yaw_rad, double ctrl_pitch_rad,
                                float pitch_min_rad, float pitch_max_rad,
                                DgeVisionTargetOut_s *out);

#endif
