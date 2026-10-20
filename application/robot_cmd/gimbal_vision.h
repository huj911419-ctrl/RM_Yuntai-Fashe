/** @file gimbal_vision.h
 * @brief Existing vision wire protocol to timestamped, source-independent targets. */
#ifndef GIMBAL_VISION_H
#define GIMBAL_VISION_H
#include "dual_gimbal_types.h"
#include "vision_protocol_26.h"
#include <stddef.h>

typedef struct
{
    float radians_per_angle_unit; /* Explicitly agree with sender: 1 or pi/180. */
    float radians_per_rate_unit;
    uint32_t timeout_ms;
    uint32_t reference_id;        /* Negotiated while OFF; never relabel packets after IMU reset. */
    bool contract_confirmed;      /* Units, frame, if_get=1, sequence increments. */
    bool yaw_wrapped;             /* Unwrap near caller's continuous Yaw at RX. */
    bool yaw_rate_trusted;        /* Existing field alone is NOT reliable velocity. */
} GimbalVisionConfig_s;

typedef struct
{
    GimbalVisionConfig_s config;
    GimbalVisionTarget_s target;
    uint8_t bytes[VISION_SEND_FRAME_LEN];
    size_t count;
    uint32_t last_byte_ms;
    uint8_t last_sequence;
    bool have_sequence;
    bool configured;
    bool loss_latched;
} GimbalVision_s;

/** Single owner, no IO. Reuses the EXISTING 34-byte/CRC protocol unchanged.
 * No sampling timestamp or acceleration exists in that wire format. Call Init
 * only with the operator disabled; it explicitly resets the sequence session. */
bool GimbalVisionInit(GimbalVision_s *vision, const GimbalVisionConfig_s *config);
/** Feed ORIGINAL RX timestamps. Reference ID/anchor come from one coherent IMU
 * snapshot. True means a newly accepted sequence, including explicit target loss.
 * Malformed/invalid complete frames and RX lease gaps latch loss until disabled-owner Init;
 * later valid packets cannot hide a loss in the same receive batch.
 * Partial frames never renew the lease. */
bool GimbalVisionReceiveByte(GimbalVision_s *vision, uint8_t byte, uint32_t received_ms,
                             uint32_t reference_id, double yaw_anchor_rad);
GimbalVisionTarget_s GimbalVisionSnapshot(const GimbalVision_s *vision, uint32_t now_ms);
#endif
