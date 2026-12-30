/** @file ht_fdcan.h
 * @brief Offline, HAL-free HighTorque S2 (HTDW-5036-02-CNE) FDCAN codec.
 *
 * Incorporates official S2 protocol manual (v1.0, 2026-12-16), HighTorque FDCAN
 * SDK v4.1.0 byte layouts/version order, and 2026-12-23 DM-MC02 24V bench data:
 *   - Primary Yaw control mode: 0x1C velocity cascade (C2, 6 B TX / 16 B RX)
 *   - Research mode: 0x21 MIT impedance (C1, 24 B TX / 16 B RX, pure ZOH)
 *   - 0x21 SI radian gains require x(2*pi) conversion to wire turn units
 *   - 2026-12-23 fdcanusb P0 verification: factory time_out_max=0 / tqe_limit=100 Nm
 *     confirmed; flashed & 24V cold-boot verified to time_out_max=100 ms,
 *     tqe_limit=3.0 Nm (bench), vel_limit=1.1 rev/s (66 rpm)
 */
#ifndef HT_FDCAN_H
#define HT_FDCAN_H

#include <stdbool.h>
#include <stdint.h>

#define HT_FDCAN_TWO_PI 6.28318530717958647692

/* Conservative rated speed baseline (50 rpm = 300 deg/s); NOT 83 rpm unloaded limit. */
#define HT_FDCAN_RATED_SPEED_RAD_S 5.23598775598298873077f

enum
{
    HT_FDCAN_MOTOR_ID_MIN = 1U,
    HT_FDCAN_MOTOR_ID_MAX = 126U,
    HT_FDCAN_MODEL_MAX_LEN = 16U,
    HT_FDCAN_MAX_DATA_LEN = 24U
};

/* 29-bit extended ID fields:
 *   TX (host -> motor): type | HT_FDCAN_HOST_SEND_FLAG | motor_id
 *   RX (motor -> host): type | (motor_id << 8)
 */
#define HT_FDCAN_TYPE_TINT16    0x10000UL
#define HT_FDCAN_TYPE_TINT32    0x20000UL
#define HT_FDCAN_TYPE_FLOAT     0x30000UL /* Documented; TINT32 is primary, TINT16 supported. */
#define HT_FDCAN_HOST_SEND_FLAG 0x8000UL

/* Official S2 FDCAN wire scales (little-endian, turn-based). */
#define HT_FDCAN_TINT16_POS_SCALE  10000.0 /* LSB / rev */
#define HT_FDCAN_TINT16_VEL_SCALE  4000.0  /* LSB / (rev/s) */
#define HT_FDCAN_TINT16_TQE_SCALE  100.0   /* LSB / N*m */
#define HT_FDCAN_TINT16_GAIN_SCALE 10.0    /* LSB / (N*m/rev or N*m*s/rev) */

#define HT_FDCAN_TINT32_POS_SCALE  100000.0 /* LSB / rev */
#define HT_FDCAN_TINT32_VEL_SCALE  100000.0 /* LSB / (rev/s) */
#define HT_FDCAN_TINT32_TQE_SCALE  1000.0   /* LSB / N*m (1 mNm/LSB) */
#define HT_FDCAN_TINT32_GAIN_SCALE 1000.0   /* LSB / (N*m/rev or N*m*s/rev) */

/** S2 operating mode codes. */
typedef enum
{
    HT_MODE_QUERY          = 0x00U,
    HT_MODE_STOP           = 0x01U, /* Coast stop (NOT holding brake). */
    HT_MODE_CMD            = 0x02U, /* Config/telemetry text-tree channel (CAN ID 0x8000 | id). */
    HT_MODE_SYSTEM         = 0x03U, /* System cmds (03 03 02 save flash, 03 03 01 soft reset). */
    HT_MODE_FAULT          = 0x04U, /* Latched fault (e.g. 0x15); rejects active cmds until STOP. */
    HT_MODE_ENABLING       = 0x05U, /* Internal enabling transition. */
    /* ~4 ms phase-current zero calibration on STOP -> active (confirmed in official
     * ht_motor_debug_pro v0.9.0). Allowed ONLY inside bounded STARTING, NEVER in RUNNING. */
    HT_MODE_CALIB_CUR_ZERO = 0x06U,
    HT_MODE_TRANSITION_06  = 0x06U, /* Alias for HT_MODE_CALIB_CUR_ZERO. */
    HT_MODE_BRAKE          = 0x18U, /* Active brake (NOT static holding brake). */
    HT_MODE_VOLTAGE        = 0x19U,
    HT_MODE_CURRENT        = 0x1AU,
    HT_MODE_TORQUE         = 0x1BU,
    HT_MODE_VEL            = 0x1CU, /* Primary C2 velocity cascade mode. */
    HT_MODE_POSITION       = 0x1DU,
    HT_MODE_VEL_ACC        = 0x1EU,
    HT_MODE_POS_VEL_TQE    = 0x1FU,
    HT_MODE_POS_VEL_ACC    = 0x20U,
    HT_MODE_MIT            = 0x21U  /* Research C1 impedance mode (pure ZOH). */
} HtFdcanMode_e;

/** S2 query sub-commands. */
enum
{
    HT_QUERY_FW_VERSION = 0x04U,
    HT_QUERY_HW_VERSION = 0x05U,
    HT_QUERY_MODEL      = 0x07U,
    HT_QUERY_STATE      = 0x0BU
};

/** Known S2 error codes reported in state feedback. */
enum
{
    HT_ERR_NONE              = 0x00U,
    HT_ERR_MAIN_LOOP_TIMEOUT = 0x0FU, /* Internal loop >4 ms; NOT CAN comm timeout. */
    HT_ERR_COMM_TIMEOUT      = 0x15U  /* Host communication timeout. */
};

/** Supported integer payload formats (TINT32 recommended for multi-turn Yaw). */
typedef enum
{
    HT_FORMAT_TINT16 = 1,
    HT_FORMAT_TINT32 = 2
} HtFdcanFormat_e;

/** Portable CAN-FD frame container.
 * data[] is always zero-initialized so 2-byte frames safely pad bytes [2..3]=0,
 * 6-byte frames pad [6..7]=0 for STM32 HAL 32-bit word copies, and 22-byte
 * TINT32 0x21 frames pad [22..23]=0.
 */
typedef struct
{
    uint32_t id;
    uint8_t length;
    bool fd_frame;
    bool brs;
    uint8_t data[HT_FDCAN_MAX_DATA_LEN];
} HtFdcanFrame_s;

/** Decoded FW/HW version reply (official v4.1.0 byte order: patch, minor, major). */
typedef struct
{
    uint8_t major;
    uint8_t minor;
    uint8_t patch;
} HtFdcanVersion_s;

/** Explicit protocol configuration; zero-initialized config is rejected. */
typedef struct
{
    uint8_t motor_id;
    char expected_model[HT_FDCAN_MODEL_MAX_LEN + 1U]; /* e.g. "5036_02" */
    HtFdcanFormat_e control_format;
    bool classic_can;              /* true=Classic CAN 1M (TINT16 0x1C only); false=CAN-FD. */
    bool use_brs;                  /* false=FD_NO_BRS (1M/1M), true=FD_BRS (1M/5M) */
    float motor_rad_per_joint_rad; /* External ratio only; feedback is output shaft. */
    int8_t direction;              /* +1 or -1 mapping joint angle to output shaft. */
    float velocity_limit_rad_s;    /* Joint speed limit (>0); baseline 50 rpm ~= 5.236 rad/s. */
    float torque_ff_limit_nm;      /* Feedforward torque limit (>0, joint and motor). */
    float kp_limit;                /* SI joint limit (>=0, N*m/rad); converted x(2*pi) on wire. */
    float kd_limit;                /* SI joint limit (>=0, N*m*s/rad); converted x(2*pi) on wire. */
    uint32_t command_timeout_ms;   /* Host freshness window (1..1000 ms). */
    bool transport_confirmed;      /* ID, CAN-FD mode, model, query/STOP verified. */
    bool velocity_protocol_confirmed; /* 0x1C velocity framing verified on bench. */
    bool mit_protocol_confirmed;   /* 0x21 acceptance, padding, SI gains verified on bench. */
    bool global_torque_limit_confirmed; /* Motor-side global torque limit confirmed. */
    bool comm_timeout_confirmed;   /* P0: motor-side comm timeout verified active & retained. */
} HtFdcanConfig_s;

/** Joint-coordinate SI 0x21 MIT command (mapped with explicit position_zero_rad):
 *   motor_pos_rad   = position_zero_rad + direction * position_rad * ratio
 *   motor_vel_rad_s = direction * velocity_rad_s * ratio
 *   motor_tqe_nm    = direction * torque_ff_nm / ratio
 *   motor_kp_turn   = (kp / (ratio * ratio)) * 2 * pi
 *   motor_kd_turn   = (kd / (ratio * ratio)) * 2 * pi
 */
typedef struct
{
    float position_rad;
    float velocity_rad_s;
    float torque_ff_nm;
    float kp; /* N*m/rad (>=0, clamped to kp_limit) */
    float kd; /* N*m*s/rad (>=0, clamped to kd_limit) */
} HtFdcanMitCommand_s;

/** Decoded S2 state feedback (output shaft coordinates). */
typedef struct
{
    HtFdcanFormat_e format;
    uint8_t mode;
    uint8_t fault_code;
    int32_t position_raw;
    int32_t velocity_raw;
    int32_t torque_raw;
    double position_rev;
    double position_rad;
    float velocity_rev_s;
    float velocity_rad_s;
    float torque_nm;
    uint32_t received_ms;
} HtFdcanFeedback_s;

/** Decoded TINT16 model query reply. */
typedef struct
{
    uint8_t length;
    char model[HT_FDCAN_MODEL_MAX_LEN + 1U];
    bool matches_expected;
} HtFdcanModelReply_s;

static inline uint32_t HtFdcanTxId(uint32_t type, uint8_t motor_id)
{
    return type | HT_FDCAN_HOST_SEND_FLAG | (uint32_t)motor_id;
}

static inline uint32_t HtFdcanRxId(uint32_t type, uint8_t motor_id)
{
    return type | ((uint32_t)motor_id << 8U);
}

/** Validates transport parameters (ID, model, format, ratios, limits, transport_confirmed). */
bool HtFdcanTransportConfigValid(const HtFdcanConfig_s *config);

/** Validates closed-loop C2 0x1C permission (transport + velocity + global torque + comm timeout). */
bool HtFdcanVelocityConfigValid(const HtFdcanConfig_s *config);

/** Validates closed-loop C1 0x21 permission (transport + mit + global torque + comm timeout). */
bool HtFdcanMitConfigValid(const HtFdcanConfig_s *config);

/** Encodes a TINT16 read-only model query frame ([0x00, 0x07], padded [0, 0]). */
bool HtFdcanEncodeQueryModel(const HtFdcanConfig_s *config, HtFdcanFrame_s *frame);

/** Encodes a TINT16 read-only FW (0x04) or HW (0x05) version query frame. */
bool HtFdcanEncodeQueryVersion(const HtFdcanConfig_s *config, uint8_t query_code,
                               HtFdcanFrame_s *frame);

/** Encodes a read-only state query frame ([0x00, 0x0B], padded [0, 0]). */
bool HtFdcanEncodeQueryState(const HtFdcanConfig_s *config, HtFdcanFormat_e format,
                             HtFdcanFrame_s *frame);

/** Encodes a coast STOP frame ([0x01, 0x0B], padded [0, 0]). */
bool HtFdcanEncodeStop(const HtFdcanConfig_s *config, HtFdcanFormat_e format,
                       HtFdcanFrame_s *frame);

/** Encodes an active BRAKE frame ([0x18, 0x0B], padded [0, 0]). */
bool HtFdcanEncodeBrake(const HtFdcanConfig_s *config, HtFdcanFormat_e format,
                        HtFdcanFrame_s *frame);

/** Encodes an S2 0x1C velocity command (C2 primary path) in the configured format.
 * Requires HtFdcanVelocityConfigValid, closed_loop_permitted, finite velocity, and
 * fresh command timestamp. Clamps to [-velocity_limit_rad_s, +velocity_limit_rad_s].
 */
bool HtFdcanEncodeVelocity(const HtFdcanConfig_s *config, float joint_velocity_rad_s,
                           bool closed_loop_permitted, uint32_t command_ms,
                           uint32_t now_ms, HtFdcanFrame_s *frame);

/** Encodes an S2 0x1D internal position command using a captured raw motor
 * position LSB (TINT16: 4 B, +/-32767; TINT32: 6 B).
 * Requires HtFdcanVelocityConfigValid, closed_loop_permitted, and fresh timestamp.
 */
bool HtFdcanEncodePositionRaw(const HtFdcanConfig_s *config, int32_t motor_pos_raw,
                              bool closed_loop_permitted, uint32_t command_ms,
                              uint32_t now_ms, HtFdcanFrame_s *frame);

/** Encodes an S2 0x21 MIT command (C1 research path) with SI radian gains.
 * Requires HtFdcanMitConfigValid, closed_loop_permitted, finite fields, non-negative gains,
 * fresh command timestamp, and representable wire integer bounds. Clears frame on failure.
 */
bool HtFdcanEncodeMit(const HtFdcanConfig_s *config, float position_zero_rad,
                      const HtFdcanMitCommand_s *cmd, bool closed_loop_permitted,
                      uint32_t command_ms, uint32_t now_ms, HtFdcanFrame_s *frame);

/** Decodes a TINT16 model reply frame and compares against config->expected_model. */
bool HtFdcanDecodeModel(const HtFdcanConfig_s *config, const HtFdcanFrame_s *frame,
                        HtFdcanModelReply_s *out);

/** Decodes a TINT16 FW/HW version reply (patch=data[1], minor=data[2], major=data[3]). */
bool HtFdcanDecodeVersion(const HtFdcanConfig_s *config, const HtFdcanFrame_s *frame,
                          uint8_t expected_query, HtFdcanVersion_s *out);

/** Decodes a TINT16 or TINT32 state feedback frame for the configured motor_id. */
bool HtFdcanDecodeState(const HtFdcanConfig_s *config, const HtFdcanFrame_s *frame,
                        uint32_t received_ms, HtFdcanFeedback_s *out);

#endif /* HT_FDCAN_H */
