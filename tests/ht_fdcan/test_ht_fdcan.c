#include "ht_fdcan.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void WriteI16LE(uint8_t *dst, int16_t value)
{
    uint16_t raw;
    memcpy(&raw, &value, sizeof(raw));
    dst[0] = (uint8_t)(raw & 0xFFU);
    dst[1] = (uint8_t)((raw >> 8U) & 0xFFU);
}

static void WriteI32LE(uint8_t *dst, int32_t value)
{
    uint32_t raw;
    memcpy(&raw, &value, sizeof(raw));
    dst[0] = (uint8_t)(raw & 0xFFU);
    dst[1] = (uint8_t)((raw >> 8U) & 0xFFU);
    dst[2] = (uint8_t)((raw >> 16U) & 0xFFU);
    dst[3] = (uint8_t)((raw >> 24U) & 0xFFU);
}

static HtFdcanConfig_s MakeConfirmedConfig(HtFdcanFormat_e format)
{
    HtFdcanConfig_s c = {
        .motor_id = 1U,
        .expected_model = "5036_02",
        .control_format = format,
        .use_brs = true,
        .motor_rad_per_joint_rad = 1.0f,
        .direction = 1,
        .velocity_limit_rad_s = HT_FDCAN_RATED_SPEED_RAD_S, /* 50 rpm baseline */
        .torque_ff_limit_nm = 2.0f,
        .kp_limit = 20.0f,   /* SI Nm/rad */
        .kd_limit = 2.0f,    /* SI Nm*s/rad */
        .command_timeout_ms = 20U,
        .transport_confirmed = true,
        .velocity_protocol_confirmed = true,
        .mit_protocol_confirmed = true,
        .global_torque_limit_confirmed = true,
        .comm_timeout_confirmed = true
    };
    return c;
}

static void TestShortModelBrakeAndVersion(void)
{
    HtFdcanConfig_s c = MakeConfirmedConfig(HT_FORMAT_TINT32);
    HtFdcanFrame_s frame;

    /* TINT16 model query: TX ID 0x00018001, DLC=2, [0x00, 0x07, 0x00, 0x00]. */
    assert(HtFdcanEncodeQueryModel(&c, &frame));
    assert(frame.id == 0x00018001UL && frame.length == 2U && frame.fd_frame && frame.brs);
    assert(frame.data[0] == 0x00U && frame.data[1] == 0x07U &&
           frame.data[2] == 0x00U && frame.data[3] == 0x00U);

    /* FW/HW version queries. */
    assert(HtFdcanEncodeQueryVersion(&c, HT_QUERY_FW_VERSION, &frame));
    assert(frame.id == 0x00018001UL && frame.length == 2U && frame.data[1] == HT_QUERY_FW_VERSION);
    assert(HtFdcanEncodeQueryVersion(&c, HT_QUERY_HW_VERSION, &frame));
    assert(frame.id == 0x00018001UL && frame.length == 2U && frame.data[1] == HT_QUERY_HW_VERSION);
    assert(!HtFdcanEncodeQueryVersion(&c, HT_QUERY_STATE, &frame) && frame.length == 0U);

    /* Real bench FW reply: 04 01 08 00 -> v0.8.1 (patch, minor, major). */
    HtFdcanFrame_s fw_frame = {
        .id = 0x00010100UL, .length = 4U, .fd_frame = true, .brs = true,
        .data = {0x04U, 0x01U, 0x08U, 0x00U}
    };
    HtFdcanVersion_s ver;
    assert(HtFdcanDecodeVersion(&c, &fw_frame, HT_QUERY_FW_VERSION, &ver));
    assert(ver.major == 0U && ver.minor == 8U && ver.patch == 1U);

    /* Real bench HW reply: 05 00 01 01 -> v1.1.0. */
    HtFdcanFrame_s hw_frame = {
        .id = 0x00010100UL, .length = 4U, .fd_frame = true, .brs = true,
        .data = {0x05U, 0x00U, 0x01U, 0x01U}
    };
    assert(HtFdcanDecodeVersion(&c, &hw_frame, HT_QUERY_HW_VERSION, &ver));
    assert(ver.major == 1U && ver.minor == 1U && ver.patch == 0U);
    assert(!HtFdcanDecodeVersion(&c, &hw_frame, HT_QUERY_FW_VERSION, &ver));

    /* TINT32 STOP and active BRAKE frames. */
    assert(HtFdcanEncodeStop(&c, HT_FORMAT_TINT32, &frame));
    assert(frame.id == 0x00028001UL && frame.length == 2U &&
           frame.data[0] == 0x01U && frame.data[1] == 0x0BU &&
           frame.data[2] == 0x00U && frame.data[3] == 0x00U);

    assert(HtFdcanEncodeBrake(&c, HT_FORMAT_TINT32, &frame));
    assert(frame.id == 0x00028001UL && frame.length == 2U &&
           frame.data[0] == 0x18U && frame.data[1] == 0x0BU &&
           frame.data[2] == 0x00U && frame.data[3] == 0x00U);

    /* TINT16 model reply: "5036_02" (len 7). */
    HtFdcanFrame_s reply_frame = {
        .id = 0x00010100UL, .length = 12U, .fd_frame = true, .brs = true,
        .data = {0x07U, 7U, '5', '0', '3', '6', '_', '0', '2', 0U, 0U, 0U}
    };
    HtFdcanModelReply_s reply;
    assert(HtFdcanDecodeModel(&c, &reply_frame, &reply));
    assert(reply.length == 7U && strcmp(reply.model, "5036_02") == 0 && reply.matches_expected);
    reply_frame.data[8] = '1';
    assert(HtFdcanDecodeModel(&c, &reply_frame, &reply) && !reply.matches_expected);
}

static void TestVelocityEncodeAndGates(void)
{
    HtFdcanConfig_s c = MakeConfirmedConfig(HT_FORMAT_TINT32);
    HtFdcanFrame_s frame;

    /* TINT32 0x1C: 0.5 rps (pi rad/s) -> 50000 LSB, DLC=6, bytes [6..7]=0. */
    assert(HtFdcanEncodeVelocity(&c, (float)(0.5 * HT_FDCAN_TWO_PI), true, 100U, 110U, &frame));
    assert(frame.id == 0x00028001UL && frame.length == 6U && frame.fd_frame && frame.brs);
    uint8_t exp32[8] = {0x1CU, 0x0BU};
    WriteI32LE(&exp32[2], 49999); /* float32 pi truncates just below 50000 */
    assert(frame.data[0] == 0x1CU && frame.data[1] == 0x0BU && frame.data[6] == 0U && frame.data[7] == 0U);
    int32_t raw_vel = (int32_t)((uint32_t)frame.data[2] | ((uint32_t)frame.data[3] << 8U) |
                                ((uint32_t)frame.data[4] << 16U) | ((uint32_t)frame.data[5] << 24U));
    assert(raw_vel == 49999 || raw_vel == 50000);

    /* Clamps to velocity_limit_rad_s (50 rpm = 0.83333 rps -> <= 83333 LSB). */
    assert(HtFdcanEncodeVelocity(&c, 20.0f, true, 100U, 100U, &frame));
    raw_vel = (int32_t)((uint32_t)frame.data[2] | ((uint32_t)frame.data[3] << 8U) |
                        ((uint32_t)frame.data[4] << 16U) | ((uint32_t)frame.data[5] << 24U));
    assert(raw_vel >= 83332 && raw_vel <= 83334);

    /* Direction=-1 and ratio=2.0: joint 1.0 rad/s -> motor -2.0 rad/s. */
    c.direction = -1;
    c.motor_rad_per_joint_rad = 2.0f;
    assert(HtFdcanEncodeVelocity(&c, 1.0f, true, 10U, 10U, &frame));
    raw_vel = (int32_t)((uint32_t)frame.data[2] | ((uint32_t)frame.data[3] << 8U) |
                        ((uint32_t)frame.data[4] << 16U) | ((uint32_t)frame.data[5] << 24U));
    int32_t exp_vel = (int32_t)trunc((-2.0 / HT_FDCAN_TWO_PI) * 100000.0);
    assert(raw_vel == exp_vel);

    /* TINT16 0x1C: 0.25 rps -> 1000 LSB, DLC=4. */
    HtFdcanConfig_s c16 = MakeConfirmedConfig(HT_FORMAT_TINT16);
    assert(HtFdcanEncodeVelocity(&c16, (float)(0.25 * HT_FDCAN_TWO_PI), true, 1U, 1U, &frame));
    assert(frame.id == 0x00018001UL && frame.length == 4U);
    assert(frame.data[0] == 0x1CU && frame.data[1] == 0x0BU);
    int16_t raw16 = (int16_t)((uint16_t)frame.data[2] | ((uint16_t)frame.data[3] << 8U));
    assert(raw16 == 999 || raw16 == 1000);

    /* Fail-closed gates for 0x1C. */
    HtFdcanConfig_s locked = c;
    locked.velocity_protocol_confirmed = false;
    assert(!HtFdcanVelocityConfigValid(&locked));
    assert(!HtFdcanEncodeVelocity(&locked, 0.0f, true, 1U, 1U, &frame) && frame.length == 0U);

    locked = c;
    locked.global_torque_limit_confirmed = false;
    assert(!HtFdcanVelocityConfigValid(&locked));
    assert(!HtFdcanEncodeVelocity(&locked, 0.0f, true, 1U, 1U, &frame) && frame.length == 0U);

    locked = c;
    locked.comm_timeout_confirmed = false;
    assert(!HtFdcanVelocityConfigValid(&locked));
    assert(!HtFdcanEncodeVelocity(&locked, 0.0f, true, 1U, 1U, &frame) && frame.length == 0U);

    assert(!HtFdcanEncodeVelocity(&c, 0.5f, false, 1U, 1U, &frame) && frame.length == 0U);
    assert(!HtFdcanEncodeVelocity(&c, (float)NAN, true, 1U, 1U, &frame) && frame.length == 0U);
    assert(!HtFdcanEncodeVelocity(&c, 0.5f, true, 1U, 25U, &frame) && frame.length == 0U);
    assert(HtFdcanEncodeVelocity(&c, 0.5f, true, UINT32_MAX - 5U, 5U, &frame));
}

static void TestStateDecode(void)
{
    HtFdcanConfig_s c = MakeConfirmedConfig(HT_FORMAT_TINT32);
    HtFdcanFeedback_s fb;

    HtFdcanFrame_s t16 = {.id = 0x00010100UL, .length = 12U, .fd_frame = true};
    t16.data[0] = HT_QUERY_STATE;
    t16.data[1] = HT_MODE_STOP;
    WriteI16LE(&t16.data[3], 10000);
    WriteI16LE(&t16.data[5], -4000);
    WriteI16LE(&t16.data[7], 34);
    assert(HtFdcanDecodeState(&c, &t16, 42U, &fb));
    assert(fabs(fb.position_rev - 1.0) < 1e-9 && fabsf(fb.torque_nm - 0.34f) < 1e-6f);

    /* Confirmed official S2 mode codes (ht_motor_debug_pro v0.9.0). */
    assert(HT_MODE_CMD == 0x02U && HT_MODE_SYSTEM == 0x03U &&
           HT_MODE_FAULT == 0x04U && HT_MODE_ENABLING == 0x05U &&
           HT_MODE_CALIB_CUR_ZERO == 0x06U &&
           HT_MODE_TRANSITION_06 == HT_MODE_CALIB_CUR_ZERO);

    HtFdcanFrame_s t32 = {.id = 0x00020100UL, .length = 16U, .fd_frame = true};
    t32.data[0] = HT_QUERY_STATE;
    t32.data[1] = HT_MODE_VEL;
    t32.data[2] = HT_ERR_COMM_TIMEOUT;
    WriteI32LE(&t32.data[3], 123456);
    WriteI32LE(&t32.data[7], 5150);
    WriteI32LE(&t32.data[11], 350);
    assert(HtFdcanDecodeState(&c, &t32, 100U, &fb));
    assert(fb.mode == HT_MODE_VEL && fb.fault_code == 0x15U && fabsf(fb.torque_nm - 0.35f) < 1e-6f);

    /* Bench-observed latched timeout state: mode=0x04 (FAULT), fault=0x15 (TIME_OUT). */
    t32.data[1] = HT_MODE_FAULT;
    t32.data[2] = HT_ERR_COMM_TIMEOUT;
    assert(HtFdcanDecodeState(&c, &t32, 101U, &fb));
    assert(fb.mode == HT_MODE_FAULT && fb.fault_code == HT_ERR_COMM_TIMEOUT);

    t32.data[2] = HT_ERR_MAIN_LOOP_TIMEOUT;
    assert(HtFdcanDecodeState(&c, &t32, 102U, &fb) && fb.fault_code == 0x0FU);
}

static void TestMitSiGainConversionAndGates(void)
{
    HtFdcanConfig_s c = MakeConfirmedConfig(HT_FORMAT_TINT32);
    HtFdcanMitCommand_s cmd = {
        .position_rad = (float)(1.25 * HT_FDCAN_TWO_PI),
        .velocity_rad_s = (float)(-0.5 * HT_FDCAN_TWO_PI),
        .torque_ff_nm = -0.375f,
        .kp = 1.0f,  /* 1.0 Nm/rad * 2*pi * 1000 = 6283 LSB */
        .kd = 0.15f  /* 0.15 Nm*s/rad * 2*pi * 1000 = 942 LSB */
    };
    HtFdcanFrame_s frame;
    assert(HtFdcanEncodeMit(&c, 0.0f, &cmd, true, 1000U, 1010U, &frame));
    assert(frame.id == 0x00028001UL && frame.length == 24U && frame.fd_frame && frame.brs);

    uint8_t expected[24] = {0};
    expected[0] = 0x21U;
    expected[1] = 0x0BU;
    WriteI32LE(&expected[2], 125000);
    WriteI32LE(&expected[6], -50000);
    WriteI32LE(&expected[10], -375);
    WriteI32LE(&expected[14], 6283); /* trunc(1.0 * 2*pi * 1000) */
    WriteI32LE(&expected[18], 942);  /* trunc(0.15f * 2*pi * 1000) */
    expected[22] = 0U;
    expected[23] = 0U;
    assert(memcmp(frame.data, expected, sizeof(expected)) == 0);

    /* TINT16 MIT: kp=1.0 -> trunc(2*pi*10)=62, kd=0.5 -> trunc(0.5*2*pi*10)=31. */
    HtFdcanConfig_s c16 = MakeConfirmedConfig(HT_FORMAT_TINT16);
    c16.kp_limit = 20.0f;
    c16.kd_limit = 5.0f;
    HtFdcanMitCommand_s cmd16 = {
        .position_rad = (float)(0.5 * HT_FDCAN_TWO_PI),
        .velocity_rad_s = (float)(-0.25 * HT_FDCAN_TWO_PI),
        .torque_ff_nm = 0.75f,
        .kp = 1.0f,
        .kd = 0.5f
    };
    assert(HtFdcanEncodeMit(&c16, 0.0f, &cmd16, true, 50U, 50U, &frame));
    assert(frame.id == 0x00018001UL && frame.length == 12U);
    uint8_t exp16[12] = {0};
    exp16[0] = 0x21U;
    exp16[1] = 0x0BU;
    WriteI16LE(&exp16[2], 5000);
    WriteI16LE(&exp16[4], -1000);
    WriteI16LE(&exp16[6], 75);
    WriteI16LE(&exp16[8], 62);
    WriteI16LE(&exp16[10], 31);
    assert(memcmp(frame.data, exp16, sizeof(exp16)) == 0);

    /* TINT16 overflow (> +/- 3.2767 rev) must reject and clear frame. */
    cmd16.position_rad = (float)(3.3 * HT_FDCAN_TWO_PI);
    assert(!HtFdcanEncodeMit(&c16, 0.0f, &cmd16, true, 50U, 50U, &frame) && frame.length == 0U);

    /* P0 comm_timeout_confirmed and mit/global gates lock out 0x21. */
    HtFdcanConfig_s locked = c;
    locked.comm_timeout_confirmed = false;
    assert(!HtFdcanMitConfigValid(&locked));
    assert(!HtFdcanEncodeMit(&locked, 0.0f, &cmd, true, 1U, 1U, &frame) && frame.length == 0U);

    locked = c;
    locked.mit_protocol_confirmed = false;
    assert(!HtFdcanMitConfigValid(&locked));
    assert(!HtFdcanEncodeMit(&locked, 0.0f, &cmd, true, 1U, 1U, &frame) && frame.length == 0U);

    locked = c;
    locked.global_torque_limit_confirmed = false;
    assert(!HtFdcanMitConfigValid(&locked));
    assert(!HtFdcanEncodeMit(&locked, 0.0f, &cmd, true, 1U, 1U, &frame) && frame.length == 0U);

    /* Direction=-1 and ratio=2.0 transform gains by 1/ratio^2. */
    c.direction = -1;
    c.motor_rad_per_joint_rad = 2.0f;
    cmd.kp = 4.0f; /* motor_kp = 4/4 = 1.0 -> 6283 */
    cmd.kd = 0.6f; /* motor_kd = 0.6/4 = 0.15 -> 942 */
    cmd.torque_ff_nm = 5.0f; /* clamped to 2.0 / 2.0 * (-1) = -1.0 -> -1000 */
    assert(HtFdcanEncodeMit(&c, 0.5f, &cmd, true, 10U, 10U, &frame));
    uint8_t tqe_b[4], kp_b[4], kd_b[4];
    WriteI32LE(tqe_b, -1000);
    WriteI32LE(kp_b, 6283);
    WriteI32LE(kd_b, 942);
    assert(memcmp(&frame.data[10], tqe_b, 4U) == 0);
    assert(memcmp(&frame.data[14], kp_b, 4U) == 0);
    assert(memcmp(&frame.data[18], kd_b, 4U) == 0);
}

static void TestClassic1MCodec(void)
{
    HtFdcanConfig_s c = MakeConfirmedConfig(HT_FORMAT_TINT16);
    c.classic_can = true;
    c.use_brs = false;
    c.mit_protocol_confirmed = false;
    assert(HtFdcanTransportConfigValid(&c));
    assert(HtFdcanVelocityConfigValid(&c));
    assert(!HtFdcanMitConfigValid(&c));

    /* Classic must reject TINT32 or BRS=true. */
    HtFdcanConfig_s bad = c;
    bad.use_brs = true;
    assert(!HtFdcanTransportConfigValid(&bad));
    bad = c;
    bad.control_format = HT_FORMAT_TINT32;
    assert(!HtFdcanTransportConfigValid(&bad));

    HtFdcanFrame_s frame;
    /* 4-byte Classic 0x1C velocity command. */
    assert(HtFdcanEncodeVelocity(&c, (float)(0.25 * HT_FDCAN_TWO_PI), true, 100U, 102U, &frame));
    assert(frame.id == 0x00018001UL && frame.length == 4U && !frame.fd_frame && !frame.brs);
    assert(frame.data[0] == HT_MODE_VEL && frame.data[1] == HT_QUERY_STATE);
    uint8_t exp_vel[2];
    WriteI16LE(exp_vel, 1000); /* 0.25 rps * 4000 */
    assert(memcmp(&frame.data[2], exp_vel, 2U) == 0);

    /* Reject FD reply on Classic config, accept 8-byte Classic 0x0B reply. */
    HtFdcanFrame_s rx = {
        .id = 0x00010100UL,
        .length = 8U,
        .fd_frame = false,
        .brs = false,
        .data = {HT_QUERY_STATE, HT_MODE_STOP, HT_ERR_NONE, 0U, 0U, 0U, 0U, 0U}
    };
    WriteI16LE(&rx.data[3], 2500);  /* 0.25 rev */
    WriteI16LE(&rx.data[5], -1000); /* -0.25 rev/s */
    HtFdcanFeedback_s fb;
    assert(HtFdcanDecodeState(&c, &rx, 105U, &fb));
    assert(fb.format == HT_FORMAT_TINT16 && fb.position_raw == 2500 && fb.velocity_raw == -1000 && fb.torque_raw == 0);
    rx.fd_frame = true;
    assert(!HtFdcanDecodeState(&c, &rx, 105U, &fb));

    /* Classic FW version query and 4-byte reply (patch=1, minor=8, major=0). */
    assert(HtFdcanEncodeQueryVersion(&c, HT_QUERY_FW_VERSION, &frame));
    assert(!frame.fd_frame && !frame.brs && frame.length == 2U);
    HtFdcanFrame_s fw = {.id = 0x00010100UL, .length = 4U, .fd_frame = false, .data = {0x04U, 0x01U, 0x08U, 0x00U}};
    HtFdcanVersion_s ver;
    assert(HtFdcanDecodeVersion(&c, &fw, HT_QUERY_FW_VERSION, &ver));
    assert(ver.major == 0U && ver.minor == 8U && ver.patch == 1U);

    /* MIT must be rejected on Classic CAN. */
    HtFdcanMitCommand_s cmd = {0};
    assert(!HtFdcanEncodeMit(&c, 0.0f, &cmd, true, 100U, 100U, &frame));
}

static void TestEncodePositionRaw(void)
{
    HtFdcanConfig_s c16 = MakeConfirmedConfig(HT_FORMAT_TINT16);
    c16.classic_can = true;
    c16.use_brs = false;
    c16.mit_protocol_confirmed = false;

    HtFdcanFrame_s frame;
    /* Classic TINT16 0x1D: 4-byte [0x1D, 0x0B, pos_lo, pos_hi]. */
    assert(HtFdcanEncodePositionRaw(&c16, -4904, true, 100U, 102U, &frame));
    assert(frame.id == 0x00018001UL && frame.length == 4U && !frame.fd_frame && !frame.brs);
    assert(frame.data[0] == HT_MODE_POSITION && frame.data[1] == HT_QUERY_STATE);
    uint8_t exp16[2];
    WriteI16LE(exp16, -4904);
    assert(memcmp(&frame.data[2], exp16, 2U) == 0);
    assert(frame.data[4] == 0U && frame.data[5] == 0U);

    /* Reject out-of-range int16, closed-loop denied, and stale timestamp. */
    assert(!HtFdcanEncodePositionRaw(&c16, 32768, true, 100U, 100U, &frame));
    assert(!HtFdcanEncodePositionRaw(&c16, -32769, true, 100U, 100U, &frame));
    assert(!HtFdcanEncodePositionRaw(&c16, 100, false, 100U, 100U, &frame));
    assert(!HtFdcanEncodePositionRaw(&c16, 100, true, 100U, 100U + c16.command_timeout_ms + 1U, &frame));

    /* TINT32 0x1D: 6-byte FD frame. */
    HtFdcanConfig_s c32 = MakeConfirmedConfig(HT_FORMAT_TINT32);
    assert(HtFdcanEncodePositionRaw(&c32, 123456, true, 200U, 201U, &frame));
    assert(frame.id == 0x00028001UL && frame.length == 6U && frame.fd_frame);
    assert(frame.data[0] == HT_MODE_POSITION && frame.data[1] == HT_QUERY_STATE);
    uint8_t exp32[4];
    WriteI32LE(exp32, 123456);
    assert(memcmp(&frame.data[2], exp32, 4U) == 0);
}

int main(void)
{
    TestShortModelBrakeAndVersion();
    TestVelocityEncodeAndGates();
    TestStateDecode();
    TestMitSiGainConversionAndGates();
    TestClassic1MCodec();
    TestEncodePositionRaw();
    puts("PASS ht_fdcan: C2 0x1C, active brake 0x18, FW v0.8.1 byte order, C1 0x21 SI x2pi gains, P0 timeout gates, Classic 1M, 0x1D pos raw");
    return 0;
}
