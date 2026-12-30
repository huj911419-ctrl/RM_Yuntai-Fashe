#include "dge_vision.h"
#include "crc_ref.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define PI 3.14159265358979323846

static void TestQuaternionConversion(void)
{
    /* fashejigou pitch = +0.25 rad (barrel UP), yaw = +0.40 rad (CCW). */
    const double yaw = 0.40;
    const double pitch = 0.25;
    const double roll = 0.05;
    double cy = cos(yaw * 0.5), sy = sin(yaw * 0.5);
    double cp = cos(pitch * 0.5), sp = sin(pitch * 0.5);
    double cr = cos(roll * 0.5), sr = sin(roll * 0.5);
    float att_q[4] = {
        (float)(cr * cp * cy + sr * sp * sy),
        (float)(sr * cp * cy - cr * sp * sy),
        (float)(cr * sp * cy + sr * cp * sy),
        (float)(cr * cp * sy - sr * sp * cy)
    };
    float dge_q[4] = {0};
    DgeVisionQuaternionFromAttitude(att_q, dge_q);

    double w = dge_q[0], x = dge_q[1], y = dge_q[2], z = dge_q[3];
    double dge_yaw = atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    double sinp = 2.0 * (w * y - z * x);
    double dge_pitch = asin(sinp > 1.0 ? 1.0 : (sinp < -1.0 ? -1.0 : sinp));
    double dge_roll = atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));

    /* Yaw stays CCW+, pitch flips sign (UP negative), roll flips sign. */
    assert(fabs(dge_yaw - yaw) < 1e-4);
    assert(fabs(dge_pitch + pitch) < 1e-4);
    assert(fabs(dge_roll + roll) < 1e-4);

    /* Non-finite falls back to identity. */
    float bad_q[4] = {NAN, 0.0f, 0.0f, 0.0f};
    DgeVisionQuaternionFromAttitude(bad_q, dge_q);
    assert(dge_q[0] == 1.0f && dge_q[1] == 0.0f && dge_q[2] == 0.0f && dge_q[3] == 0.0f);
}

static void TestEncodePackets(void)
{
    float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    uint8_t imu[DGE_VISION_IMU_LEN];
    assert(DgeVisionEncodeImu(q, imu));
    assert(imu[0] == 0xAAU && imu[9] == 0xDDU);
    int16_t w = (int16_t)((uint16_t)imu[1] | ((uint16_t)imu[2] << 8));
    assert(w == 10000);

    float bad_norm[4] = {0.5f, 0.0f, 0.0f, 0.0f};
    assert(!DgeVisionEncodeImu(bad_norm, imu));

    DgeVisionStatus_s st = {
        .bullet_speed_mps = 15.5f,
        .mode = DGE_VISION_MODE_AUTO_AIM,
        .shooter_ready = true,
        .shot_count = 42U,
        .vx_self_mps = -0.5f,
        .vy_self_mps = 1.25f,
        .ft_angle_rad = 0.1f
    };
    uint8_t bb[DGE_VISION_STATUS_LEN];
    assert(DgeVisionEncodeStatus(&st, bb));
    assert(bb[0] == 0xBBU);
    int16_t spd = (int16_t)((uint16_t)bb[1] | ((uint16_t)bb[2] << 8));
    int16_t mode = (int16_t)((uint16_t)bb[3] | ((uint16_t)bb[4] << 8));
    assert(spd == 1550 && mode == 1);

    uint8_t bc[DGE_VISION_EXT_STATUS_LEN];
    assert(DgeVisionEncodeExtStatus(&st, bc));
    assert(bc[0] == 0xBCU && bc[15] == 0xEEU);
    assert(bc[14] == Get_CRC8_Check_Sum(bc, 14U, 0xFFU));
    assert(bc[3] == 1U && bc[4] == 1U);
    uint16_t shots = (uint16_t)bc[5] | ((uint16_t)bc[6] << 8);
    assert(shots == 42U);
}

static void TestParserStandardAndExtended(void)
{
    DgeVisionParser_s p;
    DgeVisionParserInit(&p);
    DgeVisionCmd_s out;

    /* Noise bytes before valid 0xCC frame must be ignored cleanly. */
    assert(DgeVisionParserPush(&p, 0x12U, 1U, &out) == DGE_VISION_PARSE_NONE);
    assert(DgeVisionParserPush(&p, 0x55U, 2U, &out) == DGE_VISION_PARSE_NONE);

    /* 0xCC: control=1, shoot=1, yaw=0.3000 rad, pitch=-0.2000 rad (UP). */
    const uint8_t cc[8] = {0xCCU, 1U, 1U, 0xB8U, 0x0BU, 0x30U, 0xF8U, 0xEEU};
    DgeVisionParseResult_e res = DGE_VISION_PARSE_NONE;
    for (unsigned i = 0U; i < sizeof(cc); ++i)
    {
        res = DgeVisionParserPush(&p, cc[i], 100U, &out);
    }
    assert(res == DGE_VISION_PARSE_ACCEPTED);
    assert(out.control && out.shoot && !out.extended);
    assert(fabsf(out.yaw_rad - 0.30f) < 1e-4f);
    assert(fabsf(out.pitch_rad + 0.20f) < 1e-4f);
    assert(out.received_ms == 100U);
    assert(p.rx_cc == 1U && p.rx_bad == 0U);

    /* Corrupt 0xCD followed immediately by a valid 0xCD must reject and resync. */
    uint8_t cd[14] = {0xCDU, 1U, 0U, 7U, 0xE8U, 0x03U, 0x18U, 0xFCU, 0xFAU, 0x00U, 0x06U, 0xFFU, 0U, 0xEEU};
    cd[12] = Get_CRC8_Check_Sum(cd, 12U, 0xFFU);
    uint8_t bad_cd[14];
    memcpy(bad_cd, cd, sizeof(cd));
    bad_cd[12] ^= 0xFFU;
    for (unsigned i = 0U; i < sizeof(bad_cd); ++i)
    {
        res = DgeVisionParserPush(&p, bad_cd[i], 110U, &out);
    }
    assert(res == DGE_VISION_PARSE_REJECTED && p.rx_bad == 1U);

    for (unsigned i = 0U; i < sizeof(cd); ++i)
    {
        res = DgeVisionParserPush(&p, cd[i], 120U, &out);
    }
    assert(res == DGE_VISION_PARSE_ACCEPTED);
    assert(out.control && !out.shoot && out.extended && out.shoot_seq == 7U);
    assert(fabsf(out.yaw_rad - 0.10f) < 1e-4f);
    assert(fabsf(out.pitch_rad + 0.10f) < 1e-4f);
    assert(fabsf(out.yaw_vel_rad_s - 0.25f) < 1e-3f);
    assert(fabsf(out.pitch_vel_rad_s + 0.25f) < 1e-3f);
    assert(p.rx_cd == 1U);
}

static void TestTargetMapping(void)
{
    DgeVisionCmd_s cmd = {
        .control = true,
        .extended = true,
        .yaw_rad = -3.04f,     /* across +/-pi seam from imu_yaw=+3.04 */
        .pitch_rad = -0.30f,   /* UP in DGE_hero => +0.30 in fashejigou */
        .yaw_vel_rad_s = 0.5f,
        .pitch_vel_rad_s = -0.2f
    };
    DgeVisionTargetOut_s mapped;
    assert(DgeVisionMapTargetToGimbal(&cmd, 3.04f, 0.10f, 10.0, 0.10, -0.60f, 0.80f, &mapped));
    double expected_dyaw = remainder(-3.04 - 3.04, 2.0 * PI);
    assert(fabs(mapped.yaw_rad - (10.0 + expected_dyaw)) < 1e-5);
    assert(fabs(mapped.pitch_rad - 0.30) < 1e-5);
    assert(mapped.vel_valid);
    assert(fabsf(mapped.yaw_vel_rad_s - 0.5f) < 1e-5f);
    assert(fabsf(mapped.pitch_vel_rad_s - 0.2f) < 1e-5f);

    /* Pitch clamp to forward limit. */
    cmd.pitch_rad = -1.20f;
    assert(DgeVisionMapTargetToGimbal(&cmd, 0.0f, 0.0f, 0.0, 0.0, -0.60f, 0.80f, &mapped));
    assert(fabs(mapped.pitch_rad - 0.80) < 1e-5);

    /* Reject NaN and extreme angles. */
    cmd.yaw_rad = NAN;
    assert(!DgeVisionMapTargetToGimbal(&cmd, 0.0f, 0.0f, 0.0, 0.0, -0.60f, 0.80f, &mapped));

    /* DgeVisionCmdToImuWorld: flips pitch sign, clamps pitch, preserves extended vel. */
    DgeVisionCmd_s wcmd = {
        .control = true,
        .extended = true,
        .yaw_rad = 0.30f,
        .pitch_rad = -0.35f,
        .yaw_vel_rad_s = 0.4f,
        .pitch_vel_rad_s = -0.2f
    };
    DgeVisionTargetOut_s world;
    assert(DgeVisionCmdToImuWorld(&wcmd, -0.60f, 0.80f, &world));
    assert(fabs(world.yaw_rad - 0.30) < 1e-5);
    assert(fabs(world.pitch_rad - 0.35) < 1e-5);
    assert(world.vel_valid);
    assert(fabsf(world.yaw_vel_rad_s - 0.4f) < 1e-5f);
    assert(fabsf(world.pitch_vel_rad_s - 0.2f) < 1e-5f);

    wcmd.pitch_rad = -1.20f;
    wcmd.extended = false;
    assert(DgeVisionCmdToImuWorld(&wcmd, -0.60f, 0.80f, &world));
    assert(fabs(world.pitch_rad - 0.80) < 1e-5);
    assert(!world.vel_valid && world.yaw_vel_rad_s == 0.0f && world.pitch_vel_rad_s == 0.0f);

    wcmd.pitch_rad = 1.20f;
    assert(DgeVisionCmdToImuWorld(&wcmd, -0.60f, 0.80f, &world));
    assert(fabs(world.pitch_rad + 0.60) < 1e-5);

    wcmd.yaw_rad = NAN;
    assert(!DgeVisionCmdToImuWorld(&wcmd, -0.60f, 0.80f, &world));
    wcmd.yaw_rad = 3.50f;
    assert(!DgeVisionCmdToImuWorld(&wcmd, -0.60f, 0.80f, &world));
}

int main(void)
{
    TestQuaternionConversion();
    TestEncodePackets();
    TestParserStandardAndExtended();
    TestTargetMapping();
    puts("PASS: dge_vision quaternion, encode, 0xCC/0xCD parser + CRC8 resync, target mapping");
    return 0;
}
