#include "dual_remote.h"
#include "gimbal_vision.h"
#include "crc_ref.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void Rc(DualRemote_s *r, uint32_t now, uint8_t left, uint8_t right, uint16_t yaw, uint16_t pitch)
{
    uint64_t bits = yaw | ((uint64_t)pitch << 11) | ((uint64_t)1024 << 22) |
        ((uint64_t)1024 << 33) | ((uint64_t)right << 44) | ((uint64_t)left << 46);
    for (unsigned i = 0U; i < 18U; ++i)
    {
        DualRemoteReceiveByte(r, i < 6U ? (uint8_t)(bits >> (i * 8U)) : 0U, now);
    }
}

static void PutFloat(uint8_t *bytes, float f)
{
    uint32_t raw;
    memcpy(&raw, &f, sizeof(raw));
    for (unsigned i = 0U; i < 4U; ++i)
    {
        bytes[i] = (uint8_t)(raw >> (8U * i));
    }
}

static void Packet(uint8_t *b, uint8_t seq, float yaw, float pitch, bool target)
{
    memset(b, 0, VISION_SEND_FRAME_LEN);
    b[0] = 0x55U;
    b[1] = 25U;
    b[3] = seq;
    b[4] = Get_CRC8_Check_Sum(b, 4U, 0xFFU);
    b[5] = 1U;
    b[7] = 0xAAU;
    PutFloat(b + 8, pitch);
    PutFloat(b + 12, yaw);
    PutFloat(b + 16, 0.5f);
    b[24] = target ? 1U : 0U;
    b[31] = 0xA5U;
    uint16_t crc = Get_CRC16_Check_Sum(b, 32U, 0xFFFFU);
    b[32] = (uint8_t)crc;
    b[33] = (uint8_t)(crc >> 8);
}

static bool Feed(GimbalVision_s *v, const uint8_t *b, uint32_t now)
{
    bool accepted = false;
    for (unsigned i = 0U; i < VISION_SEND_FRAME_LEN; ++i)
    {
        accepted |= GimbalVisionReceiveByte(v, b[i], now, 7U, 6.2);
    }
    return accepted;
}

int main(void)
{
    DualRemoteConfig_s rc = {.deadband = 80.0f / 660.0f, .expo = 0.5f,
        .max_rate_rad_s = {2.0f, 1.0f}, .direction = {1, -1}, .channel = {0U, 1U}, .timeout_ms = 100U};
    DualRemote_s remote;
    assert(DualRemoteInit(&remote, &rc));
    Rc(&remote, 0U, 2U, 2U, 1024U, 1024U);
    Rc(&remote, 10U, 2U, 2U, 1024U, 1024U);
    DualGimbalRequest_s r = DualRemoteTake(&remote, 10U);
    assert(r.valid && r.centered && r.mode == DUAL_GIMBAL_OFF && r.stop_requested && r.axes == 3U);
    Rc(&remote, 20U, 2U, 1U, 1684U, 1684U);
    r = DualRemoteTake(&remote, 20U);
    assert(r.valid && !r.centered && r.mode == DUAL_GIMBAL_MANUAL);
    assert(r.rate_rad_s[0] == 2.0f && r.rate_rad_s[1] == -1.0f);
    Rc(&remote, 30U, 2U, 3U, 1024U, 1024U);
    r = DualRemoteTake(&remote, 30U);
    assert(r.valid && r.mode == DUAL_GIMBAL_AUTO && r.rate_rad_s[0] == 0.0f);
    Rc(&remote, 40U, 1U, 2U, 1024U, 1024U);
    Rc(&remote, 50U, 2U, 1U, 1024U, 1024U);
    r = DualRemoteTake(&remote, 50U);
    assert(r.stop_requested);
    assert(!DualRemoteTake(&remote, 151U).valid);
    Rc(&remote, 160U, 2U, 1U, 1024U, 1024U);
    assert(DualRemoteTake(&remote, 160U).stop_requested);
    DualRemoteInvalidate(&remote);
    assert(!DualRemoteTake(&remote, 162U).valid);
    rc.manual_only = true;
    assert(DualRemoteInit(&remote, &rc));
    Rc(&remote, 200U, 2U, 2U, 1024U, 1024U);
    Rc(&remote, 210U, 2U, 2U, 1024U, 1024U);
    assert(DualRemoteTake(&remote, 210U).valid);
    Rc(&remote, 220U, 2U, 3U, 1024U, 1024U);
    Rc(&remote, 225U, 2U, 1U, 1024U, 1024U);
    r = DualRemoteTake(&remote, 225U);
    assert(r.valid && r.mode == DUAL_GIMBAL_MANUAL && r.stop_requested);
    Rc(&remote, 230U, 2U, 3U, 1024U, 1024U);
    r = DualRemoteTake(&remote, 230U);
    assert(!r.valid && !r.centered && r.stop_requested && r.mode != DUAL_GIMBAL_AUTO);
    rc.direction[1] = 0;
    assert(!DualRemoteInit(&remote, &rc));

    GimbalVisionConfig_s config = {.radians_per_angle_unit = 1.0f, .radians_per_rate_unit = 1.0f,
        .timeout_ms = 80U, .reference_id = 7U, .contract_confirmed = true, .yaw_wrapped = true};
    GimbalVision_s v;
    assert(GimbalVisionInit(&v, &config));
    uint8_t bytes[VISION_SEND_FRAME_LEN];
    Packet(bytes, 254U, -0.1f, 0.2f, true);
    Vision_Rx_Frame_s legacy;
    assert(VisionUnpackRxFrame(bytes, sizeof(bytes), &legacy));
    assert(legacy.if_get == 1 && legacy.yaw == -0.1f && legacy.pitch == 0.2f);
    assert(Feed(&v, bytes, 10U));
    GimbalVisionTarget_s target = GimbalVisionSnapshot(&v, 10U);
    assert(target.valid && target.angle_rad[0] > 6.0 && target.reference_id == 7U);
    assert(target.rate_valid_mask == 0U && !target.sample_clock_synced && target.acceleration_valid_mask == 0U);
    assert(!Feed(&v, bytes, 20U));
    assert(GimbalVisionSnapshot(&v, 20U).received_ms == 10U);
    Packet(bytes, 253U, 0.5f, 0.2f, true);
    assert(!Feed(&v, bytes, 30U));
    Packet(bytes, 255U, 0.5f, 0.2f, true);
    assert(Feed(&v, bytes, 40U));
    Packet(bytes, 0U, 0.5f, 0.2f, true);
    assert(Feed(&v, bytes, 50U));
    for (unsigned i = 0U; i < 8U; ++i)
    {
        assert(!GimbalVisionReceiveByte(&v, bytes[i], 60U, 7U, 6.2));
    }
    assert(GimbalVisionSnapshot(&v, 130U).valid);
    assert(!GimbalVisionSnapshot(&v, 131U).valid);
    assert(GimbalVisionSnapshot(&v, 131U).received_ms == 50U);
    assert(GimbalVisionInit(&v, &config));
    Packet(bytes, 1U, 0.5f, 0.2f, false);
    assert(Feed(&v, bytes, 150U));
    Packet(bytes, 2U, 0.5f, 0.2f, true);
    assert(Feed(&v, bytes, 160U));
    assert(!GimbalVisionSnapshot(&v, 160U).valid); /* Same batch loss cannot disappear. */
    config.yaw_rate_trusted = true;
    assert(GimbalVisionInit(&v, &config));
    assert(Feed(&v, bytes, UINT32_MAX - 10U));
    target = GimbalVisionSnapshot(&v, 0U);
    assert(target.valid && target.rate_valid_mask == 1U && target.rate_rad_s[0] == 0.5f);
    bytes[15] ^= 1U;
    assert(!Feed(&v, bytes, 10U));
    assert(!GimbalVisionSnapshot(&v, 10U).valid);
    assert(GimbalVisionInit(&v, &config));
    Packet(bytes, 3U, NAN, 0.2f, true);
    assert(Feed(&v, bytes, 20U) && !GimbalVisionSnapshot(&v, 20U).valid);
    assert(GimbalVisionInit(&v, &config));
    Packet(bytes, 4U, 0.1f, 0.2f, true);
    assert(Feed(&v, bytes, 30U));
    Packet(bytes, 5U, 0.1f, 0.2f, true);
    assert(Feed(&v, bytes, 111U));
    assert(!GimbalVisionSnapshot(&v, 111U).valid); /* Expired target cannot silently recover. */
    assert(GimbalVisionInit(&v, &config));
    assert(Feed(&v, bytes, 120U));
    assert(!GimbalVisionReceiveByte(&v, bytes[0], 122U, 8U, 0.0));
    assert(!GimbalVisionSnapshot(&v, 122U).valid); /* Old vision frame cannot adopt new IMU zero. */
    config.contract_confirmed = false;
    assert(!GimbalVisionInit(&v, &config));
    puts("PASS inputs: dual RC, legacy vision wire compatibility, stream/sequence/lease and retained loss");
    return 0;
}
