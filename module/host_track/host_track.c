#include "host_track.h"
#include "crc_ref.h"
#include <float.h>
#include <math.h>
#include <string.h>

_Static_assert(sizeof(float) == sizeof(uint32_t) && FLT_RADIX == 2 && FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128,
               "host track requires binary32 floats");

enum { HEADER_H = 0x48U, HEADER_T = 0x54U, CRC_OFFSET = HOST_TRACK_FRAME_SIZE - 2U };

static float ReadFloat(const uint8_t *p)
{
    uint32_t bits = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static void WriteFloat(uint8_t *p, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    for (unsigned i = 0U; i < sizeof(bits); ++i)
        p[i] = (uint8_t)(bits >> (8U * i));
}

static bool FiniteFrame(const HostTrackFrame_s *frame)
{
    return isfinite(frame->yaw_rad) && isfinite(frame->pitch_rad) && isfinite(frame->yaw_rate_rad_s);
}

bool HostTrackEncode(const HostTrackFrame_s *frame, uint8_t out[HOST_TRACK_FRAME_SIZE])
{
    if (frame == NULL || out == NULL || !FiniteFrame(frame))
        return false;
    out[0] = HEADER_H;
    out[1] = HEADER_T;
    out[2] = frame->sequence;
    WriteFloat(out + 3, frame->yaw_rad);
    WriteFloat(out + 7, frame->pitch_rad);
    WriteFloat(out + 11, frame->yaw_rate_rad_s);
    uint16_t crc = Get_CRC16_Check_Sum(out, CRC_OFFSET, 0xFFFFU);
    out[CRC_OFFSET] = (uint8_t)crc;
    out[CRC_OFFSET + 1U] = (uint8_t)(crc >> 8);
    return true;
}

/* A missing byte can make the next header part of the failed candidate. */
static void Resync(HostTrackParser_s *parser)
{
    for (unsigned i = 1U; i < HOST_TRACK_FRAME_SIZE; ++i)
    {
        if (parser->bytes[i] == HEADER_H && (i + 1U == HOST_TRACK_FRAME_SIZE || parser->bytes[i + 1U] == HEADER_T))
        {
            parser->count = HOST_TRACK_FRAME_SIZE - i;
            memmove(parser->bytes, parser->bytes + i, parser->count);
            return;
        }
    }
    parser->count = 0U;
}

HostTrackResult_e HostTrackPush(HostTrackParser_s *parser, uint8_t byte, HostTrackFrame_s *out)
{
    if (parser->count == 0U && byte != HEADER_H)
        return HOST_TRACK_NONE;
    if (parser->count == 1U && byte != HEADER_T)
    {
        parser->count = byte == HEADER_H ? 1U : 0U;
        return HOST_TRACK_NONE;
    }
    parser->bytes[parser->count++] = byte;
    if (parser->count < HOST_TRACK_FRAME_SIZE)
        return HOST_TRACK_NONE;

    const uint8_t *p = parser->bytes;
    uint16_t crc = (uint16_t)(p[CRC_OFFSET] | ((uint16_t)p[CRC_OFFSET + 1U] << 8));
    if (Get_CRC16_Check_Sum(p, CRC_OFFSET, 0xFFFFU) != crc)
    {
        Resync(parser);
        return HOST_TRACK_REJECTED;
    }
    parser->count = 0U;
    HostTrackFrame_s frame = {.sequence = p[2], .yaw_rad = ReadFloat(p + 3), .pitch_rad = ReadFloat(p + 7),
                              .yaw_rate_rad_s = ReadFloat(p + 11)};
    if (!FiniteFrame(&frame))
        return HOST_TRACK_REJECTED;
    *out = frame;
    return HOST_TRACK_ACCEPTED;
}
