#ifndef HOST_TRACK_H
#define HOST_TRACK_H

#include <stdbool.h>
#include <stdint.h>

/* Wire layout (17 bytes, little-endian):
 * 0..1   0x48 0x54 ("HT")
 * 2      sequence, incremented modulo 256
 * 3..6   yaw_rad, IEEE 754 binary32
 * 7..10  pitch_rad, IEEE 754 binary32
 * 11..14 yaw_rate_rad_s, IEEE 754 binary32
 * 15..16 CRC-16/MCRF4XX over bytes 0..14 (reflected polynomial 0x8408,
 *        initial 0xFFFF, final XOR 0, least significant byte first).
 */
#define HOST_TRACK_FRAME_SIZE 17U

typedef struct
{
    uint8_t sequence;
    float yaw_rad;
    float pitch_rad;
    float yaw_rate_rad_s;
} HostTrackFrame_s;

typedef struct
{
    uint8_t bytes[HOST_TRACK_FRAME_SIZE];
    uint8_t count;
} HostTrackParser_s;

typedef enum { HOST_TRACK_NONE, HOST_TRACK_REJECTED, HOST_TRACK_ACCEPTED } HostTrackResult_e;

/* Encode one finite command into exactly HOST_TRACK_FRAME_SIZE bytes. */
bool HostTrackEncode(const HostTrackFrame_s *frame, uint8_t out[HOST_TRACK_FRAME_SIZE]);
/* Zero-initialize the parser at startup and after transport loss. Only an
 * accepted frame updates out. The caller owns timestamps and sequence checks. */
HostTrackResult_e HostTrackPush(HostTrackParser_s *parser, uint8_t byte, HostTrackFrame_s *out);

#endif
