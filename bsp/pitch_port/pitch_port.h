/** @file pitch_port.h
 * @brief Pitch barrel-pointing DM MIT bus port on FDCAN2, reusing bsp/can
 *  registration. rx master ID -> esc ID. No UART/vision ownership. IRQ only
 *  pushes bounded frames into a fixed ring; the single control task pops them. */
#ifndef PITCH_PORT_H
#define PITCH_PORT_H

#include "dm_mit.h"
#include <stdbool.h>
#include <stdint.h>

#define PITCH_PORT_QUEUE_DEPTH 8U

typedef struct
{
    DmMitFrame_s frame;
    uint32_t received_ms;
} PitchPortCan_s;

typedef struct
{
    uint32_t received;
    uint32_t sent;
    uint32_t rejected;
    uint32_t overflow;
    bool initialized;
} PitchPortStats_s;

/** Register one standard-ID instance on hfdcan2 (tx=esc_id, rx=master_id).
 *  Returns false if already initialized or registration fails. CAN2 may be
 *  shared with the feeder DM4310 using a distinct ESC/Master ID pair. */
bool PitchPortInit(uint16_t esc_id, uint16_t master_id);
/** Submit one prepared frame (id follows the frame; MIT uses esc_id and
 *  parameter ID 0x7FF for the mode read). Task owner only. */
bool PitchPortSend(const DmMitFrame_s *frame);
/** Nonblocking pop of the oldest queued feedback frame. */
bool PitchPortPop(PitchPortCan_s *out);
void PitchPortGetStats(PitchPortStats_s *stats);

#endif
