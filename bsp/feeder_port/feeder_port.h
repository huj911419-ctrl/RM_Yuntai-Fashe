/** @file feeder_port.h
 * @brief Feeder DM MIT bus port on FDCAN2, reusing bsp/can registration.
 *  rx master ID -> esc ID 0. No UART/vision ownership. IRQ only pushes bounded
 *  frames into a fixed ring; the single control task pops them. */
#ifndef FEEDER_PORT_H
#define FEEDER_PORT_H
#include "dm_mit.h"
#include <stdbool.h>
#include <stdint.h>

#define FEEDER_PORT_QUEUE_DEPTH 8U

typedef struct
{
    DmMitFrame_s frame;
    uint32_t received_ms;
} FeederPortCan_s;

typedef struct
{
    uint32_t received, sent, rejected, overflow;
    bool initialized;
} FeederPortStats_s;

/** Register one standard-ID instance on hfdcan2 (tx=esc_id, rx=master_id).
 *  Returns false if already initialized or registration fails. No frame sender
 *  is enabled here; CAN2 is shared with the three C620 wheels already. */
bool FeederPortInit(uint16_t esc_id, uint16_t master_id);
/** Submit one prepared frame (id follows the frame; MIT uses esc_id 0 and
 *  parameter ID 0x7FF for the mode read). Task owner only. */
bool FeederPortSend(const DmMitFrame_s *frame);
/** Nonblocking pop of the oldest queued feedback frame. */
bool FeederPortPop(FeederPortCan_s *out);
void FeederPortGetStats(FeederPortStats_s *stats);
#endif