/** @file dual_gimbal_port.h
 * @brief H723 CAN1 pair + UART5 DBUS and explicitly bound vision UART. */
#ifndef DUAL_GIMBAL_PORT_H
#define DUAL_GIMBAL_PORT_H
#include "dual_runtime.h"

enum { DUAL_PORT_CAN = 1U, DUAL_PORT_REMOTE = 2U, DUAL_PORT_VISION = 4U, DUAL_PORT_OVERFLOW = 8U };
typedef struct { uint8_t byte; uint32_t received_ms; } DualPortByte_s;
typedef struct { DmMitFrame_s frame; uint32_t received_ms; } DualPortCan_s;
typedef struct
{
    uint32_t can_received, remote_bytes, vision_bytes, rejected, sent, aborted, overflow;
    bool output_allowed, vision_bound;
} DualPortStats_s;
/** Bind one already configured UART handle before Init; NULL means unbound.
 * Never binds USB or guesses pins/baud. UART5 cannot be used for vision. */
bool DualPortBindVisionUart(void *uart_handle);
/** Once before scheduler. Observe build permanently rejects CAN transmission.
 * When output_allowed=false, CAN1 is started in bus-monitoring mode. */
bool DualPortInit(bool use_can, bool use_remote, bool use_vision, bool output_allowed);
bool DualPortSendBatch(void *context, const DmMitFrame_s frames[2], uint8_t mask, bool emergency);
bool DualPortPopCan(DualPortCan_s *frame);
bool DualPortPopRemote(DualPortByte_s *byte);
bool DualPortPopVision(DualPortByte_s *byte);
uint32_t DualPortTakeFaults(void);
void DualPortGetStats(DualPortStats_s *stats);
#endif
