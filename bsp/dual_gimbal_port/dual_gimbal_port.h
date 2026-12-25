/** @file dual_gimbal_port.h
 * @brief H723 camera gimbal CAN2 (Classic 1M: DM4310 Pitch + HT5036 Yaw) and serial inputs. */
#ifndef DUAL_GIMBAL_PORT_H
#define DUAL_GIMBAL_PORT_H
#include "dm_mit.h"
#include "ht_fdcan.h"

enum { DUAL_PORT_CAN = 1U, DUAL_PORT_REMOTE = 2U, DUAL_PORT_HOST_TRACK = 4U, DUAL_PORT_OVERFLOW = 8U };
typedef struct { uint8_t byte; uint32_t received_ms; } DualPortByte_s;
typedef struct { DmMitFrame_s frame; uint32_t received_ms; } DualPortCan_s;
typedef struct { HtFdcanFrame_s frame; uint32_t received_ms; } DualPortHtCan_s;
#define DUAL_PORT_MONITOR_IDS 8U
typedef struct
{
    DualPortCan_s latest;
    uint32_t frames;
    bool seen;
} DualPortMonitor_s;
typedef struct
{
    uint32_t can_received, ht_can_received, remote_bytes, host_track_bytes;
    uint32_t rejected, sent, ht_sent, ht_rejected, aborted, overflow;
    bool output_allowed, host_track_bound;
    /* Passive standard 8-byte frame cache, including unknown IDs. IRQ-owned;
     * diagnostics copies it without popping RX or changing fault/enable state. */
    DualPortMonitor_s monitor[DUAL_PORT_MONITOR_IDS];
    uint32_t monitor_replaced;
    uint32_t fault_history;
} DualPortStats_s;
/** Configure CAN2 and UART once before the scheduler starts.
 * When output_allowed=false, CAN2 is started in bus-monitoring mode. */
bool DualPortInit(bool use_can, bool use_remote, bool output_allowed);
/** Optionally select a dedicated, initialized 8N1 UART before DualPortInit.
 * The enabled board profile defaults to USART10. UART5 belongs to DT7. */
struct __UART_HandleTypeDef;
bool DualPortBindHostTrackUart(struct __UART_HandleTypeDef *uart);
bool DualPortSendBatch(void *context, const DmMitFrame_s frames[2], uint8_t mask, bool emergency);
bool DualPortSendHt(void *context, const HtFdcanFrame_s *frame, bool emergency);
bool DualPortPopCan(DualPortCan_s *frame);
bool DualPortPopHtCan(DualPortHtCan_s *frame);
bool DualPortPopRemote(DualPortByte_s *byte);
bool DualPortPopHostTrack(DualPortByte_s *byte);
uint32_t DualPortTakeFaults(void);
void DualPortGetStats(DualPortStats_s *stats);
#endif
