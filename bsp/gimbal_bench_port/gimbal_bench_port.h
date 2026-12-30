/** @file gimbal_bench_port.h
 * @brief Shared FDCAN2 adapter for merged dual-axis gimbal (Pitch DM4310 + Yaw HT5036).
 *
 * Reuses bsp_can.c's single HAL_FDCAN_RxFifo0Callback so the Feeder DM4310 (0x00/0x10)
 * shares FDCAN2 safely at Classic 1 Mbps without competing callbacks or global TX aborts. */
#ifndef GIMBAL_BENCH_PORT_H
#define GIMBAL_BENCH_PORT_H

#include "dm_mit.h"
#include "ht_fdcan.h"
#include <stdbool.h>
#include <stdint.h>

#define GIMBAL_BENCH_PORT_QUEUE_DEPTH 64U
#define GIMBAL_BENCH_HANDOVER_QUEUE_DEPTH 16U

typedef struct
{
    DmMitFrame_s frame;
    uint32_t received_ms;
} GimbalBenchDmCan_s;

typedef struct
{
    HtFdcanFrame_s frame;
    uint32_t received_ms;
} GimbalBenchHtCan_s;

typedef struct
{
    uint8_t data[8];
    uint8_t length;
    uint32_t received_ms;
} GimbalBenchHandoverCan_s;

typedef struct
{
    uint32_t dm_rx;
    uint32_t dm_tx;
    uint32_t dm_rej;
    uint32_t dm_ovf;
    uint32_t ht_rx;
    uint32_t ht_tx;
    uint32_t ht_rej;
    uint32_t ht_ovf;
    uint32_t ho_rx;
    uint32_t ho_tx;
    uint32_t ho_rej;
    uint32_t ho_ovf;
    bool initialized;
} GimbalBenchPortStats_s;

bool GimbalBenchPortInit(uint16_t pitch_esc_id, uint16_t pitch_master_id, uint8_t yaw_ht_id);
bool GimbalBenchPortSendDm(void *context, const DmMitFrame_s frames[2], uint8_t mask, bool emergency);
bool GimbalBenchPortSendHt(void *context, const HtFdcanFrame_s *frame, bool emergency);
bool GimbalBenchPortSendHandover303(const uint8_t payload[8]);
bool GimbalBenchPortPopDm(GimbalBenchDmCan_s *out);
bool GimbalBenchPortPopHt(GimbalBenchHtCan_s *out);
bool GimbalBenchPortPopHandover403(GimbalBenchHandoverCan_s *out);
void GimbalBenchPortFlushHt(void);
void GimbalBenchPortGetStats(GimbalBenchPortStats_s *stats);

#endif
