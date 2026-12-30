/** @file gimbal_bench_port.c
 * @brief Shared FDCAN2 adapter backed by bsp_can.c for merged friction_bench + gimbal_dual. */
#include "gimbal_bench_port.h"
#include "bsp_can.h"
#include "can2_handover.h"
#include "dual_gimbal_types.h"
#include "main.h"
#include <string.h>

static CANInstance *dm_can;
static CANInstance *ht_can;
static CANInstance *handover_can;

static GimbalBenchDmCan_s dm_queue[GIMBAL_BENCH_PORT_QUEUE_DEPTH];
static volatile unsigned dm_head, dm_tail;
static volatile uint32_t dm_rx_count, dm_tx_count, dm_rej_count, dm_ovf_count;

static GimbalBenchHtCan_s ht_queue[GIMBAL_BENCH_PORT_QUEUE_DEPTH];
static volatile unsigned ht_head, ht_tail;
static volatile uint32_t ht_rx_count, ht_tx_count, ht_rej_count, ht_ovf_count;

static GimbalBenchHandoverCan_s ho_queue[GIMBAL_BENCH_HANDOVER_QUEUE_DEPTH];
static volatile unsigned ho_head, ho_tail;
static volatile uint32_t ho_rx_count, ho_tx_count, ho_rej_count, ho_ovf_count;

static bool initialized;

static void OnDmFrame(CANInstance *instance)
{
    if (instance == NULL || instance->rx_len != 8U)
    {
        return;
    }
    unsigned next = (dm_head + 1U) % GIMBAL_BENCH_PORT_QUEUE_DEPTH;
    if (next == dm_tail)
    {
        ++dm_ovf_count;
        return;
    }
    GimbalBenchDmCan_s *slot = &dm_queue[dm_head];
    slot->received_ms = HAL_GetTick();
    slot->frame.id = (uint16_t)instance->last_rx_identifier;
    slot->frame.length = 8U;
    memcpy(slot->frame.data, instance->rx_buff, 8U);
    __DMB();
    dm_head = next;
    ++dm_rx_count;
}

static void OnHtFrame(CANInstance *instance)
{
    if (instance == NULL || instance->rx_len < 4U || instance->rx_len > 8U)
    {
        return;
    }
    unsigned next = (ht_head + 1U) % GIMBAL_BENCH_PORT_QUEUE_DEPTH;
    if (next == ht_tail)
    {
        ++ht_ovf_count;
        return;
    }
    GimbalBenchHtCan_s *slot = &ht_queue[ht_head];
    memset(slot, 0, sizeof(*slot));
    slot->received_ms = HAL_GetTick();
    slot->frame.id = instance->last_rx_identifier;
    slot->frame.length = instance->rx_len;
    slot->frame.fd_frame = false;
    slot->frame.brs = false;
    memcpy(slot->frame.data, instance->rx_buff, instance->rx_len);
    __DMB();
    ht_head = next;
    ++ht_rx_count;
}

static void OnHandoverFrame(CANInstance *instance)
{
    if (instance == NULL)
    {
        return;
    }
    unsigned next = (ho_head + 1U) % GIMBAL_BENCH_HANDOVER_QUEUE_DEPTH;
    if (next == ho_tail)
    {
        ++ho_ovf_count;
        return;
    }
    GimbalBenchHandoverCan_s *slot = &ho_queue[ho_head];
    memset(slot, 0, sizeof(*slot));
    slot->received_ms = HAL_GetTick();
    slot->length = instance->rx_len;
    uint8_t copy_len = (instance->rx_len > 8U) ? 8U : instance->rx_len;
    if (copy_len > 0U)
    {
        memcpy(slot->data, instance->rx_buff, copy_len);
    }
    __DMB();
    ho_head = next;
    ++ho_rx_count;
}

bool GimbalBenchPortInit(uint16_t pitch_esc_id, uint16_t pitch_master_id, uint8_t yaw_ht_id)
{
    if (initialized)
    {
        return false;
    }
    initialized = true;

    /* Match FDCAN2 PB5/PB6 slew speed to VERY_HIGH without resetting hfdcan2. */
    uint32_t lock = __get_PRIMASK();
    __disable_irq();
    const uint32_t mask = (3U << (5U * 2U)) | (3U << (6U * 2U));
    GPIOB->OSPEEDR = (GPIOB->OSPEEDR & ~mask) | mask;
    __set_PRIMASK(lock);

    CAN_Init_Config_s dm_cfg = {
        .can_handle = &hfdcan2,
        .tx_id = pitch_esc_id,
        .rx_id = pitch_master_id,
        .rx_id_mask = 0x7FFU,
        .id_type = CAN_ID_STD,
        .can_module_callback = OnDmFrame,
        .id = NULL,
    };
    dm_can = CANRegister(&dm_cfg);

    CAN_Init_Config_s ht_cfg = {
        .can_handle = &hfdcan2,
        .tx_id = HT_FDCAN_TYPE_TINT16 | HT_FDCAN_HOST_SEND_FLAG | yaw_ht_id,
        .rx_id = ((uint32_t)yaw_ht_id << 8),
        .rx_id_mask = 0xFF00UL,
        .id_type = CAN_ID_EXT,
        .can_module_callback = OnHtFrame,
        .id = NULL,
    };
    ht_can = CANRegister(&ht_cfg);

    CAN_Init_Config_s ho_cfg = {
        .can_handle = &hfdcan2,
        .tx_id = CAN2_HANDOVER_TX_ID,
        .rx_id = CAN2_HANDOVER_RX_ID,
        .rx_id_mask = 0x7FFU,
        .id_type = CAN_ID_STD,
        .can_module_callback = OnHandoverFrame,
        .id = NULL,
    };
    handover_can = CANRegister(&ho_cfg);

    return dm_can != NULL && ht_can != NULL && handover_can != NULL;
}

bool GimbalBenchPortSendDm(void *context, const DmMitFrame_s frames[2], uint8_t mask, bool emergency)
{
    (void)context;
    if (dm_can == NULL || frames == NULL || mask == 0U || mask > 3U ||
        (mask & (1U << GIMBAL_YAW)) != 0U)
    {
        ++dm_rej_count;
        return false;
    }
    const DmMitFrame_s *f = &frames[GIMBAL_PITCH];
    if (f->id > 0x7FFU || (f->length != 4U && f->length != 8U))
    {
        ++dm_rej_count;
        return false;
    }
    if (emergency)
    {
        if (f->length != 8U || f->data[7] != 0xFDU)
        {
            ++dm_rej_count;
            return false;
        }
        for (unsigned j = 0U; j < 7U; ++j)
        {
            if (f->data[j] != 0xFFU)
            {
                ++dm_rej_count;
                return false;
            }
        }
    }
    /* Never abort TXBRP globally: Feeder DM4310 (0x00/0x10) shares FDCAN2. */
    FDCAN_ProtocolStatusTypeDef bus = {0};
    if (HAL_FDCAN_GetProtocolStatus(&hfdcan2, &bus) != HAL_OK || bus.BusOff ||
        HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) < 1U)
    {
        ++dm_rej_count;
        return false;
    }
    uint32_t lock = __get_PRIMASK();
    __disable_irq();
    CANSetTxId(dm_can, f->id);
    CANSetDLC(dm_can, f->length);
    memcpy(dm_can->tx_buff, f->data, f->length);
    __set_PRIMASK(lock);
    if (CANTransmit(dm_can, 0.2f) != HAL_OK)
    {
        ++dm_rej_count;
        return false;
    }
    ++dm_tx_count;
    return true;
}

bool GimbalBenchPortSendHt(void *context, const HtFdcanFrame_s *frame, bool emergency)
{
    (void)context;
    if (ht_can == NULL || frame == NULL || frame->fd_frame ||
        frame->id > 0x1FFFFFFFUL || frame->length < 2U || frame->length > 8U)
    {
        ++ht_rej_count;
        return false;
    }
    if (emergency && (frame->data[0] != (uint8_t)HT_MODE_STOP || frame->data[1] != (uint8_t)HT_QUERY_STATE))
    {
        ++ht_rej_count;
        return false;
    }
    FDCAN_ProtocolStatusTypeDef bus = {0};
    if (HAL_FDCAN_GetProtocolStatus(&hfdcan2, &bus) != HAL_OK || bus.BusOff ||
        HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) < 1U)
    {
        ++ht_rej_count;
        return false;
    }
    uint32_t lock = __get_PRIMASK();
    __disable_irq();
    CANSetTxId(ht_can, frame->id);
    CANSetDLC(ht_can, frame->length);
    memset(ht_can->tx_buff, 0, sizeof(ht_can->tx_buff));
    memcpy(ht_can->tx_buff, frame->data, frame->length);
    __set_PRIMASK(lock);
    if (CANTransmit(ht_can, 0.2f) != HAL_OK)
    {
        ++ht_rej_count;
        return false;
    }
    ++ht_tx_count;
    return true;
}

bool GimbalBenchPortSendHandover303(const uint8_t payload[8])
{
    if (handover_can == NULL || payload == NULL)
    {
        ++ho_rej_count;
        return false;
    }
    FDCAN_ProtocolStatusTypeDef bus = {0};
    if (HAL_FDCAN_GetProtocolStatus(&hfdcan2, &bus) != HAL_OK || bus.BusOff ||
        HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) < 1U)
    {
        ++ho_rej_count;
        return false;
    }
    uint32_t lock = __get_PRIMASK();
    __disable_irq();
    CANSetTxId(handover_can, CAN2_HANDOVER_TX_ID);
    CANSetDLC(handover_can, CAN2_HANDOVER_DLC);
    memset(handover_can->tx_buff, 0, sizeof(handover_can->tx_buff));
    memcpy(handover_can->tx_buff, payload, CAN2_HANDOVER_DLC);
    __set_PRIMASK(lock);
    if (CANTransmit(handover_can, 0.2f) != HAL_OK)
    {
        ++ho_rej_count;
        return false;
    }
    ++ho_tx_count;
    return true;
}

bool GimbalBenchPortPopDm(GimbalBenchDmCan_s *out)
{
    if (out == NULL)
    {
        return false;
    }
    uint32_t lock = __get_PRIMASK();
    __disable_irq();
    bool found = dm_head != dm_tail;
    if (found)
    {
        *out = dm_queue[dm_tail];
        dm_tail = (dm_tail + 1U) % GIMBAL_BENCH_PORT_QUEUE_DEPTH;
    }
    __set_PRIMASK(lock);
    return found;
}

bool GimbalBenchPortPopHt(GimbalBenchHtCan_s *out)
{
    if (out == NULL)
    {
        return false;
    }
    uint32_t lock = __get_PRIMASK();
    __disable_irq();
    bool found = ht_head != ht_tail;
    if (found)
    {
        *out = ht_queue[ht_tail];
        ht_tail = (ht_tail + 1U) % GIMBAL_BENCH_PORT_QUEUE_DEPTH;
    }
    __set_PRIMASK(lock);
    return found;
}

bool GimbalBenchPortPopHandover403(GimbalBenchHandoverCan_s *out)
{
    if (out == NULL)
    {
        return false;
    }
    uint32_t lock = __get_PRIMASK();
    __disable_irq();
    bool found = ho_head != ho_tail;
    if (found)
    {
        *out = ho_queue[ho_tail];
        ho_tail = (ho_tail + 1U) % GIMBAL_BENCH_HANDOVER_QUEUE_DEPTH;
    }
    __set_PRIMASK(lock);
    return found;
}

void GimbalBenchPortFlushHt(void)
{
    uint32_t lock = __get_PRIMASK();
    __disable_irq();
    ht_tail = ht_head;
    __set_PRIMASK(lock);
}

void GimbalBenchPortGetStats(GimbalBenchPortStats_s *stats)
{
    if (stats == NULL)
    {
        return;
    }
    uint32_t lock = __get_PRIMASK();
    __disable_irq();
    stats->dm_rx = dm_rx_count;
    stats->dm_tx = dm_tx_count;
    stats->dm_rej = dm_rej_count;
    stats->dm_ovf = dm_ovf_count;
    stats->ht_rx = ht_rx_count;
    stats->ht_tx = ht_tx_count;
    stats->ht_rej = ht_rej_count;
    stats->ht_ovf = ht_ovf_count;
    stats->ho_rx = ho_rx_count;
    stats->ho_tx = ho_tx_count;
    stats->ho_rej = ho_rej_count;
    stats->ho_ovf = ho_ovf_count;
    stats->initialized = initialized;
    __set_PRIMASK(lock);
}
