#include "feeder_port.h"
#include "bsp_can.h"
#include "main.h"
#include <string.h>

/* Reuses bsp/can's shared HAL_FDCAN_RxFifo0Callback; this file defines NO
 * competing FDCAN callback. The ring is bounded to FEEDER_PORT_QUEUE_DEPTH and
 * overflow is counted, never blocking the shared ISR. */
static CANInstance *can;
static FeederPortCan_s queue[FEEDER_PORT_QUEUE_DEPTH];
static volatile unsigned head, tail;
static volatile uint32_t received_count, overflow_count, rejected_count;
static volatile uint32_t sent_count;
static bool initialized;

static void OnFrame(CANInstance *instance)
{
    if (instance == NULL)
    {
        return;
    }
    unsigned next = (head + 1U) % FEEDER_PORT_QUEUE_DEPTH;
    if (next == tail)
    {
        ++overflow_count;
        return;
    }
    FeederPortCan_s *slot = &queue[head];
    slot->received_ms = HAL_GetTick();
    slot->frame.id = (uint16_t)instance->last_rx_identifier;
    slot->frame.length = instance->rx_len;
    memcpy(slot->frame.data, instance->rx_buff, instance->rx_len);
    __DMB();
    head = next;
    ++received_count;
}

bool FeederPortInit(uint16_t esc_id, uint16_t master_id)
{
    if (initialized)
    {
        return false;
    }
    initialized = true;
    CAN_Init_Config_s config =
    {
        .can_handle = &hfdcan1,
        .tx_id = esc_id,
        .rx_id = master_id,
        .rx_id_mask = 0U,
        .id_type = CAN_ID_STD,
        .can_module_callback = OnFrame,
        .id = NULL,
    };
    can = CANRegister(&config);
    return can != NULL;
}

bool FeederPortSend(const DmMitFrame_s *frame)
{
    if (can == NULL || frame == NULL || frame->length == 0U || frame->length > 8U)
    {
        ++rejected_count;
        return false;
    }
    uint32_t lock = __get_PRIMASK();
    __disable_irq();
    CANSetTxId(can, frame->id);
    CANSetDLC(can, frame->length);
    memcpy(can->tx_buff, frame->data, frame->length);
    __set_PRIMASK(lock);
    if (CANTransmit(can, 1.0f) != HAL_OK)
    {
        ++rejected_count;
        return false;
    }
    ++sent_count;
    return true;
}

bool FeederPortPop(FeederPortCan_s *out)
{
    if (out == NULL)
    {
        return false;
    }
    uint32_t lock = __get_PRIMASK();
    __disable_irq();
    bool found = head != tail;
    if (found)
    {
        *out = queue[tail];
        tail = (tail + 1U) % FEEDER_PORT_QUEUE_DEPTH;
    }
    __set_PRIMASK(lock);
    return found;
}

void FeederPortGetStats(FeederPortStats_s *stats)
{
    if (stats == NULL)
    {
        return;
    }
    stats->received = received_count;
    stats->sent = sent_count;
    stats->rejected = rejected_count;
    stats->overflow = overflow_count;
    stats->initialized = initialized;
}