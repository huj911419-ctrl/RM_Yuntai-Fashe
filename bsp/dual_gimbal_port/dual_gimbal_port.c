#include "dual_gimbal_port.h"
#include "bench_features.h"
#include "fdcan.h"
#include "usart.h"
#include <string.h>

enum { CAN_CAPACITY = 64U, BYTE_CAPACITY = 256U };
typedef struct
{
    DualPortByte_s data[BYTE_CAPACITY];
    volatile unsigned head, tail;
    uint8_t rx;
    UART_HandleTypeDef *uart;
} ByteQueue_s;
static DualPortCan_s can_queue[CAN_CAPACITY];
static volatile unsigned can_head, can_tail;
static ByteQueue_s remote;
#if BENCH_ENABLE_HOST_TRACK
static ByteQueue_s host_track;
#endif
static volatile uint32_t faults;
static DualPortStats_s stats;
static bool initialized, can_enabled;

static void Fault(uint32_t value)
{
    uint32_t lock = __get_PRIMASK();
    __disable_irq();
    faults |= value;
    stats.fault_history |= value;
    if (value & DUAL_PORT_OVERFLOW)
    {
        ++stats.overflow;
    }
    __set_PRIMASK(lock);
}

bool DualPortBindHostTrackUart(UART_HandleTypeDef *uart)
{
#if BENCH_ENABLE_HOST_TRACK
    if (initialized || host_track.uart != NULL || uart == NULL || uart == &huart5 ||
        uart->Instance == NULL || uart->Instance == UART5 ||
        uart->Init.WordLength != UART_WORDLENGTH_8B || uart->Init.Parity != UART_PARITY_NONE ||
        uart->Init.StopBits != UART_STOPBITS_1)
        return false;
    host_track.uart = uart;
    stats.host_track_bound = true;
    return true;
#else
    (void)uart;
    return false;
#endif
}

bool DualPortInit(bool use_can, bool use_remote, bool output_allowed)
{
    if (initialized)
    {
        return false;
    }
#if BENCH_ENABLE_HOST_TRACK
    if (host_track.uart == NULL)
        (void)DualPortBindHostTrackUart(&huart10);
    if (host_track.uart == NULL || HAL_UART_Receive_IT(host_track.uart, &host_track.rx, 1U) != HAL_OK)
        Fault(DUAL_PORT_HOST_TRACK);
#endif
    initialized = true;
    can_enabled = use_can;
    stats.output_allowed = output_allowed && use_can;
    bool ok = true;
    if (use_can)
    {
        hfdcan1.Init.Mode = stats.output_allowed ? FDCAN_MODE_NORMAL : FDCAN_MODE_BUS_MONITORING;
        FDCAN_FilterTypeDef filter = {.IdType = FDCAN_STANDARD_ID, .FilterIndex = 0U,
            .FilterType = FDCAN_FILTER_MASK, .FilterConfig = FDCAN_FILTER_TO_RXFIFO0};
        ok = HAL_FDCAN_Init(&hfdcan1) == HAL_OK &&
             HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) == HAL_OK &&
             HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                 FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK &&
             HAL_FDCAN_Start(&hfdcan1) == HAL_OK &&
             HAL_FDCAN_ActivateNotification(&hfdcan1,
                 FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST, 0U) == HAL_OK;
    }
    remote.uart = use_remote ? &huart5 : NULL;
    if (remote.uart != NULL && HAL_UART_Receive_IT(remote.uart, &remote.rx, 1U) != HAL_OK)
    {
        ok = false;
        Fault(DUAL_PORT_REMOTE);
    }
    if (!ok)
    {
        stats.output_allowed = false;
        Fault(DUAL_PORT_CAN);
    }
    return ok;
}

bool DualPortSendBatch(void *context, const DmMitFrame_s frames[2], uint8_t mask, bool emergency)
{
    (void)context;
    if (!stats.output_allowed || frames == NULL || mask == 0U || mask > 3U)
    {
        ++stats.rejected;
        return false;
    }
    unsigned count = 0U;
    for (unsigned i = 0U; i < 2U; ++i)
    {
        if (!(mask & (1U << i)))
        {
            continue;
        }
        const DmMitFrame_s *f = &frames[i];
        if (f->id > 0x7FFU || (f->length != 4U && f->length != 8U))
        {
            ++stats.rejected;
            return false;
        }
        if (emergency)
        {
            for (unsigned j = 0U; j < 7U; ++j)
            {
                if (f->length != 8U || f->data[j] != 0xFFU || f->data[7] != 0xFDU)
                {
                    ++stats.rejected;
                    return false;
                }
            }
        }
        ++count;
    }
    uint32_t pending = hfdcan1.Instance->TXBRP;
    if (pending != 0U)
    {
        if (!emergency)
        {
            ++stats.rejected;
            return false; /* Never cancel the first axis while submitting the second. */
        }
        /* This firmware owns CAN1 for this pair only. A pair-wide fault revokes
         * BOTH axes; no unrelated-device or per-axis cancellation is promised. */
        if (HAL_FDCAN_AbortTxRequest(&hfdcan1, pending) != HAL_OK)
        {
            ++stats.rejected;
            return false;
        }
        ++stats.aborted;
    }
    FDCAN_ProtocolStatusTypeDef bus = {0};
    if (HAL_FDCAN_GetProtocolStatus(&hfdcan1, &bus) != HAL_OK || bus.BusOff ||
        HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) < count)
    {
        ++stats.rejected;
        return false;
    }
    for (unsigned i = 0U; i < 2U; ++i)
    {
        if (!(mask & (1U << i)))
        {
            continue;
        }
        FDCAN_TxHeaderTypeDef header = {.Identifier = frames[i].id, .IdType = FDCAN_STANDARD_ID,
            .TxFrameType = FDCAN_DATA_FRAME, .DataLength = frames[i].length == 8U ? FDCAN_DLC_BYTES_8 : FDCAN_DLC_BYTES_4,
            .ErrorStateIndicator = FDCAN_ESI_ACTIVE, .BitRateSwitch = FDCAN_BRS_OFF,
            .FDFormat = FDCAN_CLASSIC_CAN, .TxEventFifoControl = FDCAN_NO_TX_EVENTS};
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, frames[i].data) != HAL_OK)
        {
            ++stats.rejected;
            return false; /* Runtime performs a bounded emergency stop of BOTH. */
        }
        ++stats.sent;
    }
    return true;
}

static void Monitor(const FDCAN_RxHeaderTypeDef *header, const uint8_t data[8], uint32_t stamp)
{
    unsigned slot = DUAL_PORT_MONITOR_IDS;
    for (unsigned i = 0U; i < DUAL_PORT_MONITOR_IDS; ++i)
    {
        if (stats.monitor[i].seen && stats.monitor[i].latest.frame.id == header->Identifier)
        {
            slot = i;
            break;
        }
        if (!stats.monitor[i].seen && slot == DUAL_PORT_MONITOR_IDS)
        {
            slot = i;
        }
    }
    if (slot == DUAL_PORT_MONITOR_IDS)
    {
        slot = stats.monitor_replaced++ % DUAL_PORT_MONITOR_IDS;
        stats.monitor[slot] = (DualPortMonitor_s){0};
    }
    DualPortMonitor_s *entry = &stats.monitor[slot];
    entry->seen = true;
    ++entry->frames;
    entry->latest.received_ms = stamp;
    entry->latest.frame.id = (uint16_t)header->Identifier;
    entry->latest.frame.length = 8U;
    memcpy(entry->latest.frame.data, data, 8U);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *handle, uint32_t events)
{
    if (!can_enabled || handle != &hfdcan1)
    {
        return;
    }
    if (events & FDCAN_IT_RX_FIFO0_MESSAGE_LOST)
    {
        Fault(DUAL_PORT_CAN | DUAL_PORT_OVERFLOW);
    }
    for (unsigned budget = 0U; budget < CAN_CAPACITY && HAL_FDCAN_GetRxFifoFillLevel(handle, FDCAN_RX_FIFO0); ++budget)
    {
        FDCAN_RxHeaderTypeDef h;
        uint8_t data[64];
        if (HAL_FDCAN_GetRxMessage(handle, FDCAN_RX_FIFO0, &h, data) != HAL_OK)
        {
            Fault(DUAL_PORT_CAN);
            break;
        }
        if (h.IdType != FDCAN_STANDARD_ID || h.RxFrameType != FDCAN_DATA_FRAME ||
            h.FDFormat != FDCAN_CLASSIC_CAN || h.DataLength != FDCAN_DLC_BYTES_8)
        {
            continue;
        }
        uint32_t stamp = HAL_GetTick();
        Monitor(&h, data, stamp);
        unsigned next = (can_head + 1U) % CAN_CAPACITY;
        if (next == can_tail)
        {
            Fault(DUAL_PORT_CAN | DUAL_PORT_OVERFLOW);
            continue;
        }
        DualPortCan_s *slot = &can_queue[can_head];
        slot->received_ms = stamp;
        slot->frame.id = (uint16_t)h.Identifier;
        slot->frame.length = 8U;
        memcpy(slot->frame.data, data, 8U);
        __DMB();
        can_head = next;
        ++stats.can_received;
    }
}

static void ReceiveByte(ByteQueue_s *queue, uint32_t fault, uint32_t *count)
{
    unsigned next = (queue->head + 1U) % BYTE_CAPACITY;
    if (next == queue->tail)
    {
        Fault(fault | DUAL_PORT_OVERFLOW);
    }
    else
    {
        queue->data[queue->head] = (DualPortByte_s){.byte = queue->rx, .received_ms = HAL_GetTick()};
        __DMB();
        queue->head = next;
    }
    ++*count;
    if (HAL_UART_Receive_IT(queue->uart, &queue->rx, 1U) != HAL_OK)
    {
        Fault(fault);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == NULL)
        return;
    if (uart == remote.uart)
        ReceiveByte(&remote, DUAL_PORT_REMOTE, &stats.remote_bytes);
#if BENCH_ENABLE_HOST_TRACK
    else if (uart == host_track.uart)
        ReceiveByte(&host_track, DUAL_PORT_HOST_TRACK, &stats.host_track_bytes);
#endif
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == NULL)
        return;
    if (uart == remote.uart)
        Fault(DUAL_PORT_REMOTE);
#if BENCH_ENABLE_HOST_TRACK
    else if (uart == host_track.uart)
        Fault(DUAL_PORT_HOST_TRACK);
#endif
}

static bool PopByte(ByteQueue_s *queue, DualPortByte_s *out)
{
    uint32_t lock = __get_PRIMASK();
    __disable_irq();
    bool found = queue->head != queue->tail;
    if (found)
    {
        *out = queue->data[queue->tail];
        queue->tail = (queue->tail + 1U) % BYTE_CAPACITY;
    }
    __set_PRIMASK(lock);
    return found;
}

bool DualPortPopRemote(DualPortByte_s *out)
{
    return PopByte(&remote, out);
}

bool DualPortPopHostTrack(DualPortByte_s *out)
{
#if BENCH_ENABLE_HOST_TRACK
    return PopByte(&host_track, out);
#else
    (void)out;
    return false;
#endif
}

bool DualPortPopCan(DualPortCan_s *out)
{
    uint32_t lock = __get_PRIMASK();
    __disable_irq();
    bool found = can_head != can_tail;
    if (found)
    {
        *out = can_queue[can_tail];
        can_tail = (can_tail + 1U) % CAN_CAPACITY;
    }
    __set_PRIMASK(lock);
    return found;
}

uint32_t DualPortTakeFaults(void)
{
    uint32_t lock = __get_PRIMASK();
    __disable_irq();
    uint32_t result = faults;
    faults = 0U;
    if (result & (DUAL_PORT_CAN | DUAL_PORT_REMOTE))
    {
        can_tail = can_head;
        remote.tail = remote.head;
    }
#if BENCH_ENABLE_HOST_TRACK
    if (result)
        host_track.tail = host_track.head;
#endif
    __set_PRIMASK(lock);
    if ((result & DUAL_PORT_REMOTE) && remote.uart != NULL)
    {
        (void)HAL_UART_AbortReceive(remote.uart);
        if (HAL_UART_Receive_IT(remote.uart, &remote.rx, 1U) != HAL_OK)
        {
            Fault(DUAL_PORT_REMOTE);
        }
    }
#if BENCH_ENABLE_HOST_TRACK
    if ((result & DUAL_PORT_HOST_TRACK) && host_track.uart != NULL)
    {
        (void)HAL_UART_AbortReceive(host_track.uart);
        if (HAL_UART_Receive_IT(host_track.uart, &host_track.rx, 1U) != HAL_OK)
            Fault(DUAL_PORT_HOST_TRACK);
    }
#endif
    return result;
}

void DualPortGetStats(DualPortStats_s *out)
{
    uint32_t lock = __get_PRIMASK();
    __disable_irq();
    *out = stats;
    __set_PRIMASK(lock);
}
