/* Compiles the REAL pair port; HAL calls only touch this test's fake registers. */
#include "dual_gimbal_port.h"
#include "test_hal.h"
#include <assert.h>
#include <string.h>

static FDCAN_GlobalTypeDef registers;
FDCAN_HandleTypeDef hfdcan1 = {.Instance = &registers};
UART_HandleTypeDef huart5;
static UART_HandleTypeDef visual;
static uint32_t mask, tick = 123U, free_level = 3U, bus_off;
static unsigned sends, aborts, fail_send, rx_count, init_calls, uart_calls;
static uint8_t *rc_byte, *vis_byte;
static bool abort_failure;
static uint32_t rx_id = 17U;
uint32_t __get_PRIMASK(void)
{
    return mask;
}
void __disable_irq(void)
{
    mask = 1U;
}
void __set_PRIMASK(uint32_t value)
{
    mask = value;
}
void __DMB(void) { }
uint32_t HAL_GetTick(void)
{
    return tick;
}
HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *h)
{
    assert(h == &hfdcan1);
    ++init_calls;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, const FDCAN_FilterTypeDef *f)
{
    assert(h == &hfdcan1 && f->FilterID2 == 0U);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b, uint32_t c, uint32_t d)
{
    assert(h == &hfdcan1 && a == FDCAN_REJECT && b == FDCAN_REJECT && c == FDCAN_REJECT_REMOTE && d == FDCAN_REJECT_REMOTE);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h)
{
    assert(h == &hfdcan1);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, uint32_t flags, uint32_t index)
{
    assert(h == &hfdcan1 && index == 0U && flags == (FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST));
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *h, uint32_t pending)
{
    assert(h == &hfdcan1 && pending == registers.TXBRP && pending != 0U);
    ++aborts;
    /* Cancellation request is asynchronous: preserve pending register here. */
    return abort_failure ? HAL_ERROR : HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef *h, FDCAN_ProtocolStatusTypeDef *s)
{
    assert(h == &hfdcan1);
    s->BusOff = bus_off;
    return HAL_OK;
}
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *h)
{
    assert(h == &hfdcan1);
    return free_level;
}
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h, const FDCAN_TxHeaderTypeDef *f, const uint8_t *b)
{
    assert(h == &hfdcan1 && f->IdType == FDCAN_STANDARD_ID && b != NULL);
    assert(h->Init.Mode == FDCAN_MODE_NORMAL);
    ++sends;
    if (sends == fail_send)
    {
        return HAL_ERROR;
    }
    registers.TXBRP |= 1U << (sends % 3U);
    return HAL_OK;
}
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *h, uint32_t fifo)
{
    assert(h == &hfdcan1 && fifo == FDCAN_RX_FIFO0);
    return rx_count;
}
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo, FDCAN_RxHeaderTypeDef *f, uint8_t *data)
{
    assert(h == &hfdcan1 && fifo == FDCAN_RX_FIFO0 && rx_count > 0U);
    --rx_count;
    *f = (FDCAN_RxHeaderTypeDef){.Identifier = rx_id, .DataLength = FDCAN_DLC_BYTES_8};
    memset(data, 0, 8U);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *b, uint16_t n)
{
    assert(n == 1U);
    ++uart_calls;
    if (h == &huart5)
    {
        rc_byte = b;
    }
    else
    {
        assert(h == &visual);
        vis_byte = b;
    }
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *h)
{
    assert((h == &huart5 || h == &visual) && mask == 0U);
    return HAL_OK;
}

int main(int argc, char **argv)
{
    bool off = argc > 1 && strcmp(argv[1], "off") == 0;
    bool locked = argc > 1 && strcmp(argv[1], "locked") == 0;
    assert(!DualPortBindVisionUart(&huart5));
    assert(DualPortBindVisionUart(&visual));
    assert(DualPortInit(!off, !off, !off, !locked));
    assert(!DualPortBindVisionUart(NULL));
    assert(!DualPortInit(true, true, true, true));
    DualPortStats_s stats;
    DualPortGetStats(&stats);
    DmMitFrame_s f[2] = {{.id = 1U, .length = 8U}, {.id = 2U, .length = 8U}};
    if (off)
    {
        assert(init_calls == 0U && uart_calls == 0U && !stats.output_allowed);
        assert(!DualPortSendBatch(NULL, f, 3U, false));
        return 0;
    }
#if defined(ROBOT_GIMBAL_OBSERVE)
    assert(!stats.output_allowed && hfdcan1.Init.Mode == FDCAN_MODE_BUS_MONITORING);
    assert(!DualPortSendBatch(NULL, f, 3U, false) && sends == 0U);
#else
    if (locked)
    {
        assert(!stats.output_allowed && hfdcan1.Init.Mode == FDCAN_MODE_BUS_MONITORING);
        assert(!DualPortSendBatch(NULL, f, 3U, false) && sends == 0U);
        return 0;
    }
    assert(stats.output_allowed && DualPortSendBatch(NULL, f, 3U, false));
    assert(sends == 2U && aborts == 0U); /* Yaw's pending frame MUST survive Pitch submission. */
    assert(!DualPortSendBatch(NULL, f, 3U, false) && sends == 2U);
    assert(!DualPortSendBatch(NULL, f, 3U, true)); /* Emergency only accepts FD. */
    registers.TXBRP = 0U;
    fail_send = sends + 2U;
    assert(!DualPortSendBatch(NULL, f, 3U, false)); /* Partial pair enqueue failure. */
    for (unsigned i = 0U; i < 2U; ++i)
    {
        memset(f[i].data, 0xFF, 8U);
        f[i].data[7] = 0xFDU;
    }
    assert(DualPortSendBatch(NULL, f, 3U, true) && aborts == 1U);
    abort_failure = true;
    assert(!DualPortSendBatch(NULL, f, 3U, true));
    abort_failure = false;
    registers.TXBRP = 0U;
    free_level = 1U;
    assert(!DualPortSendBatch(NULL, f, 3U, false));
    free_level = 3U;
    bus_off = 1U;
    assert(!DualPortSendBatch(NULL, f, 3U, false));
#endif
    *rc_byte = 0x42U;
    HAL_UART_RxCpltCallback(&huart5);
    *vis_byte = 0x55U;
    HAL_UART_RxCpltCallback(&visual);
    DualPortByte_s b;
    assert(DualPortPopRemote(&b) && b.byte == 0x42U && b.received_ms == tick);
    assert(DualPortPopVision(&b) && b.byte == 0x55U && b.received_ms == tick);
    rx_count = 1U;
    HAL_FDCAN_RxFifo0Callback(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    DualPortCan_s rx;
    assert(DualPortPopCan(&rx) && rx.frame.id == 17U && rx.received_ms == tick);
    for (unsigned n = 0U; n < 300U; ++n)
    {
        HAL_UART_RxCpltCallback(&huart5);
    }
    assert(DualPortTakeFaults() == (DUAL_PORT_REMOTE | DUAL_PORT_OVERFLOW));
    assert(!DualPortPopRemote(&b) && DualPortTakeFaults() == 0U);
    rx_count = 64U;
    HAL_FDCAN_RxFifo0Callback(&hfdcan1, FDCAN_IT_RX_FIFO0_MESSAGE_LOST);
    assert(DualPortTakeFaults() == (DUAL_PORT_CAN | DUAL_PORT_OVERFLOW));
    assert(!DualPortPopCan(&rx));
    HAL_UART_ErrorCallback(&visual);
    assert(DualPortTakeFaults() == DUAL_PORT_VISION && mask == 0U);
    unsigned tx_before = sends;
    for (unsigned i = 0U; i < 10U; ++i)
    {
        rx_id = 0x200U + i;
        rx_count = 1U;
        ++tick;
        HAL_FDCAN_RxFifo0Callback(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    }
    DualPortGetStats(&stats);
    assert(stats.monitor_replaced == 3U && stats.fault_history != 0U);
    unsigned found = 0U;
    for (unsigned i = 0U; i < DUAL_PORT_MONITOR_IDS; ++i)
    {
        found += stats.monitor[i].seen;
        assert(stats.monitor[i].latest.received_ms <= tick);
    }
    assert(found == DUAL_PORT_MONITOR_IDS && sends == tx_before);
    assert(DualPortPopCan(&rx)); /* Inspection never consumes the control queue. */
    assert(DualPortTakeFaults() == 0U);
    return 0;
}
