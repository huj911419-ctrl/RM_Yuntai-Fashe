/** @file uart7_vision_port.c
 *  @brief Interrupt-driven UART7 (PE7=RX, PE8=TX) binary transport for MiniPC auto-aim. */
#include "uart7_vision_port.h"
#include "usart.h"
#include <string.h>

#define UART7_VISION_RX_CAP 256U
#define UART7_VISION_TX_CAP 64U

static Uart7VisionByte_s rx_ring[UART7_VISION_RX_CAP];
static uint8_t tx_buf[UART7_VISION_TX_CAP];
static uint8_t rx_byte;
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static volatile uint16_t tx_inflight_size;
static volatile bool rx_needs_rearm;
static volatile bool tx_busy;
static volatile bool active;
static Uart7VisionPortStats_s stats;

static uint32_t Lock(void)
{
    uint32_t previous = __get_PRIMASK();
    __disable_irq();
    return previous;
}

void Uart7VisionPortInit(uint32_t baudrate)
{
    uint32_t previous = Lock();
    active = false;
    rx_head = 0U;
    rx_tail = 0U;
    tx_inflight_size = 0U;
    rx_needs_rearm = false;
    tx_busy = false;
    memset(&stats, 0, sizeof(stats));
    stats.baudrate = baudrate;
    __set_PRIMASK(previous);

    (void)HAL_UART_Abort(&huart7);
    huart7.Init.BaudRate = baudrate;
    if (HAL_UART_Init(&huart7) != HAL_OK)
    {
        ++stats.io_errors;
        return;
    }
    (void)HAL_UARTEx_DisableFifoMode(&huart7);

#ifdef GPIOE
    {
        /* Keep UART7_RX (PE7) idle-high when MiniPC cable is unplugged. */
        GPIO_InitTypeDef rx_pin = {0};
        rx_pin.Pin = GPIO_PIN_7;
        rx_pin.Mode = GPIO_MODE_AF_PP;
        rx_pin.Pull = GPIO_PULLUP;
        rx_pin.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        rx_pin.Alternate = GPIO_AF7_UART7;
        HAL_GPIO_Init(GPIOE, &rx_pin);
    }
#endif

    active = true;
    stats.started = (HAL_UART_Receive_IT(&huart7, &rx_byte, 1U) == HAL_OK);
    if (!stats.started)
    {
        rx_needs_rearm = true;
        ++stats.io_errors;
    }
}

bool Uart7VisionPortPop(Uart7VisionByte_s *out)
{
    if (out == NULL)
    {
        return false;
    }
    uint32_t previous = Lock();
    if (rx_needs_rearm && active)
    {
        rx_needs_rearm = false;
        (void)HAL_UART_AbortReceive_IT(&huart7);
        stats.started = (HAL_UART_Receive_IT(&huart7, &rx_byte, 1U) == HAL_OK);
        ++stats.rx_rearms;
        if (!stats.started)
        {
            rx_needs_rearm = true;
            ++stats.io_errors;
        }
    }
    bool got = false;
    if (rx_tail != rx_head)
    {
        *out = rx_ring[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1U) % UART7_VISION_RX_CAP);
        got = true;
    }
    __set_PRIMASK(previous);
    return got;
}

bool Uart7VisionPortSend(const uint8_t *bytes, uint16_t len)
{
    if (bytes == NULL || len == 0U || len > sizeof(tx_buf))
    {
        return false;
    }
    uint32_t previous = Lock();
    bool accepted = false;
    if (active)
    {
        /* Recover if an earlier error callback reset UART TX state without TxCplt. */
        if (tx_busy && huart7.gState == HAL_UART_STATE_READY)
        {
            tx_busy = false;
            tx_inflight_size = 0U;
        }
        if (tx_busy)
        {
            ++stats.tx_busy;
        }
        else
        {
            memcpy(tx_buf, bytes, len);
            tx_busy = true;
            tx_inflight_size = len;
            if (HAL_UART_Transmit_IT(&huart7, tx_buf, len) == HAL_OK)
            {
                stats.tx_bytes += (uint32_t)len;
                accepted = true;
            }
            else
            {
                tx_busy = false;
                tx_inflight_size = 0U;
                ++stats.io_errors;
            }
        }
    }
    __set_PRIMASK(previous);
    return accepted;
}

void Uart7VisionPortGetStats(Uart7VisionPortStats_s *out)
{
    if (out == NULL)
    {
        return;
    }
    uint32_t previous = Lock();
    *out = stats;
    out->rx_pending = (uint16_t)((rx_head + UART7_VISION_RX_CAP - rx_tail) % UART7_VISION_RX_CAP);
    __set_PRIMASK(previous);
}

bool Uart7VisionPortOnRxCplt(void)
{
    if (!active)
    {
        return false;
    }
    const uint32_t now_ms = HAL_GetTick();
    ++stats.rx_bytes;
    uint16_t next = (uint16_t)((rx_head + 1U) % UART7_VISION_RX_CAP);
    if (next == rx_tail)
    {
        ++stats.rx_dropped;
        ++stats.rx_overflows;
    }
    else
    {
        rx_ring[rx_head] = (Uart7VisionByte_s){.byte = rx_byte, .received_ms = now_ms};
        rx_head = next;
    }
    if (HAL_UART_Receive_IT(&huart7, &rx_byte, 1U) != HAL_OK)
    {
        rx_needs_rearm = true;
        stats.started = false;
        ++stats.io_errors;
    }
    return true;
}

bool Uart7VisionPortOnTxCplt(void)
{
    if (!active)
    {
        return false;
    }
    stats.tx_completed_bytes += tx_inflight_size;
    tx_inflight_size = 0U;
    tx_busy = false;
    return true;
}

bool Uart7VisionPortOnError(void)
{
    if (!active)
    {
        return false;
    }
    ++stats.io_errors;
    if (HAL_UART_Receive_IT(&huart7, &rx_byte, 1U) != HAL_OK)
    {
        rx_needs_rearm = true;
        stats.started = false;
    }
    else
    {
        stats.started = true;
    }
    return true;
}
