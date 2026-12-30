#include "../../application/bench_features.h"
#include "bt_console_port.h"
#include "usart.h"
#include <string.h>

#if BENCH_BT_UART7_ACTIVE || BENCH_BT_USART10_ACTIVE

#if BENCH_BT_USART10_ACTIVE
#define BT_UART_HANDLE huart10
#else
#define BT_UART_HANDLE huart7
#endif

#define BT_CONSOLE_RX_SIZE 512U
#ifndef BT_CONSOLE_TX_GAP_MS
#define BT_CONSOLE_TX_GAP_MS 40U
#endif

static uint8_t rx_ring[BT_CONSOLE_RX_SIZE];
static uint8_t tx_buf[TEXT_CONSOLE_PACKET_SIZE];
static uint8_t rx_byte;
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static volatile uint16_t tx_inflight_size;
static volatile bool rx_lost;
static volatile bool rx_needs_rearm;
static volatile bool tx_busy;
static volatile bool active;
static uint32_t last_tx_ms;
static bool have_tx;
static BtConsoleStats_s counters;

static uint32_t Lock(void)
{
    uint32_t previous = __get_PRIMASK();
    __disable_irq();
    return previous;
}

static uint32_t Session(void *context)
{
    (void)context;
    return active ? 1U : 0U;
}

static size_t Read(void *context, uint8_t *bytes, size_t capacity, bool *lost)
{
    (void)context;
    uint32_t previous = Lock();
    if (rx_needs_rearm && active)
    {
        rx_needs_rearm = false;
        (void)HAL_UART_AbortReceive_IT(&BT_UART_HANDLE);
        counters.started = (HAL_UART_Receive_IT(&BT_UART_HANDLE, &rx_byte, 1U) == HAL_OK);
        ++counters.rx_rearms;
        if (!counters.started)
        {
            rx_needs_rearm = true;
            ++counters.uart_errors;
        }
    }
    *lost = rx_lost;
    if (rx_lost)
    {
        counters.rx_dropped += (uint32_t)((rx_head + BT_CONSOLE_RX_SIZE - rx_tail) % BT_CONSOLE_RX_SIZE);
        rx_tail = rx_head;
        rx_lost = false;
    }
    size_t count = 0U;
    while (!*lost && count < capacity && count < 64U && rx_tail != rx_head)
    {
        bytes[count++] = rx_ring[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1U) % BT_CONSOLE_RX_SIZE);
    }
    __set_PRIMASK(previous);
    return count;
}

static bool Write(void *context, const uint8_t *bytes, size_t size)
{
    (void)context;
    if (bytes == NULL || size == 0U || size > sizeof(tx_buf))
    {
        return false;
    }
    uint32_t previous = Lock();
    bool accepted = false;
    if (active)
    {
        /* Recover if an earlier error callback reset UART TX state without TxCplt. */
        if (tx_busy && BT_UART_HANDLE.gState == HAL_UART_STATE_READY)
        {
            tx_busy = false;
            tx_inflight_size = 0U;
        }
        if (tx_busy)
        {
            ++counters.tx_busy;
        }
        else
        {
            uint32_t now_ms = HAL_GetTick();
            /* Pace 128 B packets so flow-control-less SPP bridges do not overflow. */
            if (have_tx && (uint32_t)(now_ms - last_tx_ms) < BT_CONSOLE_TX_GAP_MS)
            {
                __set_PRIMASK(previous);
                return false;
            }
            memcpy(tx_buf, bytes, size);
            tx_busy = true;
            tx_inflight_size = (uint16_t)size;
            if (HAL_UART_Transmit_IT(&BT_UART_HANDLE, tx_buf, (uint16_t)size) == HAL_OK)
            {
                last_tx_ms = now_ms;
                have_tx = true;
                counters.tx_accepted_bytes += (uint32_t)size;
                accepted = true;
            }
            else
            {
                tx_busy = false;
                tx_inflight_size = 0U;
                ++counters.uart_errors;
            }
        }
    }
    __set_PRIMASK(previous);
    return accepted;
}

TextConsolePort_s BtConsolePortInit(uint32_t baudrate)
{
    uint32_t previous = Lock();
    active = false;
    rx_head = 0U;
    rx_tail = 0U;
    tx_inflight_size = 0U;
    rx_lost = false;
    rx_needs_rearm = false;
    tx_busy = false;
    last_tx_ms = 0U;
    have_tx = false;
    memset(&counters, 0, sizeof(counters));
    counters.baudrate = baudrate;
    __set_PRIMASK(previous);

    (void)HAL_UART_Abort(&BT_UART_HANDLE);
    BT_UART_HANDLE.Init.BaudRate = baudrate;
    if (HAL_UART_Init(&BT_UART_HANDLE) != HAL_OK)
    {
        ++counters.uart_errors;
        return (TextConsolePort_s){.session = Session, .read = Read, .write = Write, .utf8_packet_size = 0U};
    }
    (void)HAL_UARTEx_DisableFifoMode(&BT_UART_HANDLE);

#ifdef GPIOE
    {
#if BENCH_BT_USART10_ACTIVE
        /* Keep USART10_RX (PE2) idle-high and configure TX (PE3) AF11. */
        GPIO_InitTypeDef pin = {0};
        pin.Pin = GPIO_PIN_2;
        pin.Mode = GPIO_MODE_AF_PP;
        pin.Pull = GPIO_PULLUP;
        pin.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        pin.Alternate = GPIO_AF4_USART10;
        HAL_GPIO_Init(GPIOE, &pin);

        pin.Pin = GPIO_PIN_3;
        pin.Pull = GPIO_NOPULL;
        pin.Alternate = GPIO_AF11_USART10;
        HAL_GPIO_Init(GPIOE, &pin);
#else
        /* Keep UART7_RX (PE7) idle-high when Bluetooth module is unplugged. */
        GPIO_InitTypeDef rx_pin = {0};
        rx_pin.Pin = GPIO_PIN_7;
        rx_pin.Mode = GPIO_MODE_AF_PP;
        rx_pin.Pull = GPIO_PULLUP;
        rx_pin.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        rx_pin.Alternate = GPIO_AF7_UART7;
        HAL_GPIO_Init(GPIOE, &rx_pin);
#endif
    }
#endif

    active = true;
    counters.started = (HAL_UART_Receive_IT(&BT_UART_HANDLE, &rx_byte, 1U) == HAL_OK);
    if (!counters.started)
    {
        rx_needs_rearm = true;
        ++counters.uart_errors;
    }
    return (TextConsolePort_s){.session = Session, .read = Read, .write = Write, .utf8_packet_size = 0U};
}

void BtConsolePortGetStats(BtConsoleStats_s *stats)
{
    if (stats == NULL)
    {
        return;
    }
    uint32_t previous = Lock();
    *stats = counters;
    stats->rx_pending = (uint16_t)((rx_head + BT_CONSOLE_RX_SIZE - rx_tail) % BT_CONSOLE_RX_SIZE);
    __set_PRIMASK(previous);
}

bool BtConsolePortOnRxCplt(void)
{
    if (!active)
    {
        return false;
    }
    ++counters.rx_bytes;
    uint16_t next = (uint16_t)((rx_head + 1U) % BT_CONSOLE_RX_SIZE);
    if (next == rx_tail || rx_lost)
    {
        ++counters.rx_dropped;
        ++counters.rx_overflows;
        rx_lost = true;
    }
    else
    {
        rx_ring[rx_head] = rx_byte;
        rx_head = next;
    }
    if (HAL_UART_Receive_IT(&BT_UART_HANDLE, &rx_byte, 1U) != HAL_OK)
    {
        rx_needs_rearm = true;
        counters.started = false;
        ++counters.uart_errors;
    }
    return true;
}

bool BtConsolePortOnTxCplt(void)
{
    if (!active)
    {
        return false;
    }
    counters.tx_completed_bytes += tx_inflight_size;
    tx_inflight_size = 0U;
    tx_busy = false;
    return true;
}

bool BtConsolePortOnError(void)
{
    if (!active)
    {
        return false;
    }
    ++counters.uart_errors;
    rx_lost = true;
    if (HAL_UART_Receive_IT(&BT_UART_HANDLE, &rx_byte, 1U) != HAL_OK)
    {
        rx_needs_rearm = true;
        counters.started = false;
    }
    else
    {
        counters.started = true;
    }
    return true;
}

#else

TextConsolePort_s BtConsolePortInit(uint32_t baudrate)
{
    (void)baudrate;
    return (TextConsolePort_s){0};
}

void BtConsolePortGetStats(BtConsoleStats_s *stats)
{
    if (stats != NULL)
    {
        memset(stats, 0, sizeof(*stats));
    }
}

bool BtConsolePortOnRxCplt(void)
{
    return false;
}

bool BtConsolePortOnTxCplt(void)
{
    return false;
}

bool BtConsolePortOnError(void)
{
    return false;
}

#endif
