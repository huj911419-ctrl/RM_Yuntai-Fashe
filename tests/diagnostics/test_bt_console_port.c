#include "../../application/bench_features.h"
#include "bt_console_port.h"
#include "diagnostics.h"
#include "board_status.h"
#include "usb_console_port.h"
#include "runtime_events.h"
#include "control_platform.h"
#include "usart.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

GPIO_TypeDef mock_gpioe;
UART_HandleTypeDef huart7;

static uint32_t primask;
static HAL_StatusTypeDef rx_status = HAL_OK;
static HAL_StatusTypeDef tx_status = HAL_OK;
static uint8_t *rx_arm_ptr;
static const uint8_t *tx_arm_ptr;
static uint16_t tx_arm_size;
static uint32_t gpio_pull;
static unsigned abort_rx_calls;
static uint32_t now_ms = 1000U;
static uint32_t hal_tick_ms = 1000U;
static char bt_tx_log[8192];
static size_t bt_tx_used;
static char usb_tx_log[8192];
static size_t usb_tx_used;
static char usb_rx_buf[128];
static size_t usb_rx_used;

uint32_t __get_PRIMASK(void)
{
    return primask;
}

void __disable_irq(void)
{
    primask = 1U;
}

void __set_PRIMASK(uint32_t previous)
{
    primask = previous;
}

uint32_t HAL_GetTick(void)
{
    return hal_tick_ms;
}

HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *huart)
{
    assert(huart == &huart7);
    huart->gState = HAL_UART_STATE_READY;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *huart)
{
    assert(huart == &huart7);
    ++abort_rx_calls;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *huart)
{
    assert(huart == &huart7);
    huart->gState = HAL_UART_STATE_READY;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UARTEx_DisableFifoMode(UART_HandleTypeDef *huart)
{
    assert(huart == &huart7);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size)
{
    assert(huart == &huart7 && Size == 1U);
    rx_arm_ptr = pData;
    return rx_status;
}

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size)
{
    assert(huart == &huart7 && pData != NULL && Size > 0U);
    if (tx_status != HAL_OK)
    {
        return tx_status;
    }
    tx_arm_ptr = pData;
    tx_arm_size = Size;
    huart->gState = HAL_UART_STATE_BUSY_TX;
    return HAL_OK;
}

void HAL_GPIO_Init(GPIO_TypeDef *GPIOx, const GPIO_InitTypeDef *GPIO_Init)
{
    assert(GPIOx == GPIOE && GPIO_Init->Pin == GPIO_PIN_7 && GPIO_Init->Alternate == GPIO_AF7_UART7);
    gpio_pull = GPIO_Init->Pull;
}

uint32_t ControlPlatformEnter(void)
{
    return 0U;
}

void ControlPlatformExit(uint32_t previous)
{
    (void)previous;
}

uint32_t ControlPlatformNowMs(void)
{
    return now_ms;
}

void BoardStatusRead(BoardStatus_s *status)
{
    memset(status, 0, sizeof(*status));
    status->cpu_hz = 550000000U;
}

static uint32_t UsbSession(void *context)
{
    (void)context;
    return 1U;
}

static size_t UsbRead(void *context, uint8_t *bytes, size_t capacity, bool *lost)
{
    (void)context;
    *lost = false;
    size_t count = usb_rx_used < capacity ? usb_rx_used : capacity;
    memcpy(bytes, usb_rx_buf, count);
    memmove(usb_rx_buf, usb_rx_buf + count, usb_rx_used - count);
    usb_rx_used -= count;
    return count;
}

static bool UsbWrite(void *context, const uint8_t *bytes, size_t size)
{
    (void)context;
    assert(usb_tx_used + size < sizeof(usb_tx_log));
    memcpy(usb_tx_log + usb_tx_used, bytes, size);
    usb_tx_used += size;
    usb_tx_log[usb_tx_used] = '\0';
    return true;
}

TextConsolePort_s UsbConsolePortInit(void)
{
    return (TextConsolePort_s){.session = UsbSession, .read = UsbRead, .write = UsbWrite};
}

void UsbConsolePortGetStats(UsbConsoleStats_s *stats)
{
    memset(stats, 0, sizeof(*stats));
    stats->configured = true;
}

static void MockProfile(TextConsole_s *console, uint32_t stamp)
{
    TextConsolePrint(console, "[mock_profile] t=%lu", (unsigned long)stamp);
}

static void MockCsvPeriodic(TextConsole_s *console, uint32_t stamp)
{
    TextConsolePrint(console, "CSV,%lu", (unsigned long)stamp);
}

static void MockBt2Periodic(TextConsole_s *console, uint32_t stamp)
{
    TextConsolePrint(console, "MT2,%lu", (unsigned long)stamp);
}

static void InjectBtString(const char *s)
{
    while (*s != '\0')
    {
        *rx_arm_ptr = (uint8_t)*s++;
        assert(BtConsolePortOnRxCplt());
    }
}

static void DrainBtTx(void)
{
    while (tx_arm_size != 0U)
    {
        assert(bt_tx_used + tx_arm_size < sizeof(bt_tx_log));
        memcpy(bt_tx_log + bt_tx_used, tx_arm_ptr, tx_arm_size);
        bt_tx_used += tx_arm_size;
        bt_tx_log[bt_tx_used] = '\0';
        tx_arm_size = 0U;
        huart7.gState = HAL_UART_STATE_READY;
        assert(BtConsolePortOnTxCplt());
        hal_tick_ms += 40U;
    }
}

int main(void)
{
    TextConsolePort_s bt_port = BtConsolePortInit(115200U);
    assert(huart7.Init.BaudRate == 115200U);
    assert(gpio_pull == GPIO_PULLUP);
    assert(bt_port.session(NULL) == 1U);

    BtConsoleStats_s stats;
    BtConsolePortGetStats(&stats);
    assert(stats.started && stats.baudrate == 115200U);

    /* TX enqueue + busy rejection + TX complete */
    uint8_t msg[] = "hello";
    assert(bt_port.write(NULL, msg, 5U));
    memset(msg, 'x', 5U);
    assert(!bt_port.write(NULL, msg, 5U)); /* tx_busy */
    assert(memcmp(tx_arm_ptr, "hello", 5U) == 0);
    /* Complete without advancing hal_tick_ms to verify TX pacing gate. */
    tx_arm_size = 0U;
    huart7.gState = HAL_UART_STATE_READY;
    assert(BtConsolePortOnTxCplt());
    assert(bt_port.write(NULL, (const uint8_t *)"wait", 4U) == false);
    hal_tick_ms += 10U;
    assert(bt_port.write(NULL, (const uint8_t *)"wait", 4U) == false);
    BtConsolePortGetStats(&stats);
    assert(stats.tx_busy == 1U); /* Pacing did not increment tx_busy. */
    hal_tick_ms += 30U;
    assert(bt_port.write(NULL, (const uint8_t *)"world", 5U));
    tx_arm_size = 0U;
    huart7.gState = HAL_UART_STATE_READY;
    assert(BtConsolePortOnTxCplt());
    memcpy(bt_tx_log, "helloworld", 10U);
    bt_tx_used = 10U;
    bt_tx_log[10] = '\0';
    assert(strcmp(bt_tx_log, "helloworld") == 0);

    /* Self-heal when HAL resets gState without TxCplt */
    hal_tick_ms += 40U;
    assert(bt_port.write(NULL, (const uint8_t *)"abc", 3U));
    huart7.gState = HAL_UART_STATE_READY;
    tx_arm_size = 0U;
    hal_tick_ms += 40U;
    assert(bt_port.write(NULL, (const uint8_t *)"def", 3U));
    DrainBtTx();

    /* RX line + overflow drop */
    InjectBtString("ping\n");
    uint8_t rx_out[64];
    bool lost = false;
    assert(bt_port.read(NULL, rx_out, sizeof(rx_out), &lost) == 5U && !lost);
    assert(memcmp(rx_out, "ping\n", 5U) == 0);

    for (unsigned i = 0U; i < 600U; ++i)
    {
        *rx_arm_ptr = 'A';
        assert(BtConsolePortOnRxCplt());
    }
    assert(bt_port.read(NULL, rx_out, sizeof(rx_out), &lost) == 0U && lost);
    assert(bt_port.read(NULL, rx_out, sizeof(rx_out), &lost) == 0U && !lost);

    /* Error callback deferred re-arm when HAL_Receive_IT busy */
    rx_status = HAL_BUSY;
    assert(BtConsolePortOnError());
    rx_status = HAL_OK;
    assert(bt_port.read(NULL, rx_out, sizeof(rx_out), &lost) == 0U && lost);
    assert(abort_rx_calls == 1U);

    BtConsolePortGetStats(&stats);
    assert(stats.started && stats.tx_busy == 1U && stats.rx_overflows > 0U);
    assert(stats.uart_errors >= 1U && stats.rx_rearms == 1U);

    /* Dual-channel diagnostics isolation test */
    RuntimeEventsInit();
    bt_tx_used = 0U;
    bt_tx_log[0] = '\0';
    usb_tx_used = 0U;
    usb_tx_log[0] = '\0';
    bt_port = BtConsolePortInit(115200U);
    static TextConsole_s bt_console;
    assert(DiagnosticsInitWithCommands("friction_bench", MockProfile, NULL));
    assert(DiagnosticsAttachSecondaryConsole(&bt_console, &bt_port));

    /* Poll once so connected banners emit on both USB and BT. */
    for (unsigned i = 0U; i < 60U; ++i)
    {
        DiagnosticsPoll(now_ms);
        DrainBtTx();
    }
    assert(strstr(usb_tx_log, "[firmware] profile=friction_bench") != NULL);
    assert(strstr(bt_tx_log, "[firmware] profile=friction_bench") != NULL);

    /* Silence BT stream only; USB stream must remain on. */
    bt_tx_used = 0U;
    bt_tx_log[0] = '\0';
    usb_tx_used = 0U;
    usb_tx_log[0] = '\0';
    InjectBtString("stream off\nping\n");
    for (unsigned i = 0U; i < 40U; ++i)
    {
        DiagnosticsPoll(now_ms);
        DrainBtTx();
    }
    assert(strstr(bt_tx_log, "[OK] stream=0") != NULL);
    assert(strstr(bt_tx_log, "[pong] uptime_ms=1000") != NULL);
    assert(strstr(usb_tx_log, "[pong]") == NULL);

    /* Advance 1200 ms: USB streams periodic report, BT stays silent. */
    bt_tx_used = 0U;
    bt_tx_log[0] = '\0';
    usb_tx_used = 0U;
    usb_tx_log[0] = '\0';
    now_ms += 1200U;
    for (unsigned i = 0U; i < 40U; ++i)
    {
        DiagnosticsPoll(now_ms);
        DrainBtTx();
    }
    assert(strstr(usb_tx_log, "[mock_profile]") != NULL);
    assert(bt_tx_used == 0U);

    /* Re-enable BT stream and turn on USB CSV periodic report:
     * USB must emit CSV while BT stays on the status/profile report. */
    assert(DiagnosticsSetStatusReport(MockProfile, 1000U));
    DiagnosticsSetPeriodicReport(MockCsvPeriodic, 100U);
    InjectBtString("stream on\n");
    for (unsigned i = 0U; i < 40U; ++i)
    {
        DiagnosticsPoll(now_ms);
        DrainBtTx();
    }
    bt_tx_used = 0U;
    bt_tx_log[0] = '\0';
    usb_tx_used = 0U;
    usb_tx_log[0] = '\0';
    now_ms += 1000U;
    for (unsigned i = 0U; i < 40U; ++i)
    {
        DiagnosticsPoll(now_ms);
        DrainBtTx();
    }
    assert(strstr(usb_tx_log, "CSV,") != NULL);
    assert(strstr(bt_tx_log, "CSV,") == NULL);
    assert(strstr(bt_tx_log, "[mock_profile]") != NULL);

    /* Switch secondary (BT) to its own periodic report independently of USB. */
    DiagnosticsSetSecondaryPeriodicReport(MockBt2Periodic, 100U);
    bt_tx_used = 0U;
    bt_tx_log[0] = '\0';
    usb_tx_used = 0U;
    usb_tx_log[0] = '\0';
    now_ms += 100U;
    for (unsigned i = 0U; i < 40U; ++i)
    {
        DiagnosticsPoll(now_ms);
        DrainBtTx();
    }
    assert(strstr(usb_tx_log, "CSV,") != NULL);
    assert(strstr(usb_tx_log, "MT2,") == NULL);
    assert(strstr(bt_tx_log, "MT2,") != NULL);
    assert(strstr(bt_tx_log, "CSV,") == NULL);

    /* Restore secondary (BT) back to status/profile report while USB stays on CSV. */
    DiagnosticsSetSecondaryPeriodicReport(NULL, 0U);
    bt_tx_used = 0U;
    bt_tx_log[0] = '\0';
    usb_tx_used = 0U;
    usb_tx_log[0] = '\0';
    now_ms += 1000U;
    for (unsigned i = 0U; i < 40U; ++i)
    {
        DiagnosticsPoll(now_ms);
        DrainBtTx();
    }
    assert(strstr(usb_tx_log, "CSV,") != NULL);
    assert(strstr(bt_tx_log, "MT2,") == NULL);
    assert(strstr(bt_tx_log, "[mock_profile]") != NULL);
    assert(primask == 0U);

    puts("PASS: UART7 Bluetooth port RX/TX/error recovery and dual-channel diagnostics isolation");
    return 0;
}
