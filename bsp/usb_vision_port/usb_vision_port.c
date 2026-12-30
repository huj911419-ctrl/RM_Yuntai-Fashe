/** @file usb_vision_port.c
 *  @brief Exclusive STM32H7 HS USB CDC binary transport for MiniPC auto-aim. */
#include "usb_vision_port.h"
#include "usbd_cdc_if.h"
#include "main.h"
#include <string.h>

#define USB_VISION_RX_CAP        256U
#define USB_VISION_ENDPOINT_RX   512U
#define USB_VISION_ENDPOINT_TX   64U

extern USBD_HandleTypeDef hUsbDeviceHS;
static uint8_t endpoint_rx[USB_VISION_ENDPOINT_RX];
static uint8_t endpoint_tx[USB_VISION_ENDPOINT_TX];
static UsbVisionByte_s rx_ring[USB_VISION_RX_CAP];
static uint8_t line_coding[7] = {0x00U, 0xC2U, 0x01U, 0x00U, 0U, 0U, 8U};
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static volatile bool active;
static UsbVisionPortStats_s stats;

static uint32_t Lock(void)
{
    uint32_t previous = __get_PRIMASK();
    __disable_irq();
    return previous;
}

static bool Configured(void)
{
    return active && hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED &&
           hUsbDeviceHS.pClassData != NULL;
}

static int8_t Init(void)
{
    ++stats.sessions;
    stats.dtr = false;
    stats.rts = false;
    rx_head = 0U;
    rx_tail = 0U;
    active = true;
    USBD_CDC_SetTxBuffer(&hUsbDeviceHS, endpoint_tx, 0U);
    USBD_CDC_SetRxBuffer(&hUsbDeviceHS, endpoint_rx);
    return USBD_OK;
}

static int8_t DeInit(void)
{
    active = false;
    rx_head = 0U;
    rx_tail = 0U;
    stats.dtr = false;
    stats.rts = false;
    return USBD_OK;
}

static int8_t Control(uint8_t command, uint8_t *bytes, uint16_t length)
{
    if (command == CDC_SET_LINE_CODING && length == sizeof(line_coding))
    {
        memcpy(line_coding, bytes, sizeof(line_coding));
    }
    else if (command == CDC_GET_LINE_CODING && length == sizeof(line_coding))
    {
        memcpy(bytes, line_coding, sizeof(line_coding));
    }
    else if (command == CDC_SET_CONTROL_LINE_STATE)
    {
        const USBD_SetupReqTypedef *request = (const USBD_SetupReqTypedef *)(const void *)bytes;
        stats.dtr = (request->wValue & 1U) != 0U;
        stats.rts = (request->wValue & 2U) != 0U;
    }
    return USBD_OK;
}

static int8_t Receive(uint8_t *bytes, uint32_t *length)
{
    const uint32_t now_ms = HAL_GetTick();
    const uint32_t count = *length;
    stats.rx_bytes += count;
    for (uint32_t i = 0U; i < count; ++i)
    {
        uint16_t next = (uint16_t)((rx_head + 1U) % USB_VISION_RX_CAP);
        if (next == rx_tail)
        {
            stats.rx_dropped += (count - i);
            ++stats.rx_overflows;
            break;
        }
        rx_ring[rx_head] = (UsbVisionByte_s){.byte = bytes[i], .received_ms = now_ms};
        rx_head = next;
    }
    USBD_CDC_SetRxBuffer(&hUsbDeviceHS, endpoint_rx);
    if (USBD_CDC_ReceivePacket(&hUsbDeviceHS) != USBD_OK)
    {
        ++stats.io_errors;
    }
    return USBD_OK;
}

static int8_t TransmitComplete(uint8_t *bytes, uint32_t *length, uint8_t endpoint)
{
    (void)bytes;
    (void)endpoint;
    stats.tx_completed_bytes += *length;
    return USBD_OK;
}

void UsbVisionPortInit(void)
{
    USBD_Interface_fops_HS = (USBD_CDC_ItfTypeDef){Init, DeInit, Control, Receive, TransmitComplete};
}

bool UsbVisionPortPop(UsbVisionByte_s *out)
{
    if (out == NULL)
    {
        return false;
    }
    uint32_t previous = Lock();
    bool got = false;
    if (rx_tail != rx_head)
    {
        *out = rx_ring[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1U) % USB_VISION_RX_CAP);
        got = true;
    }
    __set_PRIMASK(previous);
    return got;
}

bool UsbVisionPortSend(const uint8_t *bytes, uint16_t len)
{
    if (bytes == NULL || len == 0U || len > sizeof(endpoint_tx))
    {
        return false;
    }
    uint32_t previous = Lock();
    bool accepted = false;
    if (Configured())
    {
        USBD_CDC_HandleTypeDef *cdc = hUsbDeviceHS.pClassData;
        if (cdc->TxState == 0U)
        {
            memcpy(endpoint_tx, bytes, len);
            USBD_CDC_SetTxBuffer(&hUsbDeviceHS, endpoint_tx, (uint32_t)len);
            accepted = (USBD_CDC_TransmitPacket(&hUsbDeviceHS) == USBD_OK);
            if (accepted)
            {
                stats.tx_bytes += (uint32_t)len;
            }
            else
            {
                ++stats.io_errors;
            }
        }
        else
        {
            ++stats.tx_busy;
        }
    }
    __set_PRIMASK(previous);
    return accepted;
}

void UsbVisionPortGetStats(UsbVisionPortStats_s *out)
{
    if (out == NULL)
    {
        return;
    }
    uint32_t previous = Lock();
    *out = stats;
    out->configured = Configured();
    out->rx_pending = (uint16_t)((rx_head + USB_VISION_RX_CAP - rx_tail) % USB_VISION_RX_CAP);
    __set_PRIMASK(previous);
}
