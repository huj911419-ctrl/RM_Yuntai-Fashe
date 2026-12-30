/** @file usb_vision_port.h
 *  @brief Exclusive STM32H7 HS USB CDC binary transport for MiniPC auto-aim. */
#ifndef USB_VISION_PORT_H
#define USB_VISION_PORT_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint8_t byte;
    uint32_t received_ms;
} UsbVisionByte_s;

typedef struct
{
    uint32_t sessions;
    uint32_t rx_bytes;
    uint32_t rx_dropped;
    uint32_t rx_overflows;
    uint32_t tx_bytes;
    uint32_t tx_completed_bytes;
    uint32_t tx_busy;
    uint32_t io_errors;
    uint16_t rx_pending;
    bool configured;
    bool dtr;
    bool rts;
} UsbVisionPortStats_s;

/** Install once BEFORE MX_USB_DEVICE_Init / scheduler. Exclusive CDC owner. */
void UsbVisionPortInit(void);
bool UsbVisionPortPop(UsbVisionByte_s *out);
bool UsbVisionPortSend(const uint8_t *bytes, uint16_t len);
void UsbVisionPortGetStats(UsbVisionPortStats_s *out);

#endif
