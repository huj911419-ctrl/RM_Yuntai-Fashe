/** @file uart7_vision_port.h
 *  @brief Interrupt-driven UART7 (PE7=RX, PE8=TX) binary transport for MiniPC auto-aim. */
#ifndef UART7_VISION_PORT_H
#define UART7_VISION_PORT_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint8_t byte;
    uint32_t received_ms;
} Uart7VisionByte_s;

typedef struct
{
    uint32_t baudrate;
    uint32_t rx_bytes;
    uint32_t rx_dropped;
    uint32_t rx_overflows;
    uint32_t tx_bytes;
    uint32_t tx_completed_bytes;
    uint32_t tx_busy;
    uint32_t io_errors;
    uint32_t rx_rearms;
    uint16_t rx_pending;
    bool started;
} Uart7VisionPortStats_s;

/** Configure UART7 baudrate (keeping 8N1/TX_RX/NONE from MX_UART7_Init) and start RX IT. */
void Uart7VisionPortInit(uint32_t baudrate);
bool Uart7VisionPortPop(Uart7VisionByte_s *out);
bool Uart7VisionPortSend(const uint8_t *bytes, uint16_t len);
void Uart7VisionPortGetStats(Uart7VisionPortStats_s *out);

/** HAL UART callback dispatchers for &huart7. Return true when owned/handled. */
bool Uart7VisionPortOnRxCplt(void);
bool Uart7VisionPortOnTxCplt(void);
bool Uart7VisionPortOnError(void);

#endif
