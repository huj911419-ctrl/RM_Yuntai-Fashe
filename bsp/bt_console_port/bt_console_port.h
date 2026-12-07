#ifndef BT_CONSOLE_PORT_H
#define BT_CONSOLE_PORT_H

#include <stdbool.h>
#include <stdint.h>
#include "text_console.h"

typedef struct
{
    uint32_t baudrate;
    uint32_t rx_bytes;
    uint32_t rx_dropped;
    uint32_t rx_overflows;
    uint32_t tx_accepted_bytes;
    uint32_t tx_completed_bytes;
    uint32_t tx_busy;
    uint32_t uart_errors;
    uint32_t rx_rearms;
    uint16_t rx_pending;
    bool started;
} BtConsoleStats_s;

/** Initialize UART7 Bluetooth serial console port (interrupt-driven RX/TX).
 * Reconfigures huart7 to the requested baudrate and sets PE7 internal pull-up. */
TextConsolePort_s BtConsolePortInit(uint32_t baudrate);

/** Read snapshot of UART7 Bluetooth console statistics. */
void BtConsolePortGetStats(BtConsoleStats_s *stats);

/** Interrupt hook helpers dispatched by the shared HAL UART callback owners
 * when huart == &huart7. Return true when handled by bt_console_port. */
bool BtConsolePortOnRxCplt(void);
bool BtConsolePortOnTxCplt(void);
bool BtConsolePortOnError(void);

#endif
