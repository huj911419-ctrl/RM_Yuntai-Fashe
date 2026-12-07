#ifndef TEST_BT_CONSOLE_USART_H
#define TEST_BT_CONSOLE_USART_H

#include <stdint.h>

typedef enum
{
    HAL_OK = 0,
    HAL_ERROR = 1,
    HAL_BUSY = 2
} HAL_StatusTypeDef;

typedef enum
{
    HAL_UART_STATE_RESET = 0x00U,
    HAL_UART_STATE_READY = 0x20U,
    HAL_UART_STATE_BUSY_TX = 0x21U
} HAL_UART_StateTypeDef;

typedef struct
{
    uint32_t BaudRate;
} UART_InitTypeDef;

typedef struct
{
    UART_InitTypeDef Init;
    HAL_UART_StateTypeDef gState;
} UART_HandleTypeDef;

typedef struct
{
    uint32_t Pin;
    uint32_t Mode;
    uint32_t Pull;
    uint32_t Speed;
    uint32_t Alternate;
} GPIO_InitTypeDef;

typedef struct
{
    int dummy;
} GPIO_TypeDef;

extern GPIO_TypeDef mock_gpioe;
#define GPIOE (&mock_gpioe)
#define GPIO_PIN_7 0x0080U
#define GPIO_MODE_AF_PP 0x02U
#define GPIO_PULLUP 0x01U
#define GPIO_SPEED_FREQ_VERY_HIGH 0x03U
#define GPIO_AF7_UART7 0x07U

extern UART_HandleTypeDef huart7;

uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t previous);
uint32_t HAL_GetTick(void);

HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UARTEx_DisableFifoMode(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size);
void HAL_GPIO_Init(GPIO_TypeDef *GPIOx, const GPIO_InitTypeDef *GPIO_Init);

#endif
