#ifndef STM32F4XX_HAL_H
#define STM32F4XX_HAL_H

#include <stdint.h>
#include <stddef.h>

/* 主机测试用极简 HAL 类型与常量定义 */
typedef enum
{
    HAL_OK = 0x00U,
    HAL_ERROR = 0x01U,
    HAL_BUSY = 0x02U,
    HAL_TIMEOUT = 0x03U
} HAL_StatusTypeDef;

typedef enum
{
    HAL_UART_RXEVENT_TC = 0x00U,
    HAL_UART_RXEVENT_HT = 0x01U,
    HAL_UART_RXEVENT_IDLE = 0x02U
} HAL_UART_RxEventTypeTypeDef;

#define CAN1                 ((void *)0x40006400UL)
#define CAN2                 ((void *)0x40006800UL)
#define USART1               ((void *)0x40011000UL)

#define CAN_ID_STD           0x00000000U
#define CAN_ID_EXT           0x00000004U
#define CAN_RTR_DATA         0x00000000U
#define CAN_RTR_REMOTE       0x00000002U

#define DMA_IT_HT            0x01U

typedef struct
{
    void *Instance;
} CAN_HandleTypeDef;

typedef struct
{
    uint32_t StdId;
    uint32_t ExtId;
    uint32_t IDE;
    uint32_t RTR;
    uint32_t DLC;
} CAN_RxHeaderTypeDef;

typedef struct
{
    uint32_t dummy;
} DMA_HandleTypeDef;

typedef struct
{
    void *Instance;
    DMA_HandleTypeDef *hdmarx;
} UART_HandleTypeDef;

#define __HAL_DMA_DISABLE_IT(hdma, it)  do { (void)(hdma); (void)(it); } while (0)

/* 系统时钟与中断开关桩函数 */
uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __enable_irq(void);

/* UART DMA 接收桩函数 */
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart,
                                               uint8_t *pData,
                                               uint16_t Size);
HAL_UART_RxEventTypeTypeDef HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *huart);

/* HAL 回调声明（由 App/robot.c 实现） */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart);

#endif /* STM32F4XX_HAL_H */
