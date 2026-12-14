#ifndef ELRS_DMA_H
#define ELRS_DMA_H

#include "stm32f4xx_hal.h"

/* 启动指定串口的循环 DMA + 空闲中断接收 */
HAL_StatusTypeDef ELRS_DMA_Start(UART_HandleTypeDef *huart);
/* 在 HAL_UARTEx_RxEventCallback 中调用，仅记录最新写入位置 */
void ELRS_DMA_UpdateSize(UART_HandleTypeDef *huart, uint16_t size);
/* 在主循环中周期调用，增量解析新字节并处理串口出错重启 */
void ELRS_DMA_Process(void);
/* 在 HAL_UART_ErrorCallback 中调用，标记待重启 */
void ELRS_DMA_HandleError(UART_HandleTypeDef *huart);

#endif /* ELRS_DMA_H */
