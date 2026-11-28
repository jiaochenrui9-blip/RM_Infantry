#ifndef PC_LINK_DMA_H
#define PC_LINK_DMA_H

#include "main.h"

/*
 * pc_link 的串口部分：DMA 循环接收 + 空闲中断，DMA 发送。
 *   中断里只记“DMA 写到了缓冲区的哪个位置”，主循环里 PcLink_DMA_Process 把新来的字节一个个交给 PcLink_RxByte。
 * .ioc 里要开：USART 中断、RX DMA（循环模式）、TX DMA（普通模式）。
 */

/* 外设初始化以后调一次：记下用哪个串口，接收在第一次 PcLink_DMA_Process 时开始。只有 huart 为 NULL 返回 HAL_ERROR */
HAL_StatusTypeDef PcLink_DMA_Start(UART_HandleTypeDef *huart);

/* 在 HAL_UARTEx_RxEventCallback 里调（中断）：记下 DMA 写到的位置 */
void PcLink_DMA_UpdateSize(UART_HandleTypeDef *huart, uint16_t size);

/* 在 HAL_UART_ErrorCallback 里调（中断）：串口出错时 HAL 已经停了接收，记一下，主循环里重开 */
void PcLink_DMA_HandleError(UART_HandleTypeDef *huart);

/* 主循环每周期调：接收没在跑（刚 Start、出过错、上次没开成）就开；有新字节就交给 PcLink_RxByte */
void PcLink_DMA_Process(void);

/* 发一段数据（会先拷一份）。上一次还没发完返回 HAL_BUSY，这一段丢掉 */
HAL_StatusTypeDef PcLink_DMA_Send(const uint8_t *data, uint16_t len);

#endif /* PC_LINK_DMA_H */
