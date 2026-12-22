#ifndef PC_LINK_DMA_H
#define PC_LINK_DMA_H

#include "main.h"

/*
 * pc_link 的串口部分：DMA 循环接收，DMA 发送。
 *   接收不用中断：DMA 一直往环形缓冲里写，主循环里 PcLink_DMA_Process 读 DMA 的 NDTR 寄存器算出它写到了哪，
 *   把上次以来新到的字节一个个交给 PcLink_RxByte。
 * .ioc 里要开：RX DMA（循环模式）、TX DMA（普通模式）、USART 中断（DMA 发完以后靠串口的发送完成中断把 HAL 的发送状态放回 READY）。
 */

/* 外设初始化以后调一次：开始接收。huart 为 NULL 返回 HAL_ERROR，接收 DMA 不空闲返回 HAL_BUSY */
HAL_StatusTypeDef PcLink_DMA_Start(UART_HandleTypeDef *huart);

/* 主循环每周期调：把新到的字节交给 PcLink_RxByte，再把攒着没发的发出去。两次之间新到的字节要少于缓冲长度 256 B
   （921600 bps 下约 2.8 ms），到了 256 B 就分不清 DMA 转了几圈，会丢数据 */
void PcLink_DMA_Process(void);

/* 发一段数据（会先拷一份）。串口空着马上发；上一段还没发完就先攒着，等它发完再发。
   攒满了（512 B）返回 HAL_BUSY，这一段整个丢掉 */
HAL_StatusTypeDef PcLink_DMA_Send(const uint8_t *data, uint16_t len);

#endif /* PC_LINK_DMA_H */
