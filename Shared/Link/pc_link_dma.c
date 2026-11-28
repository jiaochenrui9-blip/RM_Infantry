#include "pc_link_dma.h"

#include <string.h>

#include "pc_link.h"

/* 921600 bps 约 92 B/ms，主循环每 1 ms 处理一次，256 B 够 */
#define PC_LINK_DMA_RX_LEN  256U
/* 一次发送最长多少：主循环一个周期回的帧拼在一起（状态 29 B + 心跳 15 B + 应答 13 B = 57 B） */
#define PC_LINK_DMA_TX_LEN  64U

static UART_HandleTypeDef *pc_link_uart;
static uint8_t pc_link_rx_buffer[PC_LINK_DMA_RX_LEN];
static uint16_t pc_link_last_position;              /* 主循环上次处理到的位置 */
static volatile uint16_t pc_link_dma_position;      /* 中断里记的：DMA 写到的位置 */
static volatile uint8_t pc_link_restart_pending;    /* 接收没在跑、要（重新）开：Start 置、串口出错时中断里置 */
static uint8_t pc_link_tx_buffer[PC_LINK_DMA_TX_LEN];

static HAL_StatusTypeDef PcLink_DMA_StartReceive(void)
{
    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(pc_link_uart, pc_link_rx_buffer, PC_LINK_DMA_RX_LEN);

    if (status == HAL_OK)
    {
        /* 半满中断不要：只在空闲（一段数据收完）和全满（转了一圈）时更新位置 */
        __HAL_DMA_DISABLE_IT(pc_link_uart->hdmarx, DMA_IT_HT);
    }
    return status;
}

HAL_StatusTypeDef PcLink_DMA_Start(UART_HandleTypeDef *huart)
{
    if (huart == NULL)
    {
        return HAL_ERROR;
    }
    pc_link_uart = huart;
    /* 真正开始接收放到主循环第一次 PcLink_DMA_Process，和出错重开走同一段：开的那一下正好碰上串口错误
       （ESP32 正在发）时 HAL 会停掉接收、返回错误，那一段下个周期会再开，所以这里不会失败 */
    pc_link_restart_pending = 1U;
    return HAL_OK;
}

void PcLink_DMA_UpdateSize(UART_HandleTypeDef *huart, uint16_t size)
{
    if ((huart != pc_link_uart) || (size > PC_LINK_DMA_RX_LEN))
    {
        return;
    }
    /* 全满时 size 是 256，就是转回了 0 号位置 */
    pc_link_dma_position = (size == PC_LINK_DMA_RX_LEN) ? 0U : size;
}

void PcLink_DMA_HandleError(UART_HandleTypeDef *huart)
{
    if (huart == pc_link_uart)
    {
        pc_link_restart_pending = 1U;
    }
}

void PcLink_DMA_Process(void)
{
    uint16_t position;

    if (pc_link_uart == NULL)
    {
        return;
    }

    if (pc_link_restart_pending != 0U)
    {
        /* 先清标志再开：开了以后马上又出错的话，中断里置的 1 不会被这里覆盖掉。
           Abort 在还没开过接收时什么都不做；发送 DMA 出错时 HAL 只改了接收状态、没停接收 DMA，要靠它停 */
        pc_link_restart_pending = 0U;
        (void)HAL_UART_AbortReceive(pc_link_uart);
        pc_link_last_position = 0U;
        pc_link_dma_position = 0U;
        if (PcLink_DMA_StartReceive() != HAL_OK)
        {
            pc_link_restart_pending = 1U;
        }
        return;
    }

    /* 16 位变量读一次就是完整的值，只有这一个量从中断来，不用关中断 */
    position = pc_link_dma_position;

    /* 从上次处理到的位置读到 DMA 写到的位置；DMA 转回了开头就分两段读 */
    if (position > pc_link_last_position)
    {
        for (uint16_t i = pc_link_last_position; i < position; i++)
        {
            PcLink_RxByte(pc_link_rx_buffer[i]);
        }
    }
    else if (position < pc_link_last_position)
    {
        for (uint16_t i = pc_link_last_position; i < PC_LINK_DMA_RX_LEN; i++)
        {
            PcLink_RxByte(pc_link_rx_buffer[i]);
        }
        for (uint16_t i = 0U; i < position; i++)
        {
            PcLink_RxByte(pc_link_rx_buffer[i]);
        }
    }
    pc_link_last_position = position;
}

HAL_StatusTypeDef PcLink_DMA_Send(const uint8_t *data, uint16_t len)
{
    if ((pc_link_uart == NULL) || (len == 0U) || (len > PC_LINK_DMA_TX_LEN))
    {
        return HAL_ERROR;
    }
    /* 上一次的 DMA 发送没完，它还在读 tx_buffer，不能改 */
    if (pc_link_uart->gState != HAL_UART_STATE_READY)
    {
        return HAL_BUSY;
    }
    memcpy(pc_link_tx_buffer, data, len);
    return HAL_UART_Transmit_DMA(pc_link_uart, pc_link_tx_buffer, len);
}
