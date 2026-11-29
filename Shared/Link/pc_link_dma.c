#include "pc_link_dma.h"

#include <string.h>

#include "pc_link.h"

/* 921600 bps 约 92 B/ms，主循环每 1 ms 处理一次，256 B 够 */
#define PC_LINK_DMA_RX_LEN  256U
/* 一次发送最长多少：主循环一个周期回的帧拼在一起（状态 29 B + 心跳 15 B + 应答 13 B = 57 B） */
#define PC_LINK_DMA_TX_LEN  64U

static UART_HandleTypeDef *pc_link_uart;
static uint8_t pc_link_rx_buffer[PC_LINK_DMA_RX_LEN];
static uint16_t pc_link_last_position;      /* 上次处理到的位置 */
static uint8_t pc_link_tx_buffer[PC_LINK_DMA_TX_LEN];

HAL_StatusTypeDef PcLink_DMA_Start(UART_HandleTypeDef *huart)
{
    HAL_StatusTypeDef status;

    if (huart == NULL)
    {
        return HAL_ERROR;
    }

    /* 只开 DMA，不用 HAL_UART_Receive_DMA：它会打开 DMA 的半满、全满中断和串口的错误中断 EIE，
       有 EIE 时串口一出错（噪声、帧错误、溢出）HAL 就在中断里停掉接收。这里一个中断都不开，
       串口出错时 DMA 照样往下收，坏字节由 PcLink_RxByte 的 CRC 丢掉，接收不会停，也就不用重开 */
    status = HAL_DMA_Start(huart->hdmarx, (uint32_t)&huart->Instance->DR,
                           (uint32_t)pc_link_rx_buffer, PC_LINK_DMA_RX_LEN);
    if (status != HAL_OK)
    {
        return status;
    }

    /* 和 HAL_UART_Receive_DMA 一样，开 DMA 请求之前读一次 SR、DR：ESP32 可能早就在发了，
       DR 里留着旧字节、ORE 也置着，先清掉 */
    __HAL_UART_CLEAR_OREFLAG(huart);
    /* 串口每收到一个字节（RXNE）就请求 DMA 把它从 DR 搬进缓冲 */
    SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);

    pc_link_uart = huart;
    return HAL_OK;
}

void PcLink_DMA_Process(void)
{
    uint16_t position;

    if (pc_link_uart == NULL)
    {
        return;
    }

    /* NDTR：这一圈还剩几个字节没写，从 256 往下数，写满一圈自动装回 256。256 减它就是 DMA 下一个要写的位置 */
    position = (uint16_t)(PC_LINK_DMA_RX_LEN - __HAL_DMA_GET_COUNTER(pc_link_uart->hdmarx));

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
