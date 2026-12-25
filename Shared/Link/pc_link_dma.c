#include "pc_link_dma.h"

#include <string.h>

#include "pc_link.h"

/* 921600 bps 约 92 B/ms，主循环每 1 ms 处理一次，256 B 够 */
#define PC_LINK_DMA_RX_LEN  256U
/* 发送缓冲一块多大。调参时一帧波形 177 B，发它要 1.9 ms，这期间攒下的回帧（状态、心跳、应答最多 57 B，
   参数值一个 16 B）等它发完一起发；512 B 放得下一帧波形加二十来个参数值 */
#define PC_LINK_DMA_TX_LEN  512U

static UART_HandleTypeDef *pc_link_uart;
static PcLink_Parser_t pc_link_rx_parser;
static uint8_t pc_link_rx_buffer[PC_LINK_DMA_RX_LEN];
static uint16_t pc_link_last_position;      /* 上次处理到的位置 */
/* 两块轮流：一块 DMA 正在发，不能碰；要发的先攒进另一块，前一块发完再换过来 */
static uint8_t pc_link_tx_buffer[2][PC_LINK_DMA_TX_LEN];
static uint8_t pc_link_tx_fill;             /* 正在攒的是哪一块 */
static uint16_t pc_link_tx_len;             /* 攒了几个字节 */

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

/* 串口空着、又攒了东西就发出去，换另一块接着攒。
   HAL 在串口的发送完成中断里把 gState 放回 READY，那时 DMA 已经不读前一块了 */
static void PcLink_DMA_Flush(void)
{
    if ((pc_link_tx_len == 0U) || (pc_link_uart->gState != HAL_UART_STATE_READY))
    {
        return;
    }
    if (HAL_UART_Transmit_DMA(pc_link_uart, pc_link_tx_buffer[pc_link_tx_fill], pc_link_tx_len) == HAL_OK)
    {
        pc_link_tx_fill ^= 1U;
        pc_link_tx_len = 0U;
    }
}

void PcLink_DMA_Process(void)
{
    uint16_t position;

    if (pc_link_uart == NULL)
    {
        return;
    }

    PcLink_DMA_Flush();

    /* NDTR：这一圈还剩几个字节没写，从 256 往下数，写满一圈自动装回 256。256 减它就是 DMA 下一个要写的位置 */
    position = (uint16_t)(PC_LINK_DMA_RX_LEN - __HAL_DMA_GET_COUNTER(pc_link_uart->hdmarx));

    /* 从上次处理到的位置读到 DMA 写到的位置；DMA 转回了开头就分两段读 */
    if (position > pc_link_last_position)
    {
        for (uint16_t i = pc_link_last_position; i < position; i++)
        {
            PcLink_RxByte(&pc_link_rx_parser, pc_link_rx_buffer[i]);
        }
    }
    else if (position < pc_link_last_position)
    {
        for (uint16_t i = pc_link_last_position; i < PC_LINK_DMA_RX_LEN; i++)
        {
            PcLink_RxByte(&pc_link_rx_parser, pc_link_rx_buffer[i]);
        }
        for (uint16_t i = 0U; i < position; i++)
        {
            PcLink_RxByte(&pc_link_rx_parser, pc_link_rx_buffer[i]);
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
    if (len > (PC_LINK_DMA_TX_LEN - pc_link_tx_len))
    {
        return HAL_BUSY;    /* 整段丢掉，不能只放进去半帧 */
    }
    memcpy(&pc_link_tx_buffer[pc_link_tx_fill][pc_link_tx_len], data, len);
    pc_link_tx_len = (uint16_t)(pc_link_tx_len + len);
    PcLink_DMA_Flush();
    return HAL_OK;
}
