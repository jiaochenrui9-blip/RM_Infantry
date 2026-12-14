#include "elrs_dma.h"

#include "elrs_crsf.h"

/* DMA 循环接收缓冲区大小（一帧 CRSF 频道帧 26 字节，256 字节可容纳约 9 帧） */
#define ELRS_DMA_BUFFER_LEN 256U

static UART_HandleTypeDef *elrs_uart;
static uint8_t elrs_rx_buffer[ELRS_DMA_BUFFER_LEN];
static uint16_t elrs_last_position;
static volatile uint16_t elrs_pending_position;
static volatile uint8_t elrs_data_pending;
static volatile uint8_t elrs_restart_pending;

/* 开启 HAL 的 ReceiveToIdle 循环 DMA 接收，关闭半传输中断以减少打断次数 */
static HAL_StatusTypeDef ELRS_DMA_StartReceive(void)
{
    HAL_StatusTypeDef status;

    status = HAL_UARTEx_ReceiveToIdle_DMA(elrs_uart,
                                          elrs_rx_buffer,
                                          ELRS_DMA_BUFFER_LEN);
    if (status == HAL_OK)
    {
        __HAL_DMA_DISABLE_IT(elrs_uart->hdmarx, DMA_IT_HT);
    }

    return status;
}

/* 按环形缓冲区的上次位置到本次位置，逐字节送入 CRSF 解析器 */
static void ELRS_DMA_ProcessNewBytes(uint16_t position)
{
    if (position > elrs_last_position)
    {
        for (uint16_t i = elrs_last_position; i < position; i++)
        {
            ELRS_CRSF_UART_RxCallback(elrs_rx_buffer[i]);
        }
    }
    else if (position < elrs_last_position)
    {
        /* DMA 写指针绕回缓冲区头部，分两段读取 */
        for (uint16_t i = elrs_last_position; i < ELRS_DMA_BUFFER_LEN; i++)
        {
            ELRS_CRSF_UART_RxCallback(elrs_rx_buffer[i]);
        }

        for (uint16_t i = 0U; i < position; i++)
        {
            ELRS_CRSF_UART_RxCallback(elrs_rx_buffer[i]);
        }
    }

    elrs_last_position = (position == ELRS_DMA_BUFFER_LEN) ? 0U : position;
}

/* 绑定串口并启动 ELRS DMA 接收 */
HAL_StatusTypeDef ELRS_DMA_Start(UART_HandleTypeDef *huart)
{
    if (huart == NULL)
    {
        return HAL_ERROR;
    }

    elrs_uart = huart;
    elrs_last_position = 0U;
    elrs_pending_position = 0U;
    elrs_data_pending = 0U;
    elrs_restart_pending = 0U;

    return ELRS_DMA_StartReceive();
}

/* 中断回调里只记录最新接收长度，不做耗时解析 */
void ELRS_DMA_UpdateSize(UART_HandleTypeDef *huart, uint16_t size)
{
    HAL_UART_RxEventTypeTypeDef event_type;

    if ((huart != elrs_uart) || (size == 0U) || (size > ELRS_DMA_BUFFER_LEN))
    {
        return;
    }

    event_type = HAL_UARTEx_GetRxEventType(huart);
    if ((event_type != HAL_UART_RXEVENT_IDLE) && (event_type != HAL_UART_RXEVENT_TC))
    {
        return;
    }

    elrs_pending_position = size;
    elrs_data_pending = 1U;
}

/* 主循环中处理出错重启与新增字节解析 */
void ELRS_DMA_Process(void)
{
    uint16_t position;
    uint32_t primask;

    if (elrs_uart == NULL)
    {
        return;
    }

    /* 若串口出现 FE/NE/PE/ORE 错误，HAL 会停掉 DMA，此处负责自动恢复 */
    if (elrs_restart_pending != 0U)
    {
        (void)HAL_UART_AbortReceive(elrs_uart);
        ELRS_CRSF_Init();
        elrs_last_position = 0U;
        elrs_pending_position = 0U;
        elrs_data_pending = 0U;
        if (ELRS_DMA_StartReceive() == HAL_OK)
        {
            elrs_restart_pending = 0U;
        }
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    if (elrs_data_pending == 0U)
    {
        if (primask == 0U)
        {
            __enable_irq();
        }
        return;
    }
    position = elrs_pending_position;
    elrs_data_pending = 0U;
    if (primask == 0U)
    {
        __enable_irq();
    }

    ELRS_DMA_ProcessNewBytes(position);
}

/* 串口异常回调中置位重启标志 */
void ELRS_DMA_HandleError(UART_HandleTypeDef *huart)
{
    if (huart == elrs_uart)
    {
        elrs_restart_pending = 1U;
    }
}
