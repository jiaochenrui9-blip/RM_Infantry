#ifndef __MAIN_H
#define __MAIN_H

/*
 * 在电脑上编 Gimbal_test_JM 用的假 HAL：只有固件代码用到的类型、宏和函数，外设的行为在 fake.c 里。
 * 保护宏和真的 main.h 同名：工程 Core/Inc 里的 can.h、usart.h、tim.h、spi.h 照常用，它们再 include 真的 main.h 时就跳过了。
 */

#include <stddef.h>
#include <stdint.h>

typedef enum
{
    HAL_OK = 0,
    HAL_ERROR,
    HAL_BUSY,
    HAL_TIMEOUT
} HAL_StatusTypeDef;

uint32_t HAL_GetTick(void);
void Error_Handler(void);

/* 电脑上没有中断 */
static inline uint32_t __get_PRIMASK(void) { return 0U; }
static inline void __set_PRIMASK(uint32_t primask) { (void)primask; }
static inline void __disable_irq(void) {}
static inline void __enable_irq(void) {}

/* 只有 USB 的中断会被单独开关，fake.c 记着它关没关 */
#define OTG_FS_IRQn     67
void HAL_NVIC_DisableIRQ(int irq);
void HAL_NVIC_EnableIRQ(int irq);

/* ---- CAN ---- */

typedef struct
{
    uint32_t unused;
} CAN_TypeDef;

typedef struct
{
    CAN_TypeDef *Instance;
} CAN_HandleTypeDef;

typedef struct
{
    uint32_t StdId;
    uint32_t ExtId;
    uint32_t IDE;
    uint32_t RTR;
    uint32_t DLC;
} CAN_RxHeaderTypeDef;

extern CAN_TypeDef fake_can1;
extern CAN_TypeDef fake_can2;
#define CAN1            (&fake_can1)
#define CAN2            (&fake_can2)
#define CAN_ID_STD      0U
#define CAN_RTR_DATA    0U

/* ---- 串口和 DMA ---- */

typedef struct
{
    uint32_t NDTR;                  /* 这一圈还剩几个字节没写 */
} DMA_HandleTypeDef;

typedef struct
{
    uint32_t DR;
    uint32_t CR3;
} USART_TypeDef;

typedef struct
{
    USART_TypeDef *Instance;
    DMA_HandleTypeDef *hdmarx;
    uint32_t gState;
} UART_HandleTypeDef;

#define HAL_UART_STATE_READY            0x20U
#define HAL_UART_STATE_BUSY_TX          0x21U
#define USART_CR3_DMAR                  0x40U
#define SET_BIT(REG, BIT)               ((REG) |= (BIT))
#define __HAL_DMA_GET_COUNTER(hdma)     ((hdma)->NDTR)
#define __HAL_UART_CLEAR_OREFLAG(huart) ((void)(huart))

HAL_StatusTypeDef HAL_DMA_Start(DMA_HandleTypeDef *hdma, uint32_t src, uint32_t dst, uint32_t len);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart, const uint8_t *data, uint16_t len);

/* ---- 定时器、SPI、GPIO ---- */

typedef struct
{
    uint32_t counter;
} TIM_HandleTypeDef;

typedef struct
{
    uint32_t unused;
} SPI_HandleTypeDef;

#define __HAL_TIM_GET_COUNTER(htim)     ((htim)->counter)
HAL_StatusTypeDef HAL_TIM_Base_Start(TIM_HandleTypeDef *htim);

#define BMI088_GYRO_DRDY_Pin            0x0020U

#endif /* __MAIN_H */
