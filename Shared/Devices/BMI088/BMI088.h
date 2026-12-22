#ifndef BMI088_H
#define BMI088_H

#include "main.h"
#include "stm32f4xx_hal_spi.h"
#include <stdint.h>

/* RoboMaster 开发板 C 型的 BMI088 片选；GPIO 需由各工程的 CubeMX 配置。 */
#ifndef BMI088_ACC_CS_Pin
#define BMI088_ACC_CS_Pin GPIO_PIN_4
#define BMI088_ACC_CS_GPIO_Port GPIOA
#endif
#ifndef BMI088_GYRO_CS_Pin
#define BMI088_GYRO_CS_Pin GPIO_PIN_0
#define BMI088_GYRO_CS_GPIO_Port GPIOB
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define BMI088_ACC_RANGE_3G          0x00u
#define BMI088_ACC_RANGE_6G          0x01u
#define BMI088_ACC_RANGE_12G         0x02u
#define BMI088_ACC_RANGE_24G         0x03u

#define BMI088_GYRO_RANGE_2000DPS    0x00u
#define BMI088_GYRO_RANGE_1000DPS    0x01u
#define BMI088_GYRO_RANGE_500DPS     0x02u
#define BMI088_GYRO_RANGE_250DPS     0x03u
#define BMI088_GYRO_RANGE_125DPS     0x04u

#ifndef BMI088_ACC_RANGE_SETTING
#define BMI088_ACC_RANGE_SETTING     BMI088_ACC_RANGE_6G
#endif

#ifndef BMI088_GYRO_RANGE_SETTING
#define BMI088_GYRO_RANGE_SETTING    BMI088_GYRO_RANGE_2000DPS
#endif

/* BMI088_Init 的返回值。数值别改：Gimbal_test_RS05/tools/gimbal_watch.py 的 BMI088_NAMES 按数值翻译 ins_init_status */
typedef enum
{
    BMI088_OK = 0,
    BMI088_ERR_ACC_ID = 1,
    BMI088_ERR_GYRO_ID = 2,
    BMI088_ERR_SPI = 4,
    BMI088_ERR_CONFIG = 5,
    BMI088_ERR_NOT_INIT = 6      /* 驱动不返回它，ins 拿它当 ins_init_status 的初值（还没调 BMI088_Init） */
} BMI088_Status_t;

/* 一个样本，都在板子坐标系 */
typedef struct
{
    float acc_g[3];              /* 加速度，g */
    float gyro_dps[3];           /* 角速度，°/s，没减零偏 */
    float temp_c;                /* 芯片温度，℃。寄存器 1.28 s 才更新一次（手册 5.3.7），驱动隔 BMI088_TEMP_EVERY（BMI088.c）个样本
                                    才读一次，中间的样本给最近一次读到的；读到无效值时是 NAN */
} BMI088_Data_t;

/* 阻塞初始化（约 85 ms）：两颗都软复位、配置、回读校验，最后打开陀螺仪的新数据中断（INT3）。返回 BMI088_Status_t */
uint8_t BMI088_Init(SPI_HandleTypeDef *hspi);
/* 启动 DMA 读一个样本：加速度计 → 陀螺仪接着读（隔 BMI088_TEMP_EVERY 个样本再接一段温度），读完置 ready。
   不在空闲（没初始化、正在读、上一个样本还没取走）时返回 HAL_BUSY；DMA 启动失败返回 HAL 的错误码、驱动回到空闲，
   但 HAL 的 SPI 句柄可能卡在忙，之后都起不来（中断优先级的要求见 BMI088.c 的 BMI088_SPI_TxRxCpltCallback）。
   可以在陀螺仪 DRDY 中断里调，也可以在主循环里每周期调一次 */
HAL_StatusTypeDef BMI088_StartSample(void);
/* 有没有读完、还没取走的样本 */
uint8_t BMI088_IsSampleReady(void);
/* 有样本就换算进 out、返回 1，同时放开下一次采样；没有返回 0，out 不动 */
uint8_t BMI088_GetSample(BMI088_Data_t *out);
/* 在 HAL_SPI_TxRxCpltCallback / HAL_SPI_ErrorCallback 里转过来：DMA 一段读完靠它接着读下一段；
   出错时拉高片选、回到空闲，下一次 StartSample 重来 */
void BMI088_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi);
void BMI088_SPI_ErrorCallback(SPI_HandleTypeDef *hspi);

#ifdef __cplusplus
}
#endif

#endif
