#ifndef INS_H
#define INS_H

#include <stdint.h>
#include "main.h"

/*
 * 惯导模块：BMI088 采样 → 上电静止时标出陀螺零偏 → 底盘自转角速度。
 * 板子不恒温，零偏会随温度慢慢变。
 */
typedef struct
{
    uint8_t valid;              /* 1：初始化成功、标定完、最近 10 ms 内有新样本 */
    float yaw_rate_dps;         /* 绕底盘 z 轴的角速度，俯视逆时针为正 */
} InsFeedback_t;

/* 初始化 BMI088（阻塞约 85 ms）。返回 BMI088_Status_t，0 为成功；失败时 valid 一直为 0，底盘照常用。 */
uint8_t INS_Init(SPI_HandleTypeDef *hspi);
/* 每 1 ms 调一次：处理上个周期 DMA 读回的样本，再启动下一次采样；超过 10 ms 没有新样本 valid 变 0。
   上电后连续 5000 个静止样本（约 5 s）的平均角速度当零偏，期间动了就从头来，没有超时：一直在动 valid 就一直是 0。 */
void INS_Update(uint32_t now_tick);
void INS_GetFeedback(InsFeedback_t *feedback);

#endif /* INS_H */
