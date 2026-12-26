#ifndef INA228_H
#define INA228_H

#include "main.h"

/* 配置成连续转换，每个窗口转完从 ALERT 脚（开漏，低有效）报一次。写完转换重新开始 */
HAL_StatusTypeDef INA228_Init(I2C_HandleTypeDef *hi2c);
/* 读刚转完的那个窗口的平均值。电压是 VIN 对地；电流正方向 VIN → VOUT。失败时两个输出不改 */
HAL_StatusTypeDef INA228_Read(I2C_HandleTypeDef *hi2c, float *voltage_v, float *current_a);

#endif
