#ifndef BMI088_ATTITUDE_H
#define BMI088_ATTITUDE_H

#include "BMI088.h"

/* 姿态解算的全部状态。调试时直接看 Attitude.c 里的 ATTITUDE_DATA */
typedef struct
{
    float q[4];         /* 机体系 → 世界系的单位四元数 (w, x, y, z)，世界系 z 朝上 */
    float pitch_deg;    /* ZYX 欧拉角的 pitch，绕机体 y 轴。x 前 y 左时正值是低头 */
    float yaw_deg;      /* ZYX 欧拉角的 yaw，俯视逆时针为正，-180~180 */
    float quiet_s;      /* 连续安静了多久（s），到 ATTITUDE_QUIET_TIME_S 就不再累加，够了才用加速度计修正 */
} Attitude_Data_t;

/* 用静止时的加速度（单位 g）初始化：roll、pitch 由重力方向算，yaw = 0。
   加速度的模离 1 g 太远时返回 0，姿态不变。 */
uint8_t Attitude_InitFromAcc(const float acc_g[3]);
/* 初始化之后每个样本调一次。imu 里的角速度要先扣掉零偏；dt_s 是离上一个样本的时间。 */
void Attitude_Update(const BMI088_Data_t *imu, float dt_s);
void Attitude_GetData(Attitude_Data_t *data);

#endif //BMI088_ATTITUDE_H
