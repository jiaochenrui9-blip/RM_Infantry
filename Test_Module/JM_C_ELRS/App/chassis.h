#ifndef CHASSIS_H
#define CHASSIS_H

#include "jm.h"

/* 底盘控制更新周期（ms）：4 个 JM 轮流每次发 2 帧，每台电机 2 ms 更新一次电流与反馈 */
#define CHASSIS_UPDATE_PERIOD_MS    2U

/* 底盘工作模式 */
typedef enum
{
    CHASSIS_MODE_RELAX = 0,     /* 无力关桥：上电默认、遥控离线/锁定、电机离线或故障 */
    CHASSIS_MODE_NORMAL         /* 基础全向运动：按 vx / vy / wz 速度指令闭环运行 */
} ChassisMode_e;

/* 底盘运动控制指令（车体坐标系：x 向前为正，y 向左为正，wz 俯视逆时针为正） */
typedef struct
{
    ChassisMode_e mode;
    float vx_mps;               /* 前后线速度（m/s），向前为正 */
    float vy_mps;               /* 左右线速度（m/s），向左为正 */
    float wz_dps;               /* 旋转角速度（deg/s），俯视逆时针为正 */
} ChassisCmd_t;

/* 将 4 个全向轮 JM 电机注册到 manager，必须在 JM_Manager_Start() 之前调用 */
HAL_StatusTypeDef Chassis_Init(JM_Manager_t *manager);
/* 设置最新的底盘目标指令，非法模式自动回退为 RELAX */
void Chassis_SetCmd(const ChassisCmd_t *cmd);
/* 每 CHASSIS_UPDATE_PERIOD_MS 调用一次：模式与故障检查 -> 速度斜坡 -> 逆运动学 -> 速度环 PID */
void Chassis_Update(uint32_t now_tick);

#endif /* CHASSIS_H */
