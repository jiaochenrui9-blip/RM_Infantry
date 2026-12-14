#ifndef SIM_HAL_H
#define SIM_HAL_H

#include <stdint.h>
#include "main.h"

/* 仿真中的单台虚拟 JM 电机状态（下标 0~3 对应节点号 1~4） */
typedef struct
{
    uint8_t node_id;                /* 节点号 1~4 */
    uint8_t online;                 /* 1：正常应答；0：模拟总线断线不回帧 */
    uint8_t bridge_enabled;         /* 1：开桥出力；0：已关桥 */
    float iq_cmd_a;                 /* 电机当前保持的电流指令（A） */
    float max_abs_iq_seen_a;        /* 历史收到的最大电流绝对值（A） */
    float velocity_rad_s;           /* 真实物理输出轴角速度（rad/s） */
    float position_rad;             /* 真实物理输出轴角度（rad） */
    uint16_t fault;                 /* 故障位（0x380 Byte1~2） */
    uint8_t warning;                /* 警告位（0x380 Byte7 bit0~4） */
    uint32_t iq_frame_count;        /* 累计收到 Iq 指令帧数 */
    uint32_t disable_frame_count;   /* 累计收到 DISABLE 帧数 */
    uint32_t status_req_count;      /* 累计收到 GET_STATUS 帧数 */
    uint32_t feedback_req_count;    /* 累计收到 GET_FEEDBACK 帧数 */
} SimJmMotor_t;

/* 重置整个仿真环境（时钟、UART DMA、CAN 过滤器、4 台虚拟 JM 电机） */
void Sim_Reset(void);
/* 设置或推进系统 tick（ms） */
void Sim_SetTick(uint32_t tick_ms);
void Sim_AdvanceMs(uint32_t dt_ms);

/* 模拟 USART1 循环 DMA 接收字节流并触发 IDLE/TC 中断回调 */
void Sim_UART_InjectBytes(const uint8_t *data, uint16_t len);
/* 模拟 USART1 发生通信错误（触发 ErrorCallback） */
void Sim_UART_TriggerError(void);

/* 推进 4 台虚拟 JM 电机物理模型（单位：秒） */
void Sim_PhysicsStep(float dt_s);
/* 通过 4 个轮子物理转速反算全向轮底盘车体实际速度（x 前、y 左、wz 逆时针） */
void Sim_ComputeBodyVelocity(float *vx_mps, float *vy_mps, float *wz_dps);

/* 获取指定节点号（1~4）的虚拟 JM 电机指针 */
SimJmMotor_t *Sim_GetMotor(uint8_t node_id);
/* 查询 CAN1 过滤器配置记录 */
uint32_t Sim_GetCan1FilterBank(void);
uint16_t Sim_GetCan1FilterId(void);
uint16_t Sim_GetCan1FilterMask(void);
uint8_t Sim_IsCan1Started(void);
uint32_t Sim_GetErrorHandlerCount(void);
uint32_t Sim_GetUartRestartCount(void);

#endif /* SIM_HAL_H */
