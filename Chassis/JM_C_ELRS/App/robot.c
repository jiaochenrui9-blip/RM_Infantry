#include "robot.h"

#include "main.h"
#include "can.h"
#include "usart.h"

#include "can_bus.h"
#include "jm.h"
#include "elrs_crsf.h"
#include "elrs_dma.h"
#include "elrs_remote.h"
#include "chassis.h"

/* CAN1 电机管理器：挂载底盘 4 个 JM 电机（节点号 1~4） */
static JM_Manager_t robot_can1;
static uint32_t robot_last_tick;
static uint32_t robot_chassis_tick;

/* 系统应用层初始化 */
void Robot_Init(void)
{
    if (JM_Manager_Init(&robot_can1, &hcan1) != HAL_OK)
    {
        Error_Handler();
    }

    /* 必须在 CAN 启动之前完成所有 JM 电机注册 */
    if (Chassis_Init(&robot_can1) != HAL_OK)
    {
        Error_Handler();
    }

    /* 初始化 CRSF 解析器并开启 USART1 循环 DMA + 空闲中断接收 */
    ELRS_CRSF_Init();
    if (ELRS_DMA_Start(&huart1) != HAL_OK)
    {
        Error_Handler();
    }

    /* 配置 CAN1 过滤器组 3（接收 0x300~0x3FF）并启动 CAN1 接收中断 */
    if (JM_Manager_Start(&robot_can1) != HAL_OK)
    {
        Error_Handler();
    }

    robot_last_tick = HAL_GetTick();
    robot_chassis_tick = robot_last_tick;
}

/* 裸机主循环：不阻塞，ELRS 实时解析，底盘与 CAN 按 tick 固定周期调度 */
void Robot_Loop(void)
{
    uint32_t now;
    ChassisCmd_t cmd;

    /* 每圈优先处理 ELRS DMA 新增字节与串口错误重启，保证高包率下不溢出 */
    ELRS_DMA_Process();

    now = HAL_GetTick();
    if (now == robot_last_tick)
    {
        return;
    }
    robot_last_tick = now;

    /* 1. 每 1 ms 更新遥控指令（在线/使能/死区/线速度映射） */
    ELRS_Remote_Update(now, &cmd);
    Chassis_SetCmd(&cmd);

    /* 2. 每 CHASSIS_UPDATE_PERIOD_MS（2 ms）执行一次底盘斜坡、逆运动学与速度环 */
    if ((now - robot_chassis_tick) >= CHASSIS_UPDATE_PERIOD_MS)
    {
        robot_chassis_tick = now;
        Chassis_Update(now);
    }

    /* 3. 每 1 ms 轮流发送 2 台 JM 电机指令帧，4 台电机刚好 2 ms 完成一轮 */
    (void)JM_Manager_SendAll(&robot_can1);
}

/* CAN1 FIFO0 接收回调：读出一帧并交给 JM 驱动解析 0x300 反馈与 0x380 状态 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];

    if (CAN_Bus_ReadFifo0(hcan, &header, data) != HAL_OK)
    {
        return;
    }

    if (hcan == &hcan1)
    {
        JM_Manager_ProcessRxFrame(&robot_can1, &header, data);
    }
}

/* 串口空闲中断 / DMA 满传输回调：仅记录最新写入位置，解析放到主循环 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == &huart1)
    {
        ELRS_DMA_UpdateSize(huart, Size);
    }
}

/* 串口错误回调：HAL 遇错会停掉 DMA，此处标记后由主循环自动重启接收 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1)
    {
        ELRS_DMA_HandleError(huart);
    }
}
