#include "sim_hal.h"

#include <math.h>
#include <string.h>

#include "can_bus.h"
#include "chassis_config.h"

/* 仿真参数：电机加速度常数（rad/s^2 每 A）与阻尼系数（1/s） */
#define SIM_MOTOR_ACCEL_PER_A       50.0f
#define SIM_MOTOR_DAMPING           1.5f
#define SIM_MOTOR_COAST_DAMPING     8.0f

/* JM 协议常量（与 Shared/Devices/JM/jm.c 保持一致） */
#define SIM_JM_ID_MGMT              0x200U
#define SIM_JM_ID_FEEDBACK          0x300U
#define SIM_JM_ID_STATUS            0x380U
#define SIM_JM_ID_IQ                0x4C0U
#define SIM_JM_CMD_DISABLE          0x02U
#define SIM_JM_CMD_GET_STATUS       0x10U
#define SIM_JM_CMD_GET_FEEDBACK     0x11U

#define SIM_CAN_FIFO_CAP            32U
#define SIM_MOTOR_NUM               4U

typedef struct
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
} SimCanFrame_t;

CAN_HandleTypeDef hcan1 =
{
    .Instance = CAN1
};

static DMA_HandleTypeDef sim_hdma_usart1_rx;

UART_HandleTypeDef huart1 =
{
    .Instance = USART1,
    .hdmarx = &sim_hdma_usart1_rx
};

static uint32_t sim_tick_ms;
static uint32_t sim_primask;
static uint32_t sim_error_handler_count;
static uint32_t sim_uart_restart_count;

/* 虚拟 USART1 循环 DMA 状态 */
static uint8_t *sim_uart_buf;
static uint16_t sim_uart_buf_size;
static uint16_t sim_uart_write_pos;
static uint8_t sim_uart_active;
static HAL_UART_RxEventTypeTypeDef sim_uart_last_event;

/* 虚拟 CAN1 过滤器与 FIFO0 队列 */
static uint32_t sim_can1_filter_bank;
static uint16_t sim_can1_filter_id;
static uint16_t sim_can1_filter_mask;
static uint8_t sim_can1_filter_configured;
static uint8_t sim_can1_started;

static SimCanFrame_t sim_can_fifo[SIM_CAN_FIFO_CAP];
static uint8_t sim_can_fifo_head;
static uint8_t sim_can_fifo_tail;
static uint8_t sim_can_fifo_count;

/* 4 台虚拟 JM 电机（下标 0~3 对应节点号 1~4） */
static SimJmMotor_t sim_motors[SIM_MOTOR_NUM];

/* 向虚拟 CAN1 FIFO0 推入一帧并按真实 bxCAN 掩码规则过滤 */
static void Sim_CanPushRxFrame(uint16_t std_id, const uint8_t data[8])
{
    if (sim_can1_started == 0U)
    {
        return;
    }

    if (sim_can1_filter_configured != 0U)
    {
        if ((std_id & sim_can1_filter_mask) != (sim_can1_filter_id & sim_can1_filter_mask))
        {
            return;
        }
    }

    if (sim_can_fifo_count >= SIM_CAN_FIFO_CAP)
    {
        return;
    }

    sim_can_fifo[sim_can_fifo_tail].header.StdId = std_id;
    sim_can_fifo[sim_can_fifo_tail].header.ExtId = 0U;
    sim_can_fifo[sim_can_fifo_tail].header.IDE = CAN_ID_STD;
    sim_can_fifo[sim_can_fifo_tail].header.RTR = CAN_RTR_DATA;
    sim_can_fifo[sim_can_fifo_tail].header.DLC = 8U;
    memcpy(sim_can_fifo[sim_can_fifo_tail].data, data, 8U);

    sim_can_fifo_tail = (uint8_t)((sim_can_fifo_tail + 1U) % SIM_CAN_FIFO_CAP);
    sim_can_fifo_count++;

    /* 模拟硬件立即触发 FIFO0 接收中断回调 */
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
}

/* 打包并回传一帧 JM 反馈帧 0x300 + ID */
static void Sim_JmSendFeedback(const SimJmMotor_t *m)
{
    uint8_t data[8];
    int32_t pos_raw;
    int16_t vel_raw;

    memset(data, 0, sizeof(data));
    pos_raw = (int32_t)lroundf(m->position_rad / 0.0001f);
    vel_raw = (int16_t)lroundf(m->velocity_rad_s / 0.1f);

    data[0] = (uint8_t)((uint32_t)pos_raw & 0xFFU);
    data[1] = (uint8_t)(((uint32_t)pos_raw >> 8) & 0xFFU);
    data[2] = (uint8_t)(((uint32_t)pos_raw >> 16) & 0xFFU);
    data[3] = (uint8_t)(((uint32_t)pos_raw >> 24) & 0xFFU);
    data[4] = (uint8_t)((uint16_t)vel_raw & 0xFFU);
    data[5] = (uint8_t)(((uint16_t)vel_raw >> 8) & 0xFFU);

    Sim_CanPushRxFrame((uint16_t)(SIM_JM_ID_FEEDBACK + m->node_id), data);
}

/* 打包并回传一帧 JM 状态帧 0x380 + ID */
static void Sim_JmSendStatus(const SimJmMotor_t *m)
{
    uint8_t data[8];

    memset(data, 0, sizeof(data));
    data[0] = (m->fault != 0U) ? 3U : 2U; /* 2=RUNNING, 3=FAULT */
    data[1] = (uint8_t)(m->fault & 0xFFU);
    data[2] = (uint8_t)((m->fault >> 8) & 0xFFU);
    data[3] = 0x60U; /* 模拟 24.00 V (2400 = 0x0960) */
    data[4] = 0x09U;
    data[7] = (uint8_t)((m->warning & 0x1FU) | 0x80U);

    Sim_CanPushRxFrame((uint16_t)(SIM_JM_ID_STATUS + m->node_id), data);
}

/* 虚拟 JM 电机处理主机发来的一帧 CAN 报文 */
static void Sim_JmHandleTxFrame(uint16_t std_id, const uint8_t *data, uint8_t length)
{
    uint16_t base = (uint16_t)(std_id & ~0x3FU);
    uint8_t node_id = (uint8_t)(std_id & 0x3FU);
    SimJmMotor_t *m;

    if ((length != 8U) || (node_id < 1U) || (node_id > SIM_MOTOR_NUM))
    {
        return;
    }

    m = &sim_motors[node_id - 1U];
    if (m->online == 0U)
    {
        return;
    }

    if (base == SIM_JM_ID_IQ)
    {
        int16_t iq_ma = (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
        float iq_a = (float)iq_ma * 0.001f;

        m->iq_frame_count++;
        if (fabsf(iq_a) > m->max_abs_iq_seen_a)
        {
            m->max_abs_iq_seen_a = fabsf(iq_a);
        }

        /* 真实 JM 在 FAULT 状态下丢弃 Iq 帧且不回 0x300 */
        if (m->fault != 0U)
        {
            m->bridge_enabled = 0U;
            m->iq_cmd_a = 0.0f;
            return;
        }

        m->bridge_enabled = 1U;
        m->iq_cmd_a = iq_a;
        Sim_JmSendFeedback(m);
    }
    else if (base == SIM_JM_ID_MGMT)
    {
        uint8_t cmd = data[0];

        if (cmd == SIM_JM_CMD_DISABLE)
        {
            m->disable_frame_count++;
            m->bridge_enabled = 0U;
            m->iq_cmd_a = 0.0f;
        }
        else if (cmd == SIM_JM_CMD_GET_FEEDBACK)
        {
            m->feedback_req_count++;
            Sim_JmSendFeedback(m);
        }
        else if (cmd == SIM_JM_CMD_GET_STATUS)
        {
            m->status_req_count++;
            Sim_JmSendStatus(m);
        }
    }
}

/* ==================== HAL 桩函数实现 ==================== */

uint32_t HAL_GetTick(void)
{
    return sim_tick_ms;
}

uint32_t __get_PRIMASK(void)
{
    return sim_primask;
}

void __disable_irq(void)
{
    sim_primask = 1U;
}

void __enable_irq(void)
{
    sim_primask = 0U;
}

void Error_Handler(void)
{
    sim_error_handler_count++;
}

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart,
                                               uint8_t *pData,
                                               uint16_t Size)
{
    if ((huart != &huart1) || (pData == NULL) || (Size == 0U))
    {
        return HAL_ERROR;
    }

    sim_uart_buf = pData;
    sim_uart_buf_size = Size;
    sim_uart_write_pos = 0U;
    sim_uart_active = 1U;
    return HAL_OK;
}

HAL_UART_RxEventTypeTypeDef HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *huart)
{
    (void)huart;
    return sim_uart_last_event;
}

HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *huart)
{
    if (huart == &huart1)
    {
        sim_uart_active = 0U;
        sim_uart_restart_count++;
    }
    return HAL_OK;
}

/* ==================== CAN_Bus 桩函数实现 ==================== */

HAL_StatusTypeDef CAN_Bus_ConfigStdIdList(CAN_HandleTypeDef *hcan,
                                          uint32_t filter_bank,
                                          uint32_t slave_start_bank,
                                          const uint16_t std_ids[4])
{
    (void)hcan;
    (void)filter_bank;
    (void)slave_start_bank;
    (void)std_ids;
    return HAL_OK;
}

HAL_StatusTypeDef CAN_Bus_ConfigStdIdMask(CAN_HandleTypeDef *hcan,
                                          uint32_t filter_bank,
                                          uint32_t slave_start_bank,
                                          uint16_t std_id,
                                          uint16_t std_id_mask)
{
    (void)slave_start_bank;
    if (hcan != &hcan1)
    {
        return HAL_ERROR;
    }

    sim_can1_filter_bank = filter_bank;
    sim_can1_filter_id = std_id;
    sim_can1_filter_mask = std_id_mask;
    sim_can1_filter_configured = 1U;
    return HAL_OK;
}

HAL_StatusTypeDef CAN_Bus_ConfigExtIdMask(CAN_HandleTypeDef *hcan,
                                          uint32_t filter_bank,
                                          uint32_t slave_start_bank,
                                          uint32_t ext_id,
                                          uint32_t ext_id_mask)
{
    (void)hcan;
    (void)filter_bank;
    (void)slave_start_bank;
    (void)ext_id;
    (void)ext_id_mask;
    return HAL_OK;
}

HAL_StatusTypeDef CAN_Bus_StartRxFifo0(CAN_HandleTypeDef *hcan)
{
    if (hcan != &hcan1)
    {
        return HAL_ERROR;
    }

    sim_can1_started = 1U;
    return HAL_OK;
}

HAL_StatusTypeDef CAN_Bus_SendStdData(CAN_HandleTypeDef *hcan,
                                      uint16_t std_id,
                                      const uint8_t *data,
                                      uint8_t length)
{
    if ((hcan != &hcan1) || (data == NULL) || (length > 8U))
    {
        return HAL_ERROR;
    }

    Sim_JmHandleTxFrame(std_id, data, length);
    return HAL_OK;
}

HAL_StatusTypeDef CAN_Bus_SendExtData(CAN_HandleTypeDef *hcan,
                                      uint32_t ext_id,
                                      const uint8_t *data,
                                      uint8_t length)
{
    (void)hcan;
    (void)ext_id;
    (void)data;
    (void)length;
    return HAL_OK;
}

HAL_StatusTypeDef CAN_Bus_ReadFifo0(CAN_HandleTypeDef *hcan,
                                    CAN_RxHeaderTypeDef *header,
                                    uint8_t data[8])
{
    if ((hcan != &hcan1) || (header == NULL) || (data == NULL) || (sim_can_fifo_count == 0U))
    {
        return HAL_ERROR;
    }

    *header = sim_can_fifo[sim_can_fifo_head].header;
    memcpy(data, sim_can_fifo[sim_can_fifo_head].data, 8U);
    sim_can_fifo_head = (uint8_t)((sim_can_fifo_head + 1U) % SIM_CAN_FIFO_CAP);
    sim_can_fifo_count--;
    return HAL_OK;
}

/* ==================== 仿真控制与物理模型实现 ==================== */

void Sim_Reset(void)
{
    sim_tick_ms = 1000U;
    sim_primask = 0U;
    sim_error_handler_count = 0U;
    sim_uart_restart_count = 0U;

    sim_uart_buf = NULL;
    sim_uart_buf_size = 0U;
    sim_uart_write_pos = 0U;
    sim_uart_active = 0U;
    sim_uart_last_event = HAL_UART_RXEVENT_IDLE;

    sim_can1_filter_bank = 0U;
    sim_can1_filter_id = 0U;
    sim_can1_filter_mask = 0U;
    sim_can1_filter_configured = 0U;
    sim_can1_started = 0U;

    sim_can_fifo_head = 0U;
    sim_can_fifo_tail = 0U;
    sim_can_fifo_count = 0U;

    memset(sim_motors, 0, sizeof(sim_motors));
    for (uint8_t i = 0U; i < SIM_MOTOR_NUM; i++)
    {
        sim_motors[i].node_id = (uint8_t)(i + 1U);
        sim_motors[i].online = 1U;
    }
}

void Sim_SetTick(uint32_t tick_ms)
{
    sim_tick_ms = tick_ms;
}

void Sim_AdvanceMs(uint32_t dt_ms)
{
    sim_tick_ms += dt_ms;
}

void Sim_UART_InjectBytes(const uint8_t *data, uint16_t len)
{
    if ((sim_uart_active == 0U) || (sim_uart_buf == NULL) || (data == NULL) || (len == 0U))
    {
        return;
    }

    for (uint16_t i = 0U; i < len; i++)
    {
        sim_uart_buf[sim_uart_write_pos] = data[i];
        sim_uart_write_pos++;
        if (sim_uart_write_pos >= sim_uart_buf_size)
        {
            /* 模拟 DMA 满传输中断（TC）并绕回缓冲头部 */
            sim_uart_last_event = HAL_UART_RXEVENT_TC;
            HAL_UARTEx_RxEventCallback(&huart1, sim_uart_buf_size);
            sim_uart_write_pos = 0U;
        }
    }

    /* 一帧发送完毕后模拟串口空闲中断（IDLE） */
    if (sim_uart_write_pos > 0U)
    {
        sim_uart_last_event = HAL_UART_RXEVENT_IDLE;
        HAL_UARTEx_RxEventCallback(&huart1, sim_uart_write_pos);
    }
}

void Sim_UART_TriggerError(void)
{
    sim_uart_active = 0U;
    HAL_UART_ErrorCallback(&huart1);
}

void Sim_PhysicsStep(float dt_s)
{
    for (uint8_t i = 0U; i < SIM_MOTOR_NUM; i++)
    {
        SimJmMotor_t *m = &sim_motors[i];
        float accel;

        if (m->bridge_enabled != 0U)
        {
            accel = SIM_MOTOR_ACCEL_PER_A * m->iq_cmd_a - SIM_MOTOR_DAMPING * m->velocity_rad_s;
        }
        else
        {
            accel = -SIM_MOTOR_COAST_DAMPING * m->velocity_rad_s;
        }

        m->velocity_rad_s += accel * dt_s;
        m->position_rad += m->velocity_rad_s * dt_s;
    }
}

/*
 * 全向轮正运动学：
 * 由 4 个电机的物理角速度（按方向系数转回逻辑速度）推算车体实际速度 (vx, vy, wz)。
 * 节点号映射：1=FR(45°), 2=FL(135°), 3=BL(225°), 4=BR(315°)。
 */
void Sim_ComputeBodyVelocity(float *vx_mps, float *vy_mps, float *wz_dps)
{
    float v_fr = (float)CHASSIS_FR_DIRECTION * sim_motors[CHASSIS_FR_NODE_ID - 1U].velocity_rad_s * CHASSIS_WHEEL_RADIUS_M;
    float v_fl = (float)CHASSIS_FL_DIRECTION * sim_motors[CHASSIS_FL_NODE_ID - 1U].velocity_rad_s * CHASSIS_WHEEL_RADIUS_M;
    float v_bl = (float)CHASSIS_BL_DIRECTION * sim_motors[CHASSIS_BL_NODE_ID - 1U].velocity_rad_s * CHASSIS_WHEEL_RADIUS_M;
    float v_br = (float)CHASSIS_BR_DIRECTION * sim_motors[CHASSIS_BR_NODE_ID - 1U].velocity_rad_s * CHASSIS_WHEEL_RADIUS_M;
    const float inv_2sqrt2 = 0.35355339f; /* 1 / (2 * sqrt(2)) */
    const float deg_per_rad = 57.2957795f;

    /* 逆矩阵：vx = (v_fr - v_fl - v_bl + v_br) / (2*sqrt(2))
     *         vy = (v_fr + v_fl - v_bl - v_br) / (2*sqrt(2))
     *         R*wz = (v_fr + v_fl + v_bl + v_br) / 4 */
    if (vx_mps != NULL)
    {
        *vx_mps = (v_fr - v_fl - v_bl + v_br) * inv_2sqrt2;
    }
    if (vy_mps != NULL)
    {
        *vy_mps = (v_fr + v_fl - v_bl - v_br) * inv_2sqrt2;
    }
    if (wz_dps != NULL)
    {
        float w_mps = 0.25f * (v_fr + v_fl + v_bl + v_br);
        *wz_dps = (w_mps / CHASSIS_ROTATE_RADIUS_M) * deg_per_rad;
    }
}

SimJmMotor_t *Sim_GetMotor(uint8_t node_id)
{
    if ((node_id < 1U) || (node_id > SIM_MOTOR_NUM))
    {
        return NULL;
    }
    return &sim_motors[node_id - 1U];
}

uint32_t Sim_GetCan1FilterBank(void)
{
    return sim_can1_filter_bank;
}

uint16_t Sim_GetCan1FilterId(void)
{
    return sim_can1_filter_id;
}

uint16_t Sim_GetCan1FilterMask(void)
{
    return sim_can1_filter_mask;
}

uint8_t Sim_IsCan1Started(void)
{
    return sim_can1_started;
}

uint32_t Sim_GetErrorHandlerCount(void)
{
    return sim_error_handler_count;
}

uint32_t Sim_GetUartRestartCount(void)
{
    return sim_uart_restart_count;
}
