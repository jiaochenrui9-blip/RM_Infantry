#include "jm.h"

#include "can_bus.h"

/* 标准帧 ID 的功能基址，加节点号用 */
#define JM_ID_MGMT              0x200U  /* 管理帧，主机 → 电机 */
#define JM_ID_FEEDBACK          0x300U  /* Motion Feedback：位置、速度 */
#define JM_ID_STATUS            0x380U  /* Status Response：GET_STATUS 的应答，也是故障、警告的主动上报 */
#define JM_ID_IQ                0x4C0U  /* 独立 Iq 指令 */
#define JM_ID_NODE_MASK         0x3FU   /* 节点号占 ID 的低 6 位 */

/* 管理帧：Byte0 Command、Byte1 Sequence，其余字节要是 0（不是 0 固件回 PARAMETER_OUT_OF_RANGE、不执行） */
#define JM_CMD_DISABLE          0x02U
#define JM_CMD_CLEAR_FAULT      0x04U
#define JM_CMD_GET_STATUS       0x10U
#define JM_CMD_GET_FEEDBACK     0x11U

#define JM_FAULT_CMD_TIMEOUT    0x0080U /* 0x380 Byte1~2 bit7：1.8 固件 50 ms 指令租约超时 */
#define JM_WARN_ABS_UNKNOWN     0x10U   /* 0x380 Byte7 bit4 */

/* 固件的 CFG_I_LIMIT_A：超过的 Iq 帧整帧丢掉、不回 0x300，电机保持上一条，所以打包前钳到这里 */
#define JM_IQ_MAX_A             20.0f

#define JM_POSITION_LSB_RAD     0.0001f
#define JM_VELOCITY_LSB_RAD_S   0.1f

static JM_Motor_t *JM_FindMotor(const JM_Manager_t *manager, uint8_t id)
{
    for (uint8_t i = 0U; i < manager->count; i++)
    {
        if (manager->motors[i]->id == id)
        {
            return manager->motors[i];
        }
    }
    return NULL;
}

static HAL_StatusTypeDef JM_SendMgmt(CAN_HandleTypeDef *hcan, uint8_t id, uint8_t command, uint8_t sequence)
{
    uint8_t data[8] = {0};

    data[0] = command;
    data[1] = sequence;
    return CAN_Bus_SendStdData(hcan, (uint16_t)(JM_ID_MGMT + id), data, 8U);
}

/* Byte0~1 是 int16 mA，Byte2~7 要是 0 */
static HAL_StatusTypeDef JM_SendIq(CAN_HandleTypeDef *hcan, uint8_t id, float current_a)
{
    uint8_t data[8] = {0};
    int16_t milliamps;

    if (current_a > JM_IQ_MAX_A)
    {
        current_a = JM_IQ_MAX_A;
    }
    else if (current_a < -JM_IQ_MAX_A)
    {
        current_a = -JM_IQ_MAX_A;
    }
    milliamps = (int16_t)((current_a >= 0.0f) ? (current_a * 1000.0f + 0.5f) : (current_a * 1000.0f - 0.5f));
    data[0] = (uint8_t)milliamps;
    data[1] = (uint8_t)((uint16_t)milliamps >> 8);
    return CAN_Bus_SendStdData(hcan, (uint16_t)(JM_ID_IQ + id), data, 8U);
}

static int16_t JM_ReadI16(const uint8_t *data)
{
    return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static int32_t JM_ReadI32(const uint8_t *data)
{
    return (int32_t)((uint32_t)data[0] | ((uint32_t)data[1] << 8) |
                     ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24));
}

/* 给一个电机发这一轮的那一帧（见 jm.h 开头）。进了邮箱才改状态，没进的下次轮到时重发 */
static HAL_StatusTypeDef JM_SendMotor(CAN_HandleTypeDef *hcan, JM_Motor_t *motor,
                                      uint8_t *clear_pending, uint8_t mask, uint32_t now_tick)
{
    HAL_StatusTypeDef status;

    /* 刚发过 CLEAR_FAULT 时，下一轮紧接着发 GET_STATUS 刷新 fault，并更新 status_tick 进入下一个 100 ms 周期 */
    if ((*clear_pending & mask) != 0U)
    {
        status = JM_SendMgmt(hcan, motor->id, JM_CMD_GET_STATUS, motor->sequence);
        if (status == HAL_OK)
        {
            motor->sequence++;
            motor->status_tick = now_tick;
            *clear_pending &= (uint8_t)(~mask);
        }
        return status;
    }
    /* 问状态排最前：注册后的第一帧必须是它（见 jm.h 开头的重发缓存）。
       不出力、已关桥且仅报 1.8 指令超时（0x0080）时，借问状态周期先发一次 CLEAR_FAULT，
       下一轮再问状态确认是否清掉；清不掉或掉线时按 100 ms 节拍重试，不占满总线。 */
    if ((int32_t)(now_tick - motor->status_tick) >= (int32_t)JM_STATUS_PERIOD_MS)
    {
        if ((motor->enable == 0U) && (motor->driving == 0U) && (motor->fault == JM_FAULT_CMD_TIMEOUT))
        {
            status = JM_SendMgmt(hcan, motor->id, JM_CMD_CLEAR_FAULT, motor->sequence);
            if (status == HAL_OK)
            {
                motor->sequence++;
                *clear_pending |= mask;
            }
            return status;
        }
        status = JM_SendMgmt(hcan, motor->id, JM_CMD_GET_STATUS, motor->sequence);
        if (status == HAL_OK)
        {
            motor->sequence++;
            motor->status_tick = now_tick;
        }
        return status;
    }
    if (motor->enable != 0U)
    {
        status = JM_SendIq(hcan, motor->id, motor->current_a);
        if (status == HAL_OK)
        {
            motor->driving = 1U;
        }
        return status;
    }
    if (motor->driving != 0U)
    {
        status = JM_SendMgmt(hcan, motor->id, JM_CMD_DISABLE, motor->sequence);
        if (status == HAL_OK)
        {
            motor->sequence++;
            motor->driving = 0U;
        }
        return status;
    }
    /* 应答不进重发缓存，Sequence 填什么都执行 */
    return JM_SendMgmt(hcan, motor->id, JM_CMD_GET_FEEDBACK, 0U);
}

HAL_StatusTypeDef JM_Manager_Init(JM_Manager_t *manager, CAN_HandleTypeDef *hcan)
{
    if ((manager == NULL) || (hcan == NULL))
    {
        return HAL_ERROR;
    }

    *manager = (JM_Manager_t){0};
    manager->hcan = hcan;
    return HAL_OK;
}

HAL_StatusTypeDef JM_Register(JM_Manager_t *manager, JM_Motor_t *motor, uint8_t id)
{
    if ((manager == NULL) || (manager->hcan == NULL) || (motor == NULL) || (id == 0U) ||
        (id > JM_ID_NODE_MASK) || (manager->count >= JM_MOTOR_MAX) || (JM_FindMotor(manager, id) != NULL))
    {
        return HAL_ERROR;
    }

    *motor = (JM_Motor_t){0};
    motor->id = id;
    motor->driving = 1U;
    motor->status_tick = HAL_GetTick() - JM_STATUS_PERIOD_MS;  /* 第一次轮到就问状态 */
    motor->warning = JM_WARN_ABS_UNKNOWN;
    manager->motors[manager->count] = motor;
    manager->count++;
    return HAL_OK;
}

HAL_StatusTypeDef JM_Manager_Start(JM_Manager_t *manager)
{
    HAL_StatusTypeDef status;
    uint32_t filter_bank;

    if ((manager == NULL) || (manager->hcan == NULL))
    {
        return HAL_ERROR;
    }

    /* 过滤器组分配见 can_bus.h */
    if (manager->hcan->Instance == CAN1)
    {
        filter_bank = 3U;
    }
    else if (manager->hcan->Instance == CAN2)
    {
        filter_bank = 17U;
    }
    else
    {
        return HAL_ERROR;
    }

    /* 0x300~0x3FF 一起收：反馈 0x300+ID、状态 0x380+ID；夹在里面的 0x3C0+ID 是旧版编码器校准的上报，收进来也丢掉 */
    status = CAN_Bus_ConfigStdIdMask(manager->hcan, filter_bank, 14U, (uint16_t)JM_ID_FEEDBACK,
        0x700U);
    if (status != HAL_OK)
    {
        return status;
    }

    return CAN_Bus_StartRxFifo0(manager->hcan);
}

HAL_StatusTypeDef JM_Manager_SendAll(JM_Manager_t *manager)
{
    HAL_StatusTypeDef result = HAL_OK;
    uint32_t now_tick = HAL_GetTick();      /* 和接收中断里给反馈打的时间戳是同一个钟 */
    uint8_t frames;

    if ((manager == NULL) || (manager->hcan == NULL))
    {
        return HAL_ERROR;
    }

    frames = (manager->count < JM_SEND_PER_CALL) ? manager->count : (uint8_t)JM_SEND_PER_CALL;
    for (uint8_t i = 0U; i < frames; i++)
    {
        uint8_t index = manager->next;
        HAL_StatusTypeDef status = JM_SendMotor(manager->hcan, manager->motors[index],
                                                &manager->clear_pending, (uint8_t)(1U << index), now_tick);

        manager->next = (uint8_t)((index + 1U) % manager->count);
        if ((status != HAL_OK) && (result == HAL_OK))
        {
            result = status;
        }
    }
    return result;
}

void JM_Manager_ProcessRxFrame(JM_Manager_t *manager, const CAN_RxHeaderTypeDef *header,
                               const uint8_t data[8])
{
    JM_Motor_t *motor;
    uint32_t base;

    if ((manager == NULL) || (header == NULL) || (data == NULL))
    {
        return;
    }
    /* 同一路上可能还有 RS05（扩展帧）、板间通信（标准帧 0x110） */
    if ((header->IDE != CAN_ID_STD) || (header->RTR != CAN_RTR_DATA) || (header->DLC != 8U))
    {
        return;
    }

    base = header->StdId & ~(uint32_t)JM_ID_NODE_MASK;
    if ((base != JM_ID_FEEDBACK) && (base != JM_ID_STATUS))
    {
        return;
    }
    motor = JM_FindMotor(manager, (uint8_t)(header->StdId & JM_ID_NODE_MASK));
    if (motor == NULL)
    {
        return;
    }

    if (base == JM_ID_FEEDBACK)
    {
        /* Byte0~3 位置 int32、Byte4~5 速度 int16；Byte6~7 是指令对应的力矩、不是实测，不存 */
        motor->position_rad = (float)JM_ReadI32(&data[0]) * JM_POSITION_LSB_RAD;
        motor->velocity_rad_s = (float)JM_ReadI16(&data[4]) * JM_VELOCITY_LSB_RAD_S;
        motor->feedback_tick = HAL_GetTick();
    }
    else
    {
        /* Byte0 状态、Byte1~2 故障、Byte3~4 母线电压、Byte5~6 板温、Byte7 警告（bit0~4）和模式；只存要用的 */
        motor->fault = (uint16_t)((uint16_t)data[1] | ((uint16_t)data[2] << 8));
        motor->warning = (uint8_t)(data[7] & 0x1FU);
    }
}

void JM_SetCurrent(JM_Motor_t *motor, uint8_t enable, float current_a)
{
    if (motor == NULL)
    {
        return;
    }

    motor->enable = (enable != 0U) ? 1U : 0U;
    motor->current_a = current_a;
}

uint8_t JM_IsOnline(const JM_Motor_t *motor, uint32_t now_tick, uint32_t timeout_ms)
{
    if ((motor == NULL) || (motor->feedback_tick == 0U) || (motor->fault != 0U) ||
        ((motor->warning & JM_WARN_ABS_UNKNOWN) != 0U))
    {
        return 0U;
    }

    /* 反馈可能在调用者取 now_tick 之后才到，时间戳比 now_tick 还大：按有符号算，算作刚收到 */
    return ((int32_t)(now_tick - motor->feedback_tick) <= (int32_t)timeout_ms) ? 1U : 0U;
}
