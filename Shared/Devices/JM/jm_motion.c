#include "jm_motion.h"

#include <math.h>

#include "can_bus.h"

/* 标准帧 ID 的功能基址，加节点号用 */
#define JM_ID_MOTION            0x100U  /* 运控指令 */
#define JM_ID_GAINS             0x180U  /* 增益 */
#define JM_ID_MGMT              0x200U  /* 管理帧，主机 → 电机 */
#define JM_ID_FEEDBACK          0x300U  /* Motion Feedback：位置、速度、力矩指令 */
#define JM_ID_STATUS            0x380U  /* Status Response：GET_STATUS 的应答，也是故障、警告的主动上报 */
#define JM_ID_NODE_MASK         0x3FU   /* 节点号占 ID 的低 6 位 */

/* 管理帧：Byte0 Command、Byte1 Sequence，其余字节要是 0 */
#define JM_CMD_DISABLE          0x02U
#define JM_CMD_CLEAR_FAULT      0x04U
#define JM_CMD_GET_STATUS       0x10U
#define JM_CMD_GET_FEEDBACK     0x11U

#define JM_FAULT_CMD_TIMEOUT    0x0080U /* 0x380 Byte1~2 bit7：50 ms 指令租约超时 */
#define JM_WARN_ABS_UNKNOWN     0x10U   /* 0x380 Byte7 bit4 */

/* 帧里一格是多少 */
#define JM_POSITION_LSB_RAD     0.0001f
#define JM_VELOCITY_LSB_RAD_S   0.1f
#define JM_TORQUE_LSB_NM        0.01f
#define JM_KP_LSB               0.1f    /* N·m/rad */
#define JM_KD_LSB               0.01f   /* N·m·s/rad */

static JM_Motion_Motor_t *JM_Motion_FindMotor(const JM_Motion_Manager_t *manager, uint8_t id)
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

static void JM_WriteU16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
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

static HAL_StatusTypeDef JM_SendMgmt(CAN_HandleTypeDef *hcan, uint8_t id, uint8_t command, uint8_t sequence)
{
    uint8_t data[8] = {0};

    data[0] = command;
    data[1] = sequence;
    return CAN_Bus_SendStdData(hcan, (uint16_t)(JM_ID_MGMT + id), data, 8U);
}

/* 超过上限固件整帧拒收；负数、NaN 按 0 */
static uint16_t JM_PackGain(float gain, float max, float lsb)
{
    return (gain > 0.0f) ? (uint16_t)lroundf(fminf(gain, max) / lsb) : 0U;
}

/* Byte0 模式（0 是运控）、Byte1 Sequence、Byte2~3 Kp、Byte4~5 要是 0、Byte6~7 Kd */
static HAL_StatusTypeDef JM_SendGains(CAN_HandleTypeDef *hcan, const JM_Motion_Motor_t *motor)
{
    uint8_t data[8] = {0};

    data[1] = motor->sequence;
    JM_WriteU16(&data[2], JM_PackGain(motor->kp, JM_MOTION_KP_MAX, JM_KP_LSB));
    JM_WriteU16(&data[6], JM_PackGain(motor->kd, JM_MOTION_KD_MAX, JM_KD_LSB));
    return CAN_Bus_SendStdData(hcan, (uint16_t)(JM_ID_GAINS + motor->id), data, 8U);
}

/* Byte0~3 目标位置 int32、Byte4~5 目标速度 int16（固定 0）、Byte6~7 前馈力矩 int16 */
static HAL_StatusTypeDef JM_SendMotion(CAN_HandleTypeDef *hcan, const JM_Motion_Motor_t *motor)
{
    uint8_t data[8] = {0};
    const uint32_t position = (uint32_t)lroundf(motor->target_rad / JM_POSITION_LSB_RAD);
    /* 钳在 int16 里：绕回去力矩就反号了 */
    const float torque = fminf(fmaxf(motor->torque_nm / JM_TORQUE_LSB_NM, -32767.0f), 32767.0f);

    JM_WriteU16(&data[0], (uint16_t)position);
    JM_WriteU16(&data[2], (uint16_t)(position >> 16));
    JM_WriteU16(&data[6], (uint16_t)lroundf(torque));
    return CAN_Bus_SendStdData(hcan, (uint16_t)(JM_ID_MOTION + motor->id), data, 8U);
}

/* 只有指令超时这一个故障、不出力、DISABLE 也发过了，才自动清；有别的故障就留着等人查 */
static uint8_t JM_Motion_NeedClearFault(const JM_Motion_Motor_t *motor)
{
    return ((motor->fault == JM_FAULT_CMD_TIMEOUT) && (motor->enable == 0U) && (motor->driving == 0U) &&
            (motor->clear_sent == 0U)) ? 1U : 0U;
}

/* 给一个电机发这一轮的那一帧（见 jm_motion.h 开头）。进了邮箱才改状态，没进的下次轮到时重发 */
static HAL_StatusTypeDef JM_Motion_SendMotor(CAN_HandleTypeDef *hcan, JM_Motion_Motor_t *motor, uint32_t now_tick)
{
    HAL_StatusTypeDef status;

    /* 问状态排最前：注册后的第一帧必须是它（见 jm.h 开头的重发缓存） */
    if ((int32_t)(now_tick - motor->status_tick) >= (int32_t)JM_MOTION_STATUS_PERIOD_MS)
    {
        /* 先清再问，各占一轮：固件清完会冲掉接收队列，紧跟着发的 GET_STATUS 可能一起被丢。
           这里不更新 status_tick，下一轮还会进来问状态；没清掉就等下个周期再试 */
        if (JM_Motion_NeedClearFault(motor) != 0U)
        {
            status = JM_SendMgmt(hcan, motor->id, JM_CMD_CLEAR_FAULT, motor->sequence);
            if (status == HAL_OK)
            {
                motor->sequence++;
                motor->clear_sent = 1U;
            }
            return status;
        }
        status = JM_SendMgmt(hcan, motor->id, JM_CMD_GET_STATUS, motor->sequence);
        if (status == HAL_OK)
        {
            motor->sequence++;
            motor->clear_sent = 0U;
            motor->gains_due = 1U;
            motor->status_tick = now_tick;
        }
        return status;
    }
    if (motor->gains_due != 0U)
    {
        status = JM_SendGains(hcan, motor);
        if (status == HAL_OK)
        {
            motor->sequence++;
            motor->gains_due = 0U;
        }
        return status;
    }
    if (motor->enable != 0U)
    {
        status = JM_SendMotion(hcan, motor);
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

HAL_StatusTypeDef JM_Motion_Manager_Init(JM_Motion_Manager_t *manager, CAN_HandleTypeDef *hcan)
{
    if ((manager == NULL) || (hcan == NULL))
    {
        return HAL_ERROR;
    }

    *manager = (JM_Motion_Manager_t){0};
    manager->hcan = hcan;
    return HAL_OK;
}

HAL_StatusTypeDef JM_Motion_Register(JM_Motion_Manager_t *manager, JM_Motion_Motor_t *motor, uint8_t id)
{
    if ((manager == NULL) || (manager->hcan == NULL) || (motor == NULL) || (id == 0U) ||
        (id > JM_ID_NODE_MASK) || (manager->count >= JM_MOTION_MOTOR_MAX) ||
        (JM_Motion_FindMotor(manager, id) != NULL))
    {
        return HAL_ERROR;
    }

    *motor = (JM_Motion_Motor_t){0};
    motor->id = id;
    motor->driving = 1U;
    motor->status_tick = HAL_GetTick() - JM_MOTION_STATUS_PERIOD_MS;    /* 第一次轮到就问状态 */
    motor->warning = JM_WARN_ABS_UNKNOWN;
    manager->motors[manager->count] = motor;
    manager->count++;
    return HAL_OK;
}

HAL_StatusTypeDef JM_Motion_Manager_Start(JM_Motion_Manager_t *manager)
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

    /* 0x300~0x3FF 一起收：反馈 0x300+ID、状态 0x380+ID */
    status = CAN_Bus_ConfigStdIdMask(manager->hcan, filter_bank, 14U, (uint16_t)JM_ID_FEEDBACK, 0x700U);
    if (status != HAL_OK)
    {
        return status;
    }

    return CAN_Bus_StartRxFifo0(manager->hcan);
}

HAL_StatusTypeDef JM_Motion_Manager_SendAll(JM_Motion_Manager_t *manager)
{
    HAL_StatusTypeDef result = HAL_OK;
    uint32_t now_tick = HAL_GetTick();      /* 和接收中断里给反馈打的时间戳是同一个钟 */
    uint8_t frames;

    if ((manager == NULL) || (manager->hcan == NULL))
    {
        return HAL_ERROR;
    }

    frames = (manager->count < JM_MOTION_SEND_PER_CALL) ? manager->count : (uint8_t)JM_MOTION_SEND_PER_CALL;
    for (uint8_t i = 0U; i < frames; i++)
    {
        HAL_StatusTypeDef status = JM_Motion_SendMotor(manager->hcan, manager->motors[manager->next], now_tick);

        manager->next = (uint8_t)((manager->next + 1U) % manager->count);
        if ((status != HAL_OK) && (result == HAL_OK))
        {
            result = status;
        }
    }
    return result;
}

void JM_Motion_Manager_ProcessRxFrame(JM_Motion_Manager_t *manager, const CAN_RxHeaderTypeDef *header,
                                      const uint8_t data[8])
{
    JM_Motion_Motor_t *motor;
    uint32_t base;

    if ((manager == NULL) || (header == NULL) || (data == NULL))
    {
        return;
    }
    if ((header->IDE != CAN_ID_STD) || (header->RTR != CAN_RTR_DATA) || (header->DLC != 8U))
    {
        return;
    }

    base = header->StdId & ~(uint32_t)JM_ID_NODE_MASK;
    if ((base != JM_ID_FEEDBACK) && (base != JM_ID_STATUS))
    {
        return;
    }
    motor = JM_Motion_FindMotor(manager, (uint8_t)(header->StdId & JM_ID_NODE_MASK));
    if (motor == NULL)
    {
        return;
    }

    if (base == JM_ID_FEEDBACK)
    {
        /* Byte0~3 位置 int32、Byte4~5 速度 int16、Byte6~7 力矩指令 int16 */
        motor->position_rad = (float)JM_ReadI32(&data[0]) * JM_POSITION_LSB_RAD;
        motor->velocity_rad_s = (float)JM_ReadI16(&data[4]) * JM_VELOCITY_LSB_RAD_S;
        motor->output_nm = (float)JM_ReadI16(&data[6]) * JM_TORQUE_LSB_NM;
        motor->feedback_tick = HAL_GetTick();
    }
    else
    {
        /* Byte0 状态、Byte1~2 故障、Byte3~4 母线电压、Byte5~6 板温、Byte7 警告（bit0~4）和模式；只存要用的 */
        motor->fault = (uint16_t)((uint16_t)data[1] | ((uint16_t)data[2] << 8));
        motor->warning = (uint8_t)(data[7] & 0x1FU);
    }
}

void JM_Motion_SetGains(JM_Motion_Motor_t *motor, float kp, float kd)
{
    if (motor == NULL)
    {
        return;
    }

    motor->kp = kp;
    motor->kd = kd;
}

void JM_Motion_Set(JM_Motion_Motor_t *motor, uint8_t enable, float target_rad, float torque_nm)
{
    if (motor == NULL)
    {
        return;
    }

    /* NaN 转成整数是 0，照发的话电机会带着增益冲向绝对零点 */
    motor->enable = ((enable != 0U) && isfinite(target_rad) && isfinite(torque_nm)) ? 1U : 0U;
    motor->target_rad = target_rad;
    motor->torque_nm = torque_nm;
}

uint8_t JM_Motion_IsOnline(const JM_Motion_Motor_t *motor, uint32_t now_tick, uint32_t timeout_ms)
{
    if ((motor == NULL) || (motor->feedback_tick == 0U) || (motor->fault != 0U) ||
        ((motor->warning & JM_WARN_ABS_UNKNOWN) != 0U))
    {
        return 0U;
    }

    /* 反馈可能在调用者取 now_tick 之后才到，时间戳比 now_tick 还大：按有符号算，算作刚收到 */
    return ((int32_t)(now_tick - motor->feedback_tick) <= (int32_t)timeout_ms) ? 1U : 0U;
}
