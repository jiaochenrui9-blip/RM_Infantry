#include "chassis.h"

#include <math.h>

#include "chassis_config.h"
#include "PID.h"
#include "user_math.h"

/* 控制周期（s） */
#define CHASSIS_DT_S                  (0.001f * (float)CHASSIS_UPDATE_PERIOD_MS)
/* 电机反馈离线判定超时（ms） */
#define CHASSIS_OFFLINE_TIMEOUT_MS    100U
/* 角度转弧度系数 */
#define CHASSIS_RAD_PER_DEG           0.0174532925f
/* 轮缘线速度（m/s）转轮子角速度（rad/s）：JM 直接反馈输出轴转速，无需乘减速比 */
#define CHASSIS_MPS_TO_RAD_S          (1.0f / CHASSIS_WHEEL_RADIUS_M)

/* 内部轮子数组下标：俯视顺时针，从前左开始 */
enum
{
    CHASSIS_FL = 0,
    CHASSIS_FR,
    CHASSIS_BR,
    CHASSIS_BL,
    CHASSIS_MOTOR_NUM
};

/*
 * 各轮驱动方向角（rad）：从车头（+x）向车左（+y）逆时针度量。
 * 全向轮装在四角、轮轴指向底盘中心，逻辑正转推动车体俯视逆时针旋转（与 wz 同向）。
 * 前左(ID 2): 135°、前右(ID 1): 45°、后右(ID 4): 315°、后左(ID 3): 225°。
 */
static const float chassis_wheel_theta[CHASSIS_MOTOR_NUM] =
{
    2.356194f,  /* 135° 前左 (ID 2) */
    0.785398f,  /* 45°  前右 (ID 1) */
    5.497787f,  /* 315° 后右 (ID 4) */
    3.926991f   /* 225° 后左 (ID 3) */
};

/* 单个轮子的电机句柄、方向系数与速度环 PID */
typedef struct
{
    JM_Motor_t motor;           /* CAN 接收中断更新反馈，主循环写入电流指令 */
    int8_t direction;           /* 1 或 -1：同时乘在反馈与电流输出上，保证负反馈 */
    PID_t speed_pid;            /* 速度环：输入目标/反馈为 rad/s，输出电流为 A */
} ChassisWheel_t;

static ChassisCmd_t chassis_cmd;
static ChassisWheel_t chassis_wheels[CHASSIS_MOTOR_NUM];

/* 以下状态变量可在调试器中直接监视 */
static ChassisMode_e chassis_mode;      /* 当前实际生效的模式 */
static uint8_t chassis_fault;           /* 运动模式下电机掉线/故障锁存标志，切回 RELAX 后解除 */
static float chassis_vx_mps;            /* 斜坡后的前后线速度（m/s） */
static float chassis_vy_mps;            /* 斜坡后的左右线速度（m/s） */
static float chassis_wz_dps;            /* 斜坡后的旋转角速度（deg/s） */

/* 初始化单个轮子的速度环 PID 并注册到 JM 管理器 */
static HAL_StatusTypeDef Chassis_WheelInit(ChassisWheel_t *wheel,
                                           JM_Manager_t *manager,
                                           uint8_t node_id,
                                           int8_t direction)
{
    wheel->direction = direction;
    PID_Init(&wheel->speed_pid,
             CHASSIS_SPEED_KP,
             CHASSIS_SPEED_KI,
             CHASSIS_SPEED_KD,
             -CHASSIS_CURRENT_LIMIT_A,
             CHASSIS_CURRENT_LIMIT_A,
             -CHASSIS_SPEED_I_LIMIT_A,
             CHASSIS_SPEED_I_LIMIT_A);

    return JM_Register(manager, &wheel->motor, node_id);
}

/* 初始化全部 4 个底盘轮子（节点号从右上角逆时针依次为 1、2、3、4） */
HAL_StatusTypeDef Chassis_Init(JM_Manager_t *manager)
{
    if ((Chassis_WheelInit(&chassis_wheels[CHASSIS_FL], manager, CHASSIS_FL_NODE_ID, CHASSIS_FL_DIRECTION) != HAL_OK) ||
        (Chassis_WheelInit(&chassis_wheels[CHASSIS_FR], manager, CHASSIS_FR_NODE_ID, CHASSIS_FR_DIRECTION) != HAL_OK) ||
        (Chassis_WheelInit(&chassis_wheels[CHASSIS_BR], manager, CHASSIS_BR_NODE_ID, CHASSIS_BR_DIRECTION) != HAL_OK) ||
        (Chassis_WheelInit(&chassis_wheels[CHASSIS_BL], manager, CHASSIS_BL_NODE_ID, CHASSIS_BL_DIRECTION) != HAL_OK))
    {
        return HAL_ERROR;
    }

    chassis_mode = CHASSIS_MODE_RELAX;
    chassis_fault = 0U;
    chassis_vx_mps = 0.0f;
    chassis_vy_mps = 0.0f;
    chassis_wz_dps = 0.0f;

    return HAL_OK;
}

/* 写入最新的目标速度与模式指令 */
void Chassis_SetCmd(const ChassisCmd_t *cmd)
{
    if (cmd == NULL)
    {
        return;
    }

    chassis_cmd = *cmd;
    if (chassis_cmd.mode != CHASSIS_MODE_NORMAL)
    {
        chassis_cmd.mode = CHASSIS_MODE_RELAX;
    }
}

/* 更新底盘模式：运动模式下若任一电机离线或故障，则锁存故障并强制进入 RELAX */
static void Chassis_ModeUpdate(uint32_t now_tick)
{
    ChassisMode_e mode = chassis_cmd.mode;
    uint8_t online = 1U;

    for (uint8_t i = 0U; i < CHASSIS_MOTOR_NUM; i++)
    {
        if (JM_IsOnline(&chassis_wheels[i].motor, now_tick, CHASSIS_OFFLINE_TIMEOUT_MS) == 0U)
        {
            online = 0U;
        }
    }

    /* 指令回到 RELAX 时清除故障锁存，避免带故障自动重新起步 */
    if (mode == CHASSIS_MODE_RELAX)
    {
        chassis_fault = 0U;
    }
    else if (online == 0U)
    {
        chassis_fault = 1U;
    }

    if (chassis_fault != 0U)
    {
        mode = CHASSIS_MODE_RELAX;
    }

    if (mode == chassis_mode)
    {
        return;
    }

    /* 进 RELAX 清零斜坡速度；从 RELAX 切入运动模式清零速度环积分 */
    if (mode == CHASSIS_MODE_RELAX)
    {
        chassis_vx_mps = 0.0f;
        chassis_vy_mps = 0.0f;
        chassis_wz_dps = 0.0f;
    }
    else if (chassis_mode == CHASSIS_MODE_RELAX)
    {
        for (uint8_t i = 0U; i < CHASSIS_MOTOR_NUM; i++)
        {
            PID_Reset(&chassis_wheels[i].speed_pid);
        }
    }

    chassis_mode = mode;
}

/* 速度斜坡：平移按速度向量长度等比例限加速度，旋转角速度单独限斜率 */
static void Chassis_Ramp(void)
{
    const float step = CHASSIS_ACCEL_MPS2 * CHASSIS_DT_S;
    const float wz_step = CHASSIS_WZ_ACCEL_DPS2 * CHASSIS_DT_S;
    float dvx = chassis_cmd.vx_mps - chassis_vx_mps;
    float dvy = chassis_cmd.vy_mps - chassis_vy_mps;
    float dv = sqrtf(dvx * dvx + dvy * dvy);

    if (dv > step)
    {
        dvx *= step / dv;
        dvy *= step / dv;
    }

    chassis_vx_mps += dvx;
    chassis_vy_mps += dvy;
    chassis_wz_dps += Math_Clamp(chassis_cmd.wz_dps - chassis_wz_dps, -wz_step, wz_step);
}

/* 全向轮逆运动学：车体 vx / vy（m/s）与 wz（deg/s） -> 4 个轮子逻辑角速度（rad/s） */
static void Chassis_WheelSpeed(float vx, float vy, float wz_dps, float speed[CHASSIS_MOTOR_NUM])
{
    float w = CHASSIS_ROTATE_RADIUS_M * wz_dps * CHASSIS_RAD_PER_DEG;
    float max_speed = 0.0f;

    for (uint8_t i = 0U; i < CHASSIS_MOTOR_NUM; i++)
    {
        speed[i] = (cosf(chassis_wheel_theta[i]) * vx +
                    sinf(chassis_wheel_theta[i]) * vy +
                    w) * CHASSIS_MPS_TO_RAD_S;
        if (fabsf(speed[i]) > max_speed)
        {
            max_speed = fabsf(speed[i]);
        }
    }

    /* 任一轮目标速度超过上限时整体等比例缩放，保持车体合成运动方向不变 */
    if (max_speed > CHASSIS_WHEEL_MAX_RAD_S)
    {
        float scale = CHASSIS_WHEEL_MAX_RAD_S / max_speed;

        for (uint8_t i = 0U; i < CHASSIS_MOTOR_NUM; i++)
        {
            speed[i] *= scale;
        }
    }
}

/* 底盘主控制周期：模式更新 -> 斜坡 -> 全向轮逆运动学 -> 速度环 PID -> 下发 JM 电流指令 */
void Chassis_Update(uint32_t now_tick)
{
    float speed[CHASSIS_MOTOR_NUM];

    Chassis_ModeUpdate(now_tick);

    if (chassis_mode != CHASSIS_MODE_RELAX)
    {
        Chassis_Ramp();
        Chassis_WheelSpeed(chassis_vx_mps, chassis_vy_mps, chassis_wz_dps, speed);

        for (uint8_t i = 0U; i < CHASSIS_MOTOR_NUM; i++)
        {
            PID_SetTarget(&chassis_wheels[i].speed_pid, speed[i]);
        }
    }

    for (uint8_t i = 0U; i < CHASSIS_MOTOR_NUM; i++)
    {
        ChassisWheel_t *wheel = &chassis_wheels[i];

        if (chassis_mode == CHASSIS_MODE_RELAX)
        {
            JM_SetCurrent(&wheel->motor, 0U, 0.0f);
        }
        else
        {
            float current = PID_Calculate(&wheel->speed_pid,
                                          (float)wheel->direction * wheel->motor.velocity_rad_s,
                                          CHASSIS_DT_S);
            JM_SetCurrent(&wheel->motor, 1U, (float)wheel->direction * current);
        }
    }
}
