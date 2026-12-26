#include "Infantry_Chassis.h"

#include <math.h>

#include "chassis_config.h"
#include "PID.h"
#include "user_math.h"

#define CHASSIS_DT_S                  (0.001f * (float)CHASSIS_UPDATE_PERIOD_MS)    /* Chassis_Update 的调用周期 */
#define CHASSIS_OFFLINE_TIMEOUT_MS    100U
#define CHASSIS_RAD_PER_DEG           0.0174532925f
/* 轮子线速度 m/s → 轮子角速度 rad/s：除以轮子半径。JM 反馈的是输出轴，轮子就装在输出轴上，不乘减速比 */
#define CHASSIS_MPS_TO_RAD_S          (1.0f / CHASSIS_WHEEL_RADIUS_M)

/* 轮子下标：俯视顺时针，从前左开始 */
enum
{
    CHASSIS_FL = 0,
    CHASSIS_FR,
    CHASSIS_BR,
    CHASSIS_BL,
    CHASSIS_MOTOR_NUM
};

/* 各轮驱动方向角（全向轮装在四角、轮轴指向车中心）：从 vx（车头）往 vy（左）量，即俯视逆时针；
   正转时推动车体俯视逆时针转，和 wz 同向。坐标和 chassis_link 一样是 x 前、y 左，
   所以和 ELRS 那份 Omni_Remote.c（vx 向右、wz 顺时针）的角度不同 */
static const float chassis_wheel_theta[CHASSIS_MOTOR_NUM] = {
    2.356194f,  /* 135° 前左 */
    0.785398f,  /* 45°  前右 */
    5.497787f,  /* 315° 后右 */
    3.926991f   /* 225° 后左 */
};

/* 一个轮子。4 个数据形状相同，用同一套函数处理。 */
typedef struct
{
    JM_Motor_t motor;           /* 反馈在 CAN 接收中断里写进来；驱动用电机自己的方向 */
    int8_t direction;           /* 1 或 -1：读反馈、发电流时在这里乘（JM 驱动不管方向） */
    PID_t speed_pid;            /* 速度环：目标轮速 speed_pid.target（rad/s），输出电流 speed_pid.out（A），都是逻辑方向 */
} ChassisWheel_t;

static ChassisCmd_t chassis_cmd;                            /* Chassis_SetCmd 拷进来的指令 */
static ChassisWheel_t chassis_wheels[CHASSIS_MOTOR_NUM];    /* 4 个轮子，按顺时针从前左开始编号：0~3。 */

/* 调试器里 watch 这几个变量 */
static ChassisMode_e chassis_mode;      /* 实际模式，可能和指令不同 */
static uint8_t chassis_fault;           /* 运动模式下电机掉线 → 锁在 RELAX，指令给一次 RELAX 才解除 */
static float chassis_vx_mps;            /* 斜坡后的平移速度，在云台坐标系里 */
static float chassis_vy_mps;
static float chassis_wz_dps;            /* 斜坡后的底盘角速度，俯视逆时针为正 */

/* 注册一个 JM，配好速度环。JM 驱动只管通信，方向、速度环、限流都在这个文件里做。 */
static HAL_StatusTypeDef Chassis_WheelInit(ChassisWheel_t *wheel, JM_Manager_t *manager,
                                           uint8_t node_id, int8_t direction)
{
    wheel->direction = direction;
    PID_Init(&wheel->speed_pid, CHASSIS_SPEED_KP, CHASSIS_SPEED_KI, CHASSIS_SPEED_KD,
             -CHASSIS_CURRENT_LIMIT_A, CHASSIS_CURRENT_LIMIT_A,
             -CHASSIS_SPEED_I_LIMIT_A, CHASSIS_SPEED_I_LIMIT_A);

    /* 节点号不在 1~63、和已注册的重复、manager 为 NULL 时注册函数会报错。
       注册会清空 motor：enable 为 0，不出力，Chassis_Update 按模式给电流 */
    return JM_Register(manager, &wheel->motor, node_id);
}

/*初始化各种电机*/
HAL_StatusTypeDef Infantry_Chassis_Init(JM_Manager_t *manager)
{
    /* 任一个注册失败就停下返回，robot.c 会进 Error_Handler */
    if ((Chassis_WheelInit(&chassis_wheels[CHASSIS_FL], manager, CHASSIS_FL_NODE_ID, CHASSIS_FL_DIRECTION) != HAL_OK) ||
        (Chassis_WheelInit(&chassis_wheels[CHASSIS_FR], manager, CHASSIS_FR_NODE_ID, CHASSIS_FR_DIRECTION) != HAL_OK) ||
        (Chassis_WheelInit(&chassis_wheels[CHASSIS_BR], manager, CHASSIS_BR_NODE_ID, CHASSIS_BR_DIRECTION) != HAL_OK) ||
        (Chassis_WheelInit(&chassis_wheels[CHASSIS_BL], manager, CHASSIS_BL_NODE_ID, CHASSIS_BL_DIRECTION) != HAL_OK))
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

/* 功率模型：P = P0 + Σ(KT·I·ω + K2·I² + K1·|ω|)。返回 0~1，4 个电流都乘它，合力方向不变。
   电流乘 s 以后机械功率乘 s、发热乘 s²、K1 和 P0 两项不变，所以 总功率 − 上限 = a·s² + b·s + c，解它等于 0 的 s */
static float Chassis_PowerScale(float power_max_w)
{
    float a = 0.0f;
    float b = 0.0f;
    float c = CHASSIS_POWER_P0_W - power_max_w;

    for (uint8_t i = 0U; i < CHASSIS_MOTOR_NUM; i++)
    {
        float I = chassis_wheels[i].speed_pid.out;
        float w = chassis_wheels[i].speed_pid.actual;   /* 和 out 同为逻辑方向；motor.velocity_rad_s 是电机自己的方向 */
        a += CHASSIS_POWER_K2 * I * I;
        b += CHASSIS_POWER_KT * I * w;                  /* 带符号：刹车时为负，往回送电 */
        c += CHASSIS_POWER_K1 * fabsf(w);
    }

    if ((a + b + c) <= 0.0f)
    {
        return 1.0f;    /* 没超 */
    }
    if (c >= 0.0f)
    {
        return 0.0f;    /* 电流全为 0 也超 */
    }
    return (-b + sqrtf(b * b - 4.0f * a * c)) / (2.0f * a);    /* 到这里 a > 0、c < 0，两根一正一负，取正的，在 0~1 之间 */
}

/*每1ms调用一次，给底盘设置速度命令*/
void Chassis_SetCmd(const ChassisCmd_t *cmd)
{
    if (cmd == NULL)
    {
        return;
    }

    chassis_cmd = *cmd;
    if ((chassis_cmd.mode != CHASSIS_MODE_NO_FOLLOW) &&
        (chassis_cmd.mode != CHASSIS_MODE_FOLLOW) &&
        (chassis_cmd.mode != CHASSIS_MODE_SPIN))
    {
        chassis_cmd.mode = CHASSIS_MODE_RELAX;    /* 非法值一律当无力 */
    }
}

/*根据命令更新模式，如果命令超过一定时间未更新就一律为RELAX模式，先判断电机是否有掉线的，如果有就置故障位，不要每次都设置模式*/
static void Chassis_ModeUpdate(uint32_t now_tick)
{
    ChassisMode_e mode = chassis_cmd.mode;
    uint8_t online = 1U;

    for (uint8_t i = 0U; i < CHASSIS_MOTOR_NUM; i++)
    {
        /* 离线：100 ms 没反馈，或者报了故障、多圈位置没建立 */
        if (JM_IsOnline(&chassis_wheels[i].motor, now_tick, CHASSIS_OFFLINE_TIMEOUT_MS) == 0U)
        {
            online = 0U;
        }
    }

    if (mode == CHASSIS_MODE_RELAX)
    {
        chassis_fault = 0U;
    }
    /*如果电机状态不对就要置故障位，防止底盘出力不对*/
    else if (online == 0U)
    {
        chassis_fault = 1U;     /* 少一个轮子出力，合力方向就不对，4 个都停 */
    }

    if (chassis_fault != 0U)
    {
        mode = CHASSIS_MODE_RELAX;
    }

    /*只有模式更换时才要更新模式*/
    if (mode == chassis_mode)
    {
        return;
    }

    /*底盘电机一共就RELAX，SPEED模式这几个*/
    /* 进 RELAX：斜坡清零，下次从 0 开始加速；不出力在 Chassis_Update 第 5 步。
       从 RELAX 进运动模式：清速度环，不带着上一次的积分出力。运动模式之间切换速度环不动，斜坡接着走。 */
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

/* 斜坡：平移按向量长度限加速度（vx、vy 同比例走，方向不变），wz 单独限。
   必须在坐标变换之前、在云台坐标系里做：小陀螺时底盘坐标系里的速度方向一直在转，变换后再限会把平移拖慢、拖歪。 */
static void Chassis_Ramp(float wz_target_dps)
{
    const float step = CHASSIS_ACCEL_MPS2 * CHASSIS_DT_S;
    const float wz_step = CHASSIS_WZ_ACCEL_DPS2 * CHASSIS_DT_S;
    float dvx = chassis_cmd.vx_mps - chassis_vx_mps;
    float dvy = chassis_cmd.vy_mps - chassis_vy_mps;
    float dv = sqrtf(dvx * dvx + dvy * dvy);

    /*如果速度变化量超过了步长最大值，就要整体限位，否则底盘运动与控制命令不一致*/
    if (dv > step)
    {
        dvx *= step / dv;
        dvy *= step / dv;
    }
    chassis_vx_mps += dvx;
    chassis_vy_mps += dvy;
    /*底盘旋转速度单独限幅*/
    chassis_wz_dps += Math_Clamp(wz_target_dps - chassis_wz_dps, -wz_step, wz_step);
}

/* 逆运动学（全向轮）：底盘坐标系的 vx、vy（m/s）和 wz（度/秒）→ 4 个目标轮速（rad/s），乘方向之前的逻辑方向。 */
static void Chassis_WheelSpeed(float vx, float vy, float wz_dps, float speed[CHASSIS_MOTOR_NUM])
{
    float w = CHASSIS_ROTATE_RADIUS_M * wz_dps * CHASSIS_RAD_PER_DEG;  /* 旋转带来的轮速 = 半径 × 角速度 */
    float max_speed = 0.0f;

    for (uint8_t i = 0U; i < CHASSIS_MOTOR_NUM; i++)
    {
        /* 平移速度投影到驱动方向，加上旋转带来的轮速 */
        speed[i] = (cosf(chassis_wheel_theta[i]) * vx + sinf(chassis_wheel_theta[i]) * vy + w) * CHASSIS_MPS_TO_RAD_S;
        if (fabsf(speed[i]) > max_speed)
        {
            max_speed = fabsf(speed[i]);
        }
    }

    /* 任一个超过上限就 4 个一起等比例缩小，合成运动方向不变（小陀螺加平移时很容易超） */
    if (max_speed > CHASSIS_WHEEL_MAX_RAD_S)
    {
        for (uint8_t i = 0U; i < CHASSIS_MOTOR_NUM; i++)
        {
            speed[i] *= CHASSIS_WHEEL_MAX_RAD_S / max_speed;
        }
    }
}

/*电机的控制逻辑：先更新模式，然后得出转速W,然后根据命令融合底盘轮速*/
void Chassis_Update(uint32_t now_tick)
{
    float wz_target_dps = 0.0f;
    float speed[CHASSIS_MOTOR_NUM];

    /*模式切换*/
    Chassis_ModeUpdate(now_tick);

    if (chassis_mode != CHASSIS_MODE_RELAX)
    {
        /* 1. 底盘自己的目标角速度：不跟随为 0；跟随 = Kp × 云台角（云台在左 → 底盘往左转）；小陀螺定速。
              跟随只用 P：云台角过 ±180° 会跳变，PID.c 的微分对反馈直接求差，会冲一下 */
        if (chassis_mode == CHASSIS_MODE_FOLLOW)
        {
            wz_target_dps = Math_Clamp(CHASSIS_FOLLOW_KP * chassis_cmd.gimbal_yaw_rel_deg,
                                       -CHASSIS_FOLLOW_MAX_DPS, CHASSIS_FOLLOW_MAX_DPS);
        }
        else if (chassis_mode == CHASSIS_MODE_SPIN)
        {
            wz_target_dps = CHASSIS_SPIN_DPS;
        }

        /* 2. 斜坡（在云台坐标系里），否则会让斜坡规划器跟上一个方向不断变化的目标 */
        Chassis_Ramp(wz_target_dps);

        /* 3. 平移从云台坐标系转到底盘坐标系：云台相对底盘转了 theta（逆时针为正），把速度向量也转 theta */
        float theta = chassis_cmd.gimbal_yaw_rel_deg * CHASSIS_RAD_PER_DEG;
        float c = cosf(theta);
        float s = sinf(theta);

        /* 4. 逆运动学 → 目标轮速，存进各轮速度环的 target */
        Chassis_WheelSpeed(chassis_vx_mps * c - chassis_vy_mps * s,
                           chassis_vx_mps * s + chassis_vy_mps * c,
                           chassis_wz_dps, speed);
        for (uint8_t i = 0U; i < CHASSIS_MOTOR_NUM; i++)
        {
            PID_SetTarget(&chassis_wheels[i].speed_pid, speed[i]);
        }
    }

    /* 5. 速度环：方向 × 反馈 → PID（输出限在限流内）→ 方向 × 输出 × 功率系数，下一次轮到这个电机时发出去。
          方向两边都乘：填错只是这个轮子反着转；只乘一边就成了正反馈，一直加速到限流。
          RELAX（包括掉线锁住）时不算、不出力：驱动先发一次 DISABLE 关桥，之后只问反馈 */
    for (uint8_t i = 0U; i < CHASSIS_MOTOR_NUM; i++)
    {
        ChassisWheel_t *wheel = &chassis_wheels[i];

        if (chassis_mode == CHASSIS_MODE_RELAX)
        {
            JM_SetCurrent(&wheel->motor, 0U, 0.0f);
        }
        else
        {
            /*先用PID计算出目标电流，然后功率限制，再发给电机*/
            PID_Calculate(&wheel->speed_pid,(float)wheel->direction * wheel->motor.velocity_rad_s, CHASSIS_DT_S);
        }
    }
    /*返回功率限制系数*/
    float k = Chassis_PowerScale(CHASSIS_POWER_MAX_W);

    for (uint8_t i = 0U; i < CHASSIS_MOTOR_NUM; i++)
    {
        ChassisWheel_t *wheel = &chassis_wheels[i];

        if (chassis_mode != CHASSIS_MODE_RELAX)
        {
            JM_SetCurrent(&wheel->motor, 1U, (float)wheel->direction * wheel->speed_pid.out * k);
        }
    }
}
