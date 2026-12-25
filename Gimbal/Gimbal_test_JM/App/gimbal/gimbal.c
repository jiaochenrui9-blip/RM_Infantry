#include "gimbal.h"

#include <math.h>
#include <string.h>

#include "gimbal_config.h"
#include "PID.h"
#include "user_math.h"

#define GIMBAL_DT_S                  0.001f    /* Gimbal_Update 的调用周期 */
#define GIMBAL_OFFLINE_TIMEOUT_MS    100U
#define GIMBAL_DEG_PER_RAD           57.2957795f
#define GIMBAL_RAD_PER_DEG           0.0174532925f
#define GIMBAL_KT_NM_PER_A           0.81f     /* 输出轴每安培力矩：RS02 + 7.75:1 行星（YH-JM-6012 预设 Kt 0.105 × 7.75） */

/* 一个轴。yaw、pitch 数据形状相同，用同一套函数处理。 */
typedef struct
{
    JM_Motor_t motor;           /* 反馈在 CAN 接收中断里写进来；驱动用电机自己的方向 */
    int8_t direction;           /* 1 或 -1：读反馈、发电流时在这里乘（JM 驱动不管方向） */
    float zero_rad;             /* 中值 */
    float min_deg;              /* 软限位（编码器角，两个模式都按它限） */
    float max_deg;
    float inertia_kgm2;         /* 转动惯量，加速度前馈用；0 就是不加 */
    PID_t angle_pid;            /* 角度环：deg → 角速度，输出 angle_pid.out，加上前馈才是目标角速度 */
    PID_t speed_pid;            /* 速度环：目标角速度看 speed_pid.target，输出电流 speed_pid.out */
    float angle_deg;            /* 编码器角，相对中值 */
    float rate_dps;             /* 电机角速度（相对底盘） */
    float target_deg;           /* 经过限位和斜坡的目标，在本模式的坐标系里（IMU 模式下 yaw 是对地的角，pitch 还是编码器角） */
    float ramp_dps;             /* 目标的角速度（斜坡速度），同一个坐标系；速度前馈按它给 */
} GimbalAxis_t;

/* 调试器里 watch 这几个变量 */
static GimbalAxis_t gimbal_yaw;
static GimbalAxis_t gimbal_pitch;
static float gimbal_chassis_rate_dps;      /* 底盘自转的角速度，低通过的；只在模式 2 里更新（Gimbal_YawRateFeedback） */
static GimbalCmd_t gimbal_cmd;
static InsFeedback_t gimbal_imu;    /* Gimbal_SetImu 拷进来的 IMU 数据；初值全 0，即 valid = 0 */
static GimbalMode_e gimbal_mode;
static uint8_t gimbal_fault;        /* 闭环时电机掉线或 IMU 失效 → 锁在 RELAX，指令给一次 RELAX 才解除 */
static uint8_t gimbal_online;       /* 这一周期 yaw、pitch 两个电机都在线 */

/* 不属于某个轴、某个 PID 的参数，含义见 gimbal_config.h。用变量存是为了在线调（文件末尾的参数表），
   断电、复位后回到宏里的值 */
static float gimbal_ramp_deg_per_ms = GIMBAL_RAMP_DEG_PER_MS;
static float gimbal_ramp_accel_dps2 = GIMBAL_RAMP_ACCEL_DPS2;
static float gimbal_speed_ff_ratio = GIMBAL_SPEED_FF_RATIO;
static float gimbal_yaw_friction_ff = GIMBAL_YAW_FRICTION_FF;
static float gimbal_yaw_viscous_ff = GIMBAL_YAW_VISCOUS_FF;
static float gimbal_yaw_friction_band_dps = GIMBAL_YAW_FRICTION_BAND_DPS;
static float gimbal_pitch_gravity_ff = GIMBAL_PITCH_GRAVITY_FF;
static float gimbal_pitch_friction_ff = GIMBAL_PITCH_FRICTION_FF;
static float gimbal_pitch_friction_band_dps = GIMBAL_PITCH_FRICTION_BAND_DPS;

/* 模式 2 下 yaw 速度环的反馈（对地角速度，°/s）：电机转速 + 底盘自转。
   底盘自转 = IMU 角速度 − 电机转速，过一阶低通：慢的部分跟 IMU，快的部分跟电机转速。
   电机测速和出力在 33 Hz 弹性的同一侧，快的部分用它，速度环增益能比直接用 IMU 角速度时加得大。
   每 1 ms 调一次，k = 1 ms / 时间常数。 */
static float Gimbal_YawRateFeedback(void)
{
    gimbal_chassis_rate_dps = Math_LowPass(gimbal_chassis_rate_dps, gimbal_imu.yaw_rate_dps - gimbal_yaw.rate_dps,
                                           1.0f / GIMBAL_YAW_CHASSIS_TAU_MS);
    return gimbal_yaw.rate_dps + gimbal_chassis_rate_dps;
}

static HAL_StatusTypeDef Gimbal_AxisInit(GimbalAxis_t *axis, JM_Manager_t *bus,
                                         uint8_t can_id, int8_t direction, float zero_rad,
                                         float min_deg, float max_deg, float inertia_kgm2)
{
    memset(axis, 0, sizeof(*axis));
    axis->direction = direction;
    axis->zero_rad = zero_rad;
    axis->min_deg = min_deg;
    axis->max_deg = max_deg;
    axis->inertia_kgm2 = inertia_kgm2;

    /* 节点号不在 1~63、和已注册的重复、这一路注册满了，注册函数都会返回 HAL_ERROR。
       关桥（DISABLE）、问反馈和状态都在驱动里，串级 PID 在本文件里算。 */
    return JM_Register(bus, &axis->motor, can_id);
}

/* 读电机反馈：驱动在接收中断里把最新一帧写进 motor，这里每周期直接读。
   电机不回话时停在最后一帧的值，掉线由 Gimbal_Update 里的 JM_IsOnline 判断。 */
static void Gimbal_AxisRead(GimbalAxis_t *axis)
{
    /* 角度 → 相对中值（-180~180）。JM 的角度是输出轴连续多圈的（不循环），零点是标零时的位置；
       上电时靠双编码器定出圈数，没定出时 JM_IsOnline 返回 0，云台进不了闭环。
       差值折到 ±180°，多转的整圈就没了。 */
    axis->angle_deg = (float)axis->direction *
                      Math_WrapDeg180((axis->motor.position_rad - axis->zero_rad) * GIMBAL_DEG_PER_RAD);
    axis->rate_dps = (float)axis->direction * axis->motor.velocity_rad_s * GIMBAL_DEG_PER_RAD;
}

/* 一个轴的控制：目标限位 → 梯形斜坡 → 串级 PID（带速度、加速度前馈），返回电流。
   fb_deg、fb_dps 是本模式的反馈：编码器角和电机转速，IMU 模式下的 yaw 传 IMU 的对地角和 Gimbal_YawRateFeedback()。
   机械限位是相对底盘的，所以目标先换到编码器系里限位、走斜坡，再换回本模式的坐标系。 */
static float Gimbal_AxisControl(GimbalAxis_t *axis, float cmd_deg, float fb_deg, float fb_dps)
{
    /* 本模式坐标系比编码器系多出来的角，反馈是编码器角时为 0 */
    float offset = Math_WrapDeg180(fb_deg - axis->angle_deg);
    /* 现在的目标先拉回限位内：底盘转得比斜坡快时，目标也不会被带到限位外 */
    float cur = Math_Clamp(Math_WrapDeg180(axis->target_deg - offset), axis->min_deg, axis->max_deg);
    float goal = Math_Clamp(Math_WrapDeg180(cmd_deg - offset), axis->min_deg, axis->max_deg);
    float diff = goal - cur;
    const float accel_step = gimbal_ramp_accel_dps2 * GIMBAL_DT_S;    /* 斜坡速度每周期最多变多少，°/s */
    const float last_ramp_dps = axis->ramp_dps;
    float ramp_speed;
    float error;
    float ff_dps;
    float speed_target_dps;

    /* 不限位的轴按最短方向走；有限位的轴不能跨过 ±180° 绕到背面去 */
    if ((axis->max_deg - axis->min_deg) >= 360.0f)
    {
        diff = Math_WrapDeg180(diff);
    }

    /* 梯形斜坡。ramp_speed 是这一周期斜坡速度的大小，方向总是朝 goal，取三个上限里最小的：
       1. 比上一周期最多快 accel_step，起步就是按最大加速度加速；
       2. 最大速度；
       3. 刹车：以后每周期减 accel_step、正好停在 goal 上的速度。从 n × accel_step 减到 0 要 n 个周期，
          走 accel_step × dt × n(n+1)/2，让它等于 |diff| 解出 n。dt → 0 时就是 √(2 × 加速度 × |diff|)，
          用离散的解，最后几个周期才不会减得比最大加速度猛。
       指令掉头（diff 和上一周期的速度反号）时速度从 0 重新加，指令突然近到刹不住时直接压到刹车速度：
       这两种情况速度会突变，换来目标只在 cur 和 goal 之间走，不会走过指令，也就出不了限位。 */
    ramp_speed = (axis->ramp_dps * diff > 0.0f) ? fabsf(axis->ramp_dps) : 0.0f;
    ramp_speed = fminf(ramp_speed + accel_step,
                       fminf(gimbal_ramp_deg_per_ms / GIMBAL_DT_S,
                             accel_step * (sqrtf(0.25f + 2.0f * fabsf(diff) / (accel_step * GIMBAL_DT_S)) - 0.5f)));
    /* 这一周期走不到 goal 就按 ramp_speed 走，走得到就停在 goal 上（下一周期 diff = 0，速度归 0） */
    if (ramp_speed * GIMBAL_DT_S < fabsf(diff))
    {
        diff = copysignf(ramp_speed * GIMBAL_DT_S, diff);
    }
    axis->ramp_dps = diff / GIMBAL_DT_S;
    /* 底盘转、指令不变时，goal − cur 里的 offset 抵消，diff = 0，云台对地不动 */
    axis->target_deg = Math_WrapDeg180(cur + diff + offset);

    /* 速度前馈：目标的角速度直接给速度环。
       没有它，角度环只能靠误差产生这个速度，斜坡时会一直落后“斜坡速度 / 角度环 Kp”度。 */
    ff_dps = gimbal_speed_ff_ratio * axis->ramp_dps;

    /* 误差先折到 ±180°，再把 PID 目标写成“反馈 + 误差”，跨 ±180° 时误差不会算成 350° */
    error = Math_WrapDeg180(axis->target_deg - fb_deg);
    PID_SetTarget(&axis->angle_pid, fb_deg + error);
    /* 加上前馈以后再按角度环自己的输出限幅（角速度限幅）限一次 */
    speed_target_dps = Math_Clamp(PID_Calculate(&axis->angle_pid, fb_deg, GIMBAL_DT_S) + ff_dps,
                                  axis->angle_pid.outMin, axis->angle_pid.outMax);
    PID_SetTarget(&axis->speed_pid, speed_target_dps);
    /* 加速度前馈：J × 斜坡这一周期的角加速度 / Kt，就是云台跟着斜坡加速、减速要的电流，速度环不用靠误差去产生它。
       加在速度环外面，不进积分。斜坡速度突变的那一周期（指令掉头、突然近到刹不住）算出来很大，
       被 Gimbal_AxisOutput 的电流限幅截住，只有 1 ms，那时速度环本来也顶在限幅上。 */
    return PID_Calculate(&axis->speed_pid, fb_dps, GIMBAL_DT_S) +
           axis->inertia_kgm2 * (axis->ramp_dps - last_ramp_dps) / GIMBAL_DT_S * GIMBAL_RAD_PER_DEG /
               GIMBAL_KT_NM_PER_A;
}

static void Gimbal_AxisOutput(GimbalAxis_t *axis, float current)
{
    /* 加上前馈以后再按速度环自己的输出限幅（电流限幅）限一次 */
    current = Math_Clamp(current, axis->speed_pid.outMin, axis->speed_pid.outMax);
    /* RELAX 时驱动发 DISABLE 关桥、真的没力；进闭环时下一帧就是电流指令。
       原生固件没有指令超时：调试器暂停、程序卡死、CAN 断了，电机一直保持最后一条电流（见 jm.h 开头）。 */
    JM_SetCurrent(&axis->motor, (gimbal_mode != GIMBAL_MODE_RELAX) ? 1U : 0U,
                  (float)axis->direction * current);
}

/* 根据指令、电机在线和 IMU 有效决定实际模式。模式变了，目标从新模式下的当前角、斜坡速度从 0 开始，避免一切换就猛甩。 */
static void Gimbal_UpdateMode(uint8_t online)
{
    GimbalMode_e mode = gimbal_cmd.mode;

    if (mode == GIMBAL_MODE_RELAX)
    {
        gimbal_fault = 0U;
    }
    else if ((online == 0U) || ((mode == GIMBAL_MODE_IMU) && (gimbal_imu.valid == 0U)))
    {
        gimbal_fault = 1U;
    }

    if (gimbal_fault != 0U)
    {
        mode = GIMBAL_MODE_RELAX;
    }

    if (mode != gimbal_mode)
    {
        /* 角度环的反馈换了坐标系（yaw 的编码器角和 IMU 角可能差上百度），要清，不然微分项会冲一下。
           速度环只在从 RELAX 进闭环时清：它的积分抵消的是重力、摩擦，和坐标系无关，
           ENCODER ↔ IMU 时清掉的话，pitch 靠积分扛重力时会往下掉。 */
        PID_Reset(&gimbal_yaw.angle_pid);
        PID_Reset(&gimbal_pitch.angle_pid);
        if (gimbal_mode == GIMBAL_MODE_RELAX)
        {
            PID_Reset(&gimbal_yaw.speed_pid);
            PID_Reset(&gimbal_pitch.speed_pid);
        }

        /* 模式 2：yaw 走 IMU 对地角，pitch 走编码器角（同位闭环，避开传动主路 15 Hz 弹性模态） */
        if (mode == GIMBAL_MODE_IMU)
        {
            gimbal_yaw.target_deg = gimbal_imu.yaw_deg;
            /* 低通从现在的差值开始：小陀螺里退出、底盘停了再进来，留着上次的值云台会猛甩一下 */
            gimbal_chassis_rate_dps = gimbal_imu.yaw_rate_dps - gimbal_yaw.rate_dps;
            gimbal_pitch.target_deg = gimbal_pitch.angle_deg;
        }
        else
        {
            gimbal_yaw.target_deg = gimbal_yaw.angle_deg;
            gimbal_pitch.target_deg = gimbal_pitch.angle_deg;
        }
        gimbal_yaw.ramp_dps = 0.0f;
        gimbal_pitch.ramp_dps = 0.0f;
        gimbal_mode = mode;
    }
}

HAL_StatusTypeDef Gimbal_Init(JM_Manager_t *yaw_bus, JM_Manager_t *pitch_bus)
{
    HAL_StatusTypeDef status;

    if ((yaw_bus == NULL) || (pitch_bus == NULL))
    {
        return HAL_ERROR;
    }

    status = Gimbal_AxisInit(&gimbal_yaw, yaw_bus, GIMBAL_YAW_CAN_ID, GIMBAL_YAW_DIRECTION,
                             GIMBAL_YAW_ZERO_RAD, GIMBAL_YAW_MIN_DEG, GIMBAL_YAW_MAX_DEG, GIMBAL_YAW_INERTIA_KGM2);
    if (status != HAL_OK)
    {
        return status;
    }
    status = Gimbal_AxisInit(&gimbal_pitch, pitch_bus, GIMBAL_PITCH_CAN_ID, GIMBAL_PITCH_DIRECTION,
                             GIMBAL_PITCH_ZERO_RAD, GIMBAL_PITCH_MIN_DEG, GIMBAL_PITCH_MAX_DEG,
                             GIMBAL_PITCH_INERTIA_KGM2);
    if (status != HAL_OK)
    {
        return status;
    }

    /* 输出限幅：角度环限最大角速度，速度环限电流；积分项最多可以用满输出。 */
    PID_Init(&gimbal_yaw.angle_pid, GIMBAL_YAW_ANGLE_KP, GIMBAL_YAW_ANGLE_KI, GIMBAL_YAW_ANGLE_KD,
             -GIMBAL_SPEED_LIMIT_DPS, GIMBAL_SPEED_LIMIT_DPS, -GIMBAL_SPEED_LIMIT_DPS, GIMBAL_SPEED_LIMIT_DPS);
    PID_Init(&gimbal_yaw.speed_pid, GIMBAL_YAW_SPEED_KP, GIMBAL_YAW_SPEED_KI, GIMBAL_YAW_SPEED_KD,
             -GIMBAL_CURRENT_LIMIT, GIMBAL_CURRENT_LIMIT, -GIMBAL_CURRENT_LIMIT, GIMBAL_CURRENT_LIMIT);
    PID_Init(&gimbal_pitch.angle_pid, GIMBAL_PITCH_ANGLE_KP, GIMBAL_PITCH_ANGLE_KI, GIMBAL_PITCH_ANGLE_KD,
             -GIMBAL_SPEED_LIMIT_DPS, GIMBAL_SPEED_LIMIT_DPS, -GIMBAL_SPEED_LIMIT_DPS, GIMBAL_SPEED_LIMIT_DPS);
    PID_Init(&gimbal_pitch.speed_pid, GIMBAL_PITCH_SPEED_KP, GIMBAL_PITCH_SPEED_KI, GIMBAL_PITCH_SPEED_KD,
             -GIMBAL_CURRENT_LIMIT, GIMBAL_CURRENT_LIMIT, -GIMBAL_CURRENT_LIMIT, GIMBAL_CURRENT_LIMIT);

    gimbal_cmd.mode = GIMBAL_MODE_RELAX;
    gimbal_mode = GIMBAL_MODE_RELAX;
    gimbal_fault = 0U;
    gimbal_online = 0U;
    return HAL_OK;
}

void Gimbal_SetImu(const InsFeedback_t *imu)
{
    if (imu == NULL)
    {
        return;
    }

    gimbal_imu = *imu;
}

void Gimbal_SetCmd(const GimbalCmd_t *cmd)
{
    if (cmd == NULL)
    {
        return;
    }

    gimbal_cmd = *cmd;
    if ((gimbal_cmd.mode != GIMBAL_MODE_ENCODER) && (gimbal_cmd.mode != GIMBAL_MODE_IMU))
    {
        gimbal_cmd.mode = GIMBAL_MODE_RELAX;    /* 非法值一律当无力 */
    }
}

void Gimbal_Update(uint32_t now_tick)
{
    float yaw_current = 0.0f;
    float pitch_current = 0.0f;

    Gimbal_AxisRead(&gimbal_yaw);
    Gimbal_AxisRead(&gimbal_pitch);
    /* 在线：100 ms 内回过反馈、没有故障（过温、过流、欠压、编码器等，见 jm.h）、多圈位置已建立。
       yaw、pitch 都在线才算：一个掉线整个云台无力 */
    gimbal_online = ((JM_IsOnline(&gimbal_yaw.motor, now_tick, GIMBAL_OFFLINE_TIMEOUT_MS) != 0U) &&
                     (JM_IsOnline(&gimbal_pitch.motor, now_tick, GIMBAL_OFFLINE_TIMEOUT_MS) != 0U)) ? 1U : 0U;
    Gimbal_UpdateMode(gimbal_online);

    /* 编码器模式两轴都用编码器；IMU 模式 yaw 的角度环用 IMU 对地角、速度环用 Gimbal_YawRateFeedback（扛底盘转弯/小陀螺），
       pitch 仍用编码器角和电机转速（同位闭环，避开 15 Hz 传动弹性且 3v3 平地无坡）。 */
    if (gimbal_mode == GIMBAL_MODE_ENCODER)
    {
        yaw_current = Gimbal_AxisControl(&gimbal_yaw, gimbal_cmd.yaw_deg,
                                         gimbal_yaw.angle_deg, gimbal_yaw.rate_dps);
        pitch_current = Gimbal_AxisControl(&gimbal_pitch, gimbal_cmd.pitch_deg,
                                           gimbal_pitch.angle_deg, gimbal_pitch.rate_dps);
    }
    else if (gimbal_mode == GIMBAL_MODE_IMU)
    {
        yaw_current = Gimbal_AxisControl(&gimbal_yaw, gimbal_cmd.yaw_deg,
                                         gimbal_imu.yaw_deg, Gimbal_YawRateFeedback());
        pitch_current = Gimbal_AxisControl(&gimbal_pitch, gimbal_cmd.pitch_deg,
                                           gimbal_pitch.angle_deg, gimbal_pitch.rate_dps);
    }

    /* 前馈，两个闭环模式都加。
       yaw 摩擦：跟着电机相对底盘的转速走，IMU 模式下也用 rate_dps（相对底盘），不用 IMU 的对地角速度。
       pitch 重力：重力矩随 cos(pitch) 变化，用编码器 pitch。
       pitch 摩擦：按斜坡速度 ramp_dps 给纯开环库仑前馈，起步时先垫上大部分动摩擦，静止归 0 且不激发弹性共振。 */
    if (gimbal_mode != GIMBAL_MODE_RELAX)
    {
        yaw_current += gimbal_yaw_friction_ff *
                           Math_Clamp(gimbal_yaw.rate_dps / gimbal_yaw_friction_band_dps, -1.0f, 1.0f) +
                       gimbal_yaw_viscous_ff * gimbal_yaw.rate_dps;
        pitch_current += gimbal_pitch_gravity_ff * cosf(gimbal_pitch.angle_deg * GIMBAL_RAD_PER_DEG) +
                         gimbal_pitch_friction_ff *
                             Math_Clamp(gimbal_pitch.ramp_dps / gimbal_pitch_friction_band_dps, -1.0f, 1.0f);
    }

    /* RELAX 时两个电流都是 0，电机也被停止 */
    Gimbal_AxisOutput(&gimbal_yaw, yaw_current);
    Gimbal_AxisOutput(&gimbal_pitch, pitch_current);
}

void Gimbal_GetFeedback(GimbalFeedback_t *feedback)
{
    if (feedback == NULL)
    {
        return;
    }

    feedback->mode = gimbal_mode;
    feedback->online = gimbal_online;
    feedback->yaw_rel_deg = gimbal_yaw.angle_deg;
    feedback->pitch_rel_deg = gimbal_pitch.angle_deg;
    feedback->yaw_imu_deg = gimbal_imu.yaw_deg;
    feedback->pitch_imu_deg = gimbal_imu.pitch_deg;
}

/* ---- 在线调参：参数表和波形 ---- */

typedef struct
{
    uint16_t id;            /* 和上位机 RM-Tuner 的 params.py 是同一张表，范围也一样 */
    float *value;           /* 控制算法用的就是这一份 */
    float def;              /* gimbal_config.h 里的值，恢复默认用 */
    float min;
    float max;
    uint8_t relax_only;     /* 1：只许无力时改。中值一改反馈角就跳，软限位一改目标会被直接拉回限位内，都不经过斜坡 */
} GimbalParam_t;

/* 电流、角速度限幅两个轴共用一个参数，表里指的是 yaw 的那份，其余几处由 Gimbal_SyncLimits 抄过去 */
static const GimbalParam_t gimbal_params[] = {
    {0x0101U, &gimbal_yaw.angle_pid.Kp, GIMBAL_YAW_ANGLE_KP, 0.0f, 40.0f, 0U},
    {0x0102U, &gimbal_yaw.angle_pid.Ki, GIMBAL_YAW_ANGLE_KI, 0.0f, 10.0f, 0U},
    {0x0103U, &gimbal_yaw.angle_pid.Kd, GIMBAL_YAW_ANGLE_KD, 0.0f, 5.0f, 0U},
    {0x0104U, &gimbal_yaw.speed_pid.Kp, GIMBAL_YAW_SPEED_KP, 0.0f, 0.1f, 0U},
    {0x0105U, &gimbal_yaw.speed_pid.Ki, GIMBAL_YAW_SPEED_KI, 0.0f, 2.0f, 0U},
    {0x0106U, &gimbal_yaw.speed_pid.Kd, GIMBAL_YAW_SPEED_KD, 0.0f, 0.01f, 0U},
    {0x0107U, &gimbal_yaw.inertia_kgm2, GIMBAL_YAW_INERTIA_KGM2, 0.0f, 0.15f, 0U},
    {0x0108U, &gimbal_yaw_friction_ff, GIMBAL_YAW_FRICTION_FF, 0.0f, 0.5f, 0U},
    {0x0109U, &gimbal_yaw_viscous_ff, GIMBAL_YAW_VISCOUS_FF, 0.0f, 0.02f, 0U},
    {0x010AU, &gimbal_yaw_friction_band_dps, GIMBAL_YAW_FRICTION_BAND_DPS, 1.0f, 50.0f, 0U},
    {0x010BU, &gimbal_yaw.zero_rad, GIMBAL_YAW_ZERO_RAD, -3.1416f, 3.1416f, 1U},
    {0x010CU, &gimbal_yaw.min_deg, GIMBAL_YAW_MIN_DEG, -180.0f, 0.0f, 1U},
    {0x010DU, &gimbal_yaw.max_deg, GIMBAL_YAW_MAX_DEG, 0.0f, 180.0f, 1U},

    {0x0201U, &gimbal_pitch.angle_pid.Kp, GIMBAL_PITCH_ANGLE_KP, 0.0f, 30.0f, 0U},
    {0x0202U, &gimbal_pitch.angle_pid.Ki, GIMBAL_PITCH_ANGLE_KI, 0.0f, 10.0f, 0U},
    {0x0203U, &gimbal_pitch.angle_pid.Kd, GIMBAL_PITCH_ANGLE_KD, 0.0f, 5.0f, 0U},
    {0x0204U, &gimbal_pitch.speed_pid.Kp, GIMBAL_PITCH_SPEED_KP, 0.0f, 0.08f, 0U},
    {0x0205U, &gimbal_pitch.speed_pid.Ki, GIMBAL_PITCH_SPEED_KI, 0.0f, 1.5f, 0U},
    {0x0206U, &gimbal_pitch.speed_pid.Kd, GIMBAL_PITCH_SPEED_KD, 0.0f, 0.01f, 0U},
    {0x0207U, &gimbal_pitch_gravity_ff, GIMBAL_PITCH_GRAVITY_FF, -1.5f, 1.5f, 0U},
    {0x0208U, &gimbal_pitch.inertia_kgm2, GIMBAL_PITCH_INERTIA_KGM2, 0.0f, 0.1f, 0U},
    {0x0209U, &gimbal_pitch.zero_rad, GIMBAL_PITCH_ZERO_RAD, -3.1416f, 3.1416f, 1U},
    {0x020AU, &gimbal_pitch.min_deg, GIMBAL_PITCH_MIN_DEG, -60.0f, 0.0f, 1U},
    {0x020BU, &gimbal_pitch.max_deg, GIMBAL_PITCH_MAX_DEG, 0.0f, 60.0f, 1U},
    {0x020CU, &gimbal_pitch_friction_ff, GIMBAL_PITCH_FRICTION_FF, 0.0f, 0.5f, 0U},
    {0x020DU, &gimbal_pitch_friction_band_dps, GIMBAL_PITCH_FRICTION_BAND_DPS, 1.0f, 200.0f, 0U},

    {0x0301U, &gimbal_yaw.speed_pid.outMax, GIMBAL_CURRENT_LIMIT, 0.2f, 5.5f, 0U},
    {0x0302U, &gimbal_yaw.angle_pid.outMax, GIMBAL_SPEED_LIMIT_DPS, 30.0f, 720.0f, 0U},
    {0x0303U, &gimbal_ramp_deg_per_ms, GIMBAL_RAMP_DEG_PER_MS, 0.01f, 1.0f, 0U},
    {0x0304U, &gimbal_ramp_accel_dps2, GIMBAL_RAMP_ACCEL_DPS2, 100.0f, 5000.0f, 0U},
    {0x0305U, &gimbal_speed_ff_ratio, GIMBAL_SPEED_FF_RATIO, 0.0f, 1.5f, 0U},
};
#define GIMBAL_PARAM_COUNT  (sizeof(gimbal_params) / sizeof(gimbal_params[0]))

static void Gimbal_SetPidLimit(PID_t *pid, float limit)
{
    pid->outMax = limit;
    pid->outMin = -limit;
    pid->integralMax = limit;
    pid->integralMin = -limit;
}

static void Gimbal_SyncLimits(void)
{
    Gimbal_SetPidLimit(&gimbal_yaw.angle_pid, gimbal_yaw.angle_pid.outMax);
    Gimbal_SetPidLimit(&gimbal_pitch.angle_pid, gimbal_yaw.angle_pid.outMax);
    Gimbal_SetPidLimit(&gimbal_yaw.speed_pid, gimbal_yaw.speed_pid.outMax);
    Gimbal_SetPidLimit(&gimbal_pitch.speed_pid, gimbal_yaw.speed_pid.outMax);
}

uint8_t Gimbal_GetParam(uint8_t index, uint16_t *id, float *value)
{
    if (index >= GIMBAL_PARAM_COUNT)
    {
        return 0U;
    }

    *id = gimbal_params[index].id;
    *value = *gimbal_params[index].value;
    return 1U;
}

HAL_StatusTypeDef Gimbal_SetParam(uint8_t index, float value)
{
    PID_t *const pids[] = {&gimbal_yaw.angle_pid, &gimbal_yaw.speed_pid,
                           &gimbal_pitch.angle_pid, &gimbal_pitch.speed_pid};
    const GimbalParam_t *param;

    if (index >= GIMBAL_PARAM_COUNT)
    {
        return HAL_ERROR;
    }
    param = &gimbal_params[index];
    /* 写成“在范围内”再取反：value 是 NaN 时两个比较都不成立，也会被挡住 */
    if (!((value >= param->min) && (value <= param->max)))
    {
        return HAL_ERROR;
    }
    if ((param->relax_only != 0U) && (gimbal_mode != GIMBAL_MODE_RELAX))
    {
        return HAL_BUSY;
    }

    /* PID 存的是误差积分，输出时才乘 Ki：改 Ki 时把积分反着缩放，I 项（电流）不跳。
       Ki 原来是 0 时积分也在攒，乘 0 正好清掉，不会一下顶到限幅 */
    for (uint8_t i = 0U; i < (sizeof(pids) / sizeof(pids[0])); i++)
    {
        if (param->value == &pids[i]->Ki)
        {
            pids[i]->integral = (value > 0.0f) ? (pids[i]->integral * pids[i]->Ki / value) : 0.0f;
        }
    }
    *param->value = value;
    Gimbal_SyncLimits();
    return HAL_OK;
}

HAL_StatusTypeDef Gimbal_ResetParams(void)
{
    if (gimbal_mode != GIMBAL_MODE_RELAX)
    {
        return HAL_BUSY;
    }

    for (uint8_t i = 0U; i < GIMBAL_PARAM_COUNT; i++)
    {
        *gimbal_params[i].value = gimbal_params[i].def;
    }
    Gimbal_SyncLimits();
    return HAL_OK;
}

void Gimbal_GetWave(uint8_t axis_index, float ch[8])
{
    const GimbalAxis_t *axis = (axis_index == 0U) ? &gimbal_yaw : &gimbal_pitch;
    const float cmd_deg = (axis_index == 0U) ? gimbal_cmd.yaw_deg : gimbal_cmd.pitch_deg;

    memset(ch, 0, 8U * sizeof(ch[0]));
    if (gimbal_mode == GIMBAL_MODE_RELAX)
    {
        /* 无力时没有指令、目标，三条角度都给编码器角；电流都是 0 */
        ch[0] = axis->angle_deg;
        ch[1] = axis->angle_deg;
        ch[2] = axis->angle_deg;
        ch[4] = axis->rate_dps;
        return;
    }

    /* 反馈和目标取 PID 里的那份，就是闭环实际用的，哪个模式都对。
       实际角、斜坡目标写成“指令 + 差值”，跨 ±180° 时曲线不断开 */
    ch[0] = cmd_deg;
    ch[1] = cmd_deg + Math_WrapDeg180(axis->angle_pid.actual - cmd_deg);
    ch[2] = cmd_deg + Math_WrapDeg180(axis->target_deg - cmd_deg);
    ch[3] = axis->speed_pid.target;
    ch[4] = axis->speed_pid.actual;
    ch[5] = (float)axis->direction * axis->motor.current_a;     /* 乘回方向，和角度同一个正方向 */
    ch[6] = ch[5] - axis->speed_pid.out;
    ch[7] = axis->speed_pid.Ki * axis->speed_pid.integral;
}
