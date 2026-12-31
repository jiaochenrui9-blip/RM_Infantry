#ifndef GIMBAL_H
#define GIMBAL_H

#include "jm.h"
#include "ins.h"                /* 只用 InsFeedback_t 这个类型，不调 ins 的函数 */

/*
 * 云台模块（编码器 / IMU 定角度）。合并工程时整个 gimbal/ 文件夹直接搬走。
 * JM 版：电机层是 YHorizon-JM 原生协议（直接给 Iq）。和 Gimbal_test_RS05 的 gimbal 比，接口一样，
 * IMU 模式下 pitch 用编码器闭环，pitch 多了摩擦前馈。
 * 模块不关心指令从哪来，只认下面的结构体；IMU 数据由 robot.c 每周期传进来。
 * 角度单位：度。正方向：yaw 俯视逆时针为正，pitch 抬头为正。
 */

typedef enum
{
    GIMBAL_MODE_RELAX = 0,      /* 无力：输出 0。上电默认，电机掉线、IMU 失效时被强制进入 */
    GIMBAL_MODE_ENCODER,        /* 编码器角度闭环：目标角相对底盘正前方 */
    GIMBAL_MODE_IMU             /* yaw 按 IMU 闭环：目标角相对地面，以上电时的朝向为 0；
                                   pitch 和编码器模式一样用编码器角（中值按车在平地上炮管水平标，平地上就是以水平为 0） */
} GimbalMode_e;

typedef struct
{
    GimbalMode_e mode;
    float yaw_deg;              /* 目标角，坐标系跟着 mode 走 */
    float pitch_deg;
} GimbalCmd_t;

typedef struct
{
    GimbalMode_e mode;          /* 实际模式，可能和指令不同 */
    uint8_t online;             /* yaw、pitch 两个电机都在线，任何模式下都有 */
    float yaw_rel_deg;          /* 编码器角（相对底盘），任何模式下都有，底盘跟随用它 */
    float pitch_rel_deg;
    float yaw_imu_deg;          /* IMU 角（相对地面），指令源切到 IMU 模式时 yaw 用它同步目标 */
    float pitch_imu_deg;
} GimbalFeedback_t;

/* 把两个 JM 注册到对应总线的 manager，必须在 JM_Manager_Start() 之前调用。 */
HAL_StatusTypeDef Gimbal_Init(JM_Manager_t *yaw_bus, JM_Manager_t *pitch_bus);
/* 每 1 ms 在 Gimbal_GetFeedback、Gimbal_Update 之前调，传 INS_GetFeedback 的结果。
   valid 为 0 时不许进 IMU 模式；IMU 模式中变 0 → 无力并锁住，指令给一次 RELAX 才解除。 */
void Gimbal_SetImu(const InsFeedback_t *imu);
/* 底盘板经板间帧发来的自转角速度（°/s，俯视逆时针为正），和 Gimbal_SetImu 一样在 Gimbal_Update 之前调；
   valid 为 0 表示超时没收到。用在 IMU 模式 yaw 的速度环反馈里：
     底盘自转 = Math_LowPass(底盘自转 + 陀螺增量, IMU 角速度 − 电机转速, k)
   valid 时增量 = 这次陀螺 − 上次用的陀螺、时间常数 50 ms；不 valid 时增量 0、时间常数 GIMBAL_YAW_CHASSIS_TAU_MS，
   就是不用底盘陀螺的算法，切换时不跳。重新 valid 的第一拍增量按 0 算。 */
void Gimbal_SetChassisRate(float wz_dps, uint8_t valid);
void Gimbal_SetCmd(const GimbalCmd_t *cmd);
/* 每 1 ms 调一次：读反馈 → 定模式 → 串级 PID → 设置电流。发 CAN 帧由 robot.c 统一做。 */
void Gimbal_Update(uint32_t now_tick);
void Gimbal_GetFeedback(GimbalFeedback_t *feedback);

/* ---- 在线调参用（App/tuner）。改的是内存里的值，断电、复位后回到 gimbal_config.h ---- */

/* 第 index 个可调参数（从 0 数）的 ID 和现在的值；没有这么多个时返回 0 */
uint8_t Gimbal_GetParam(uint8_t index, uint16_t *id, float *value);
/* 改第 index 个参数，下一次 Gimbal_Update 起生效。超出范围返回 HAL_ERROR；
   中值、软限位只许无力时改，闭环时返回 HAL_BUSY。没改成时原来的值不变。 */
HAL_StatusTypeDef Gimbal_SetParam(uint8_t index, float value);
/* 全部恢复成 gimbal_config.h 的值。里面有中值、软限位，闭环时返回 HAL_BUSY */
HAL_StatusTypeDef Gimbal_ResetParams(void);
/* 一个轴（0 yaw，1 pitch）的 8 个波形通道，在 Gimbal_Update 之后调。电流的正方向和角度一致：
   0 指令角  1 实际角  2 斜坡目标角（度，本模式的坐标系；无力时三个都是编码器角）
   3 目标角速度  4 实际角速度（°/s）
   5 输出电流（A，限幅以后、发给电机的）
   6 前馈电流合计（A，输出电流 − 速度环输出：加速度、重力、摩擦前馈加起来；总电流顶到限幅时只剩限幅后的差）
   7 速度环 I 项（A）：匀速或停住时它还剩多少，前馈大致就差多少（停住时混着静摩擦） */
void Gimbal_GetWave(uint8_t axis_index, float ch[8]);

#endif /* GIMBAL_H */
