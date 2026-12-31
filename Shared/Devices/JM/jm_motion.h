#ifndef JM_MOTION_H
#define JM_MOTION_H

#include "main.h"

/*
 * YHorizon-JM 驱动板原生协议驱动，运控版：位置、速度闭环在电机里（4 kHz），主机发增益、目标位置和前馈力矩。
 * 电机算的是 力矩 = Kp × (目标位置 − 实际位置) + Kd × (目标速度 − 实际速度) + 前馈力矩
 * （固件 servo.c 的 Servo_MotionReference）。目标速度固定发 0：帧里一格 0.1 rad/s 太粗，
 * 要速度前馈就把 Kd × 目标角速度 加进前馈力矩。
 *
 * 节点号别用 16：运控指令 ID 是 0x110，和板间帧相同。
 * 直接给电流的版本是 jm.h。问状态、清故障、重发缓存和 ID 区的限制两个版本相同，原因见 jm.h 开头。
 * 同一路 CAN 只用一个版本：各自每次最多发 JM_MOTION_SEND_PER_CALL 帧，F4 只有 3 个发送邮箱。
 *
 * 每轮到一个电机发一帧，按下面的顺序取第一条该发的：
 *   每 JM_MOTION_STATUS_PERIOD_MS → GET_STATUS（要清指令超时时，先用一轮发 CLEAR_FAULT）
 *   问完状态的下一轮             → 增益（0x180+ID），回 0x280+ID。固件只存下 Kp、Kd，不开桥、不续指令租约，
 *                                  所以不出力时也发。增益只在电机 RAM 里，定时重发才能补上电机单独重启
 *   出力                         → 运控（0x100+ID），回 0x300+ID
 *   不出力、上一条是运控         → DISABLE
 *   不出力                       → GET_FEEDBACK
 *
 * 运控指令要求电机在运控模式（上电默认）；用 yfoc-host 切过模式以后要断电重上。
 * 力矩、Kp、Kd 的单位按固件 CFG_TORQUE_EXP = 1（协议文档写的是它的 1/10）。
 */

/* 一路最多几个电机 */
#define JM_MOTION_MOTOR_MAX         4U
/* SendAll 每次最多发几帧（一个电机一帧，轮流） */
#define JM_MOTION_SEND_PER_CALL     2U
/* 每个电机隔多久问一次 GET_STATUS、重发一次增益 */
#define JM_MOTION_STATUS_PERIOD_MS  100U
/* 增益上限。超过固件的上限（按 6012 镜像是 180.8、36.2）整帧拒收、增益不变 */
#define JM_MOTION_KP_MAX            180.0f
#define JM_MOTION_KD_MAX            36.0f

typedef struct
{
    uint8_t id;                 /* 节点号 1~63，注册时写入 */
    uint8_t enable;             /* 1：出力；0：关桥 */
    uint8_t driving;            /* 1：上一条实时指令是运控，桥可能开着，不出力时先发 DISABLE。
                                   注册时为 1：主机复位前电机可能还在出力 */
    uint8_t sequence;           /* 下一条增益、DISABLE、CLEAR_FAULT、GET_STATUS 用的 Sequence */
    uint8_t clear_sent;         /* 1：这个周期已经发过 CLEAR_FAULT，下一轮该问状态了 */
    uint8_t gains_due;          /* 1：问过状态了，下一轮发增益 */
    uint32_t status_tick;       /* 上一次发 GET_STATUS 的 HAL tick */

    /* 指令。kp、kd 打包时才钳位，调试器直接改内存也有效 */
    float kp;                   /* N·m/rad，0~JM_MOTION_KP_MAX */
    float kd;                   /* N·m·s/rad，0~JM_MOTION_KD_MAX */
    float target_rad;           /* 目标位置，和反馈 position_rad 同一套零点、圈数 */
    float torque_nm;            /* 前馈力矩，正的使 position_rad 增大 */

    /* 反馈，接收中断里写、主循环直接读：每个字段是一次 32 位以内的写，读不到半个值 */
    float position_rad;         /* 输出轴连续多圈角度（不循环），零点是标零时的位置 */
    float velocity_rad_s;       /* 输出轴角速度，0.1 rad/s 一格 */
    float output_nm;            /* 电机算出的总力矩指令（Kp、Kd、前馈合起来），不是实测 */
    uint32_t feedback_tick;     /* 最后一次 0x300 的 HAL tick，0 表示还没收到过 */
    uint16_t fault;             /* 0x380 的故障位，位定义见 jm.h */
    uint8_t warning;            /* 0x380 Byte7 bit0~4：bit0 板温 ≥ 80 °C，bit4 多圈位置未建立。
                                   还没收到过 0x380 时按 bit4 置位算 */
} JM_Motion_Motor_t;

typedef struct
{
    CAN_HandleTypeDef *hcan;
    JM_Motion_Motor_t *motors[JM_MOTION_MOTOR_MAX];
    uint8_t count;
    uint8_t next;               /* SendAll 下一个发的电机（下标，轮流） */
} JM_Motion_Manager_t;

HAL_StatusTypeDef JM_Motion_Manager_Init(JM_Motion_Manager_t *manager, CAN_HandleTypeDef *hcan);
/* 在 JM_Motion_Manager_Start() 之前注册。会清空 motor（增益是 0）；
   id 不在 1~63、和已注册的重复、满了都返回 HAL_ERROR。 */
HAL_StatusTypeDef JM_Motion_Register(JM_Motion_Manager_t *manager, JM_Motion_Motor_t *motor, uint8_t id);
/* 配一个收 0x300~0x3FF 标准数据帧的过滤器（和 jm.c 用同一组），再启动 CAN 和接收中断。 */
HAL_StatusTypeDef JM_Motion_Manager_Start(JM_Motion_Manager_t *manager);
/* 每 1 ms 调一次：轮流给 JM_MOTION_SEND_PER_CALL 个电机各发一帧（见文件开头）。
   一个电机没发出去不影响后面的，返回第一个出错的状态；3 个发送邮箱都满时是 HAL_BUSY。 */
HAL_StatusTypeDef JM_Motion_Manager_SendAll(JM_Motion_Manager_t *manager);
/* 在 CAN 接收回调（中断）里调：只处理已注册电机的 0x300（反馈）和 0x380（状态），扩展帧、别的 ID 直接忽略。 */
void JM_Motion_Manager_ProcessRxFrame(JM_Motion_Manager_t *manager, const CAN_RxHeaderTypeDef *header,
                                      const uint8_t data[8]);

/* 改增益，下一次重发时（最多 JM_MOTION_STATUS_PERIOD_MS 后）电机才用上。 */
void JM_Motion_SetGains(JM_Motion_Motor_t *motor, float kp, float kd);
/* enable 为 0：关桥，后两个参数不用；为 1：按 target_rad、torque_nm 出力。下一次轮到这个电机时生效。
   target_rad 或 torque_nm 不是有限数时当作 enable = 0。 */
void JM_Motion_Set(JM_Motion_Motor_t *motor, uint8_t enable, float target_rad, float torque_nm);
/* timeout_ms 内收到过反馈、没有故障、多圈位置已建立，返回 1。问状态、发增益那两轮没有 0x300，
   timeout_ms 要比这几毫秒长。 */
uint8_t JM_Motion_IsOnline(const JM_Motion_Motor_t *motor, uint32_t now_tick, uint32_t timeout_ms);

#endif /* JM_MOTION_H */
