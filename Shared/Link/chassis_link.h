#ifndef CHASSIS_LINK_H
#define CHASSIS_LINK_H

#include "main.h"

/*
 * 板间通信（双板方案）：云台主控把底盘指令发给底盘板，底盘板把自己的自转角速度发回给云台板。
 * 两块板编译同一份文件，模式编号和帧格式只在这里定义；改了两个工程都要重编、两块板都要重烧。
 * 两种帧都是标准数据帧，高字节在前（和大疆电机帧一样）。
 *
 * 云台板 → 底盘板：0x110，DLC 8，每 CHASSIS_LINK_PERIOD_MS 一帧
 *   DATA[0]     mode（ChassisMode_e）
 *   DATA[1]     保留，发 0
 *   DATA[2..3]  vx，int16，mm/s
 *   DATA[4..5]  vy，int16，mm/s
 *   DATA[6..7]  gimbal_yaw_rel，int16，0.01°（F405 的两个底盘工程不用它，见下面 CHASSIS_LINK_PERIOD_MS 的说明）
 *
 * 底盘板 → 云台板：0x0A0，DLC 2，每 1 ms 一帧，底盘的 IMU 没好就不发
 *   DATA[0..1]  底盘自转角速度，int16，0.1 °/s，俯视逆时针为正
 */
#define CHASSIS_LINK_CMD_ID         0x110U

/* 云台板每隔这么久发一帧（100 Hz）。这路上两个 RS05 每 1 ms 一问一答，4 个扩展帧（每帧 131~160 bit）已占 1 Mbps 的
   52%~64%；0x110 一帧 111~135 bit，1 kHz 时要再占 11%~13.5%，100 Hz 只占 1.1%~1.35%。
   代价是帧里的云台相对角 10 ms 才更新一次，两帧之间不变：底盘每转 100°/s，最多比实际落后约 1°。
   F405 的两个底盘工程（Chassis_3508、Chassis_JM）不用帧里的这个角：yaw RS05 和它的 CAN2 在同一路上，它直接收 yaw 每 1 ms 一帧的反馈自己算，
   不多占总线（见其 robot.c）。 */
#define CHASSIS_LINK_PERIOD_MS      10U
#define CHASSIS_LINK_TIMEOUT_MS     50U     /* 超过这么久没收到新帧就当 RELAX（100 Hz 时连丢 5 帧） */

/* 角速度帧的 ID 要在 0x100 以下：JM 电机把 0x100 + 节点号当运控指令（云台两个电机是节点 1、2）。
   0x080 是 JM 的同步帧，0x0F0 是功率计的帧。
   要发到 1 kHz：云台拿它进 yaw 速度环，晚 10 ms 在 720 °/s² 起转时就差 7 °/s。一帧 63~75 bit，1 kHz 占总线 6%~7.5%。 */
#define CHASSIS_LINK_GYRO_ID            0x0A0U
#define CHASSIS_LINK_GYRO_TIMEOUT_MS    5U      /* 云台板超过这么久没收到角速度帧就不用它 */

/*底盘模式，由云台主控配置，板间通信（CAN）传过来*/
typedef enum
{
    CHASSIS_MODE_RELAX = 0,     /* 无力：上电默认；板间通信超时、电机掉线时也是这个 */
    CHASSIS_MODE_NO_FOLLOW,     /* 不跟随：底盘不转，只按云台朝向平移 */
    CHASSIS_MODE_FOLLOW,        /* 跟随云台：底盘转到和云台同向 */
    CHASSIS_MODE_SPIN           /* 小陀螺：底盘按固定角速度一直转，平移仍按云台朝向 */
} ChassisMode_e;                /* 数值也是板间帧的内容，两块板要一致，别随便调顺序 */

typedef struct
{
    ChassisMode_e mode;         /*云台主控配置的底盘模式*/
    float vx_mps;               /* 平移速度，在云台朝向的坐标系里：沿枪口为正 */
    float vy_mps;               /* 枪口左边为正 */
    float gimbal_yaw_rel_deg;   /* 云台相对底盘正前方的角度，来自云台的 yaw_rel_deg */
} ChassisCmd_t;

/* ---- 底盘板调 ---- */

/* 给 0x110 配一个过滤器组：CAN1 用组 2、CAN2 用组 16（组的分配见 can_bus.h）。CAN 启动前后调都行。 */
HAL_StatusTypeDef ChassisLink_Init(CAN_HandleTypeDef *hcan);
/* 在 CAN 接收回调（中断）里调：这路上读到的每一帧都交给它，它只认 0x110，只存原始数据和时间。 */
void ChassisLink_ProcessRxFrame(const CAN_RxHeaderTypeDef *header, const uint8_t data[8]);
/* 主循环每 1 ms 调：解出最新一帧；超时（包括上电后还没收到过）给 RELAX、速度 0。 */
void ChassisLink_GetCmd(uint32_t now_tick, ChassisCmd_t *cmd);
/* 每 1 ms 调一次，发底盘自转角速度（°/s，俯视逆时针为正），超出 int16 的范围先限幅。只发不收，CAN 由这路上电机 manager 的 Start 启动。
   IMU 没好时别调，云台板靠收不到帧判断。返回 CAN_Bus_SendStdData 的结果。 */
HAL_StatusTypeDef ChassisLink_SendGyro(CAN_HandleTypeDef *hcan, float wz_dps);

/* ---- 云台板调 ---- */

/* 每 CHASSIS_LINK_PERIOD_MS 调一次（什么时候调由 robot.c 定），放在各路 SendAll 之后；hcan 传两块板之间那路（云台板默认 CAN1）。
   按上面的帧格式打包发出。只发不收，不用 Init：CAN 已由这路上电机 manager 的 Start 启动。速度、角度先限到 int16 装得下的范围再转换。
   cmd 为 NULL 返回 HAL_ERROR；其余返回 CAN_Bus_SendStdData 的结果，3 个发送邮箱都满时是 HAL_BUSY（这一帧丢掉，下一个周期照常发）。 */
HAL_StatusTypeDef ChassisLink_SendCmd(CAN_HandleTypeDef *hcan, const ChassisCmd_t *cmd);

/* 给 0x0A0 配一个过滤器组：CAN1 用组 2、CAN2 用组 16（和底盘板收 0x110 同一个组号，两块板各用各的）。CAN 启动前后调都行。 */
HAL_StatusTypeDef ChassisLink_GyroInit(CAN_HandleTypeDef *hcan);
/* 在 CAN 接收回调（中断）里调：只认 0x0A0，只存原始数据和时间。 */
void ChassisLink_ProcessGyroFrame(const CAN_RxHeaderTypeDef *header, const uint8_t data[8]);
/* 主循环调：取最新一帧的角速度（°/s），返回 1。超过 CHASSIS_LINK_GYRO_TIMEOUT_MS 没收到（包括上电后还没收到过）
   返回 0，*wz_dps 写 0。 */
uint8_t ChassisLink_GetGyro(uint32_t now_tick, float *wz_dps);

#endif /* CHASSIS_LINK_H */
