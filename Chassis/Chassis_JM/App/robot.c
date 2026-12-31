#include "robot.h"

#include "main.h"
#include "can.h"
#include "spi.h"

#include "can_bus.h"
#include "jm.h"
#include "Infantry_Chassis.h"
#include "chassis_link.h"
#include "gimbal_config.h"      /* 云台板 Gimbal_test_JM 的那一份，这里只用 yaw 的节点号、方向、中值 */
#include "user_math.h"
#include "BMI088.h"
#include "ins.h"
#include "USB.h"

/* yaw JM 超过这么久没回反馈（或者报了故障、多圈未建立）就 RELAX：云台相对角停在旧值上，坐标变换、跟随都会转错。
   云台板每 1 ms 给它发一帧指令，它每帧都回 0x300+ID（每 100 ms 穿插一帧 0x380+ID 状态），正常最多隔 2 ms */
#define ROBOT_YAW_TIMEOUT_MS    20U
#define ROBOT_DEG_PER_RAD       57.2957795f

/* 每路 CAN 只能有一个 manager，这路上的所有电机都注册进来（见根目录 notes.md 第 2 节）。 */
static JM_Manager_t robot_can1;
/* CAN2 是两块板之间那路，云台的 yaw JM 也在上面，由云台板控制。这块板只收它的反馈和状态，自己算云台相对角：
   对 yaw 只收不发，不调 JM_Manager_SendAll(&robot_can2)，不然就和云台板抢着给 yaw 发指令了。
   这块板往这路上只发底盘自转角速度那一帧（chassis_link） */
static JM_Manager_t robot_can2;
static JM_Motor_t robot_yaw;

static uint32_t robot_last_tick;
static uint32_t robot_chassis_tick;     /* 上次调 Chassis_Update 时的 tick */

void Robot_Init(void)
{
    if ((JM_Manager_Init(&robot_can1, &hcan1) != HAL_OK) ||
        (JM_Manager_Init(&robot_can2, &hcan2) != HAL_OK))
    {
        Error_Handler();
    }

    /* 电机要在 CAN 启动前注册。这块板的底盘电机接 CAN1（CN7 / CN15），和 C 板的 Chassis_test 相反（根目录 notes.md 第 4 节）。 */
    if (Infantry_Chassis_Init(&robot_can1) != HAL_OK)
    {
        Error_Handler();
    }

    /* 云台主控的指令从两块板之间那路 CAN 来，这块板是 CAN2（CN8 / CN9）。yaw JM 注册进来只为收它的反馈和状态。 */
    if ((ChassisLink_Init(&hcan2) != HAL_OK) ||
        (JM_Register(&robot_can2, &robot_yaw, GIMBAL_YAW_CAN_ID) != HAL_OK))
    {
        Error_Handler();
    }

    /* IMU：初始化 BMI088（约 85 ms）。上电标定陀螺零偏（约 5 s），期间整车静止，动了从头来。
       底盘控制不用它，失败只是发不出角速度（云台板按超时处理），原因看 ins.c 里的 ins_init_status（BMI088_Status_t）。 */
    (void)INS_Init(&hspi1);

    /* JM_Manager_Start 给 CAN1 配组 3、给 CAN2 配组 17（均收 0x300~0x3FF：JM 的反馈和状态）并启动两路 CAN；
       CAN2 另有组 16 收 0x110 板间指令，驱动按节点号只认云台 yaw */
    if ((JM_Manager_Start(&robot_can1) != HAL_OK) ||
        (JM_Manager_Start(&robot_can2) != HAL_OK))
    {
        Error_Handler();
    }

    robot_last_tick = HAL_GetTick();
}

void Robot_Loop(void)
{
    uint32_t now = HAL_GetTick();
    InsFeedback_t imu;
    ChassisCmd_t cmd;

    if (now == robot_last_tick)
    {
        return;
    }
    robot_last_tick = now;

    /* 0. 传感器：IMU 采样，得底盘自转角速度。第 3 步发给云台板，第 4 步经 USB 发波形 */
    INS_Update(now);
    INS_GetFeedback(&imu);

    /* 1. 指令：模式、平移速度是云台主控经 0x110 发来的（10 ms 一帧），超时给 RELAX。
          云台相对角不用 0x110 里的，用 yaw JM 每 1 ms 回给云台板的反馈自己算，和云台板 gimbal.c 的 Gimbal_AxisRead 同一个算法 */
    ChassisLink_GetCmd(now, &cmd);
    cmd.gimbal_yaw_rel_deg = (float)GIMBAL_YAW_DIRECTION *
                             Math_WrapDeg180((robot_yaw.position_rad - GIMBAL_YAW_ZERO_RAD) * ROBOT_DEG_PER_RAD);
    if (JM_IsOnline(&robot_yaw, now, ROBOT_YAW_TIMEOUT_MS) == 0U)
    {
        cmd.mode = CHASSIS_MODE_RELAX;
    }
    Chassis_SetCmd(&cmd);

    /* 2. 控制：底盘每 CHASSIS_UPDATE_PERIOD_MS 算一次。按 tick 差判、不按 tick 取余：
          Robot_Loop 哪一次慢了，tick 会一下走 2，取余可能正好跳过 */
    if ((now - robot_chassis_tick) >= CHASSIS_UPDATE_PERIOD_MS)
    {
        robot_chassis_tick = now;
        Chassis_Update(now);
    }

    /* 3. 发送：所有模块算完后，底盘电机所在的 CAN1 每 1 ms 发一次：每次轮流给 2 个电机各发一帧（jm.h 的 JM_SEND_PER_CALL），
          每个电机 2 ms 一帧，发的是 Chassis_Update 最近一次给的电流；降到 2 ms 的话每个电机就成了 4 ms 一帧。
          CAN2 上每 1 ms 发一帧底盘角速度给云台板，IMU 没好就不发 */
    (void)JM_Manager_SendAll(&robot_can1);
    if (imu.valid != 0U)
    {
        (void)ChassisLink_SendGyro(&hcan2, imu.yaw_rate_dps);
    }

    /* 4. 调试：USB 虚拟串口每 20 ms 发一次 yaw 角速度（VOFA） */
    Usb_SendGyro(&imu);
}

/* HAL 的 CAN 接收回调：每次读一帧，交给这路上的每个驱动，各自按 ID 只处理自己的帧。
   CAN1 上是底盘的 4 个 JM（0x300 反馈、0x380 状态）；CAN2 上是板间指令 0x110 和云台 JM 的反馈/状态（均标准帧）。 */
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
    else if (hcan == &hcan2)
    {
        ChassisLink_ProcessRxFrame(&header, data);
        JM_Manager_ProcessRxFrame(&robot_can2, &header, data);
    }
}

/* HAL 的 SPI 回调：BMI088 的 DMA 读取靠它往下走（一段读完在这里接着启动下一段，最后一段读完才 ready），不转就永远没有样本。 */
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    BMI088_SPI_TxRxCpltCallback(hspi);
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    BMI088_SPI_ErrorCallback(hspi);
}
