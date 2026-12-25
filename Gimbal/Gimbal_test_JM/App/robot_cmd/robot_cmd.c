#include "robot_cmd.h"

#include <string.h>

#include "pc_link.h"
#include "pc_link_dma.h"
#include "pc_link_usb.h"
#include "robot_cmd_config.h"
#include "user_math.h"

static uint32_t robot_cmd_status_tick;      /* 上次发状态帧的 tick */
static float robot_cmd_yaw_deg[2];          /* 上位机目标的两级低通：[0] 第一级，[1] 第二级 */
static float robot_cmd_pitch_deg[2];

/* 两级低通，每 1 ms 走一步，返回第二级：第一级追 target，第二级追第一级。
   active 为 0 时不平滑，两级都直接等于 target */
static float RobotCmd_Smooth(float stage[2], float target, uint8_t active)
{
    const float k = (active != 0U) ? (1.0f / ROBOT_CMD_TARGET_TAU_MS) : 1.0f;

    stage[0] = Math_LowPassDeg180(stage[0], target, k);
    stage[1] = Math_LowPassDeg180(stage[1], stage[0], k);
    return stage[1];
}

static int16_t RobotCmd_ToCentiDeg(float deg)
{
    return (int16_t)(Math_WrapDeg180(deg) * 100.0f);
}

/* 给上位机回帧：心跳回显、急停应答、20 Hz 的状态，拼在一起一次发出。
   mode 是本板这个周期在执行的上位机模式（PC_LINK_MODE_*），无力时是 RELAX */
static void RobotCmd_SendReplies(uint32_t now_tick, const GimbalFeedback_t *gimbal_fb,
                                 const ShootFeedback_t *shoot_fb, uint8_t mode)
{
    uint8_t buf[64];
    uint16_t len = 0U;
    uint32_t timestamp;
    uint8_t seq;

    if (PcLink_TakeHeartbeat(&timestamp) != 0U)
    {
        /* 看云台实际在不在闭环，不看 mode：调参时没有控制帧，mode 是无力，云台却可能在闭环（App/tuner） */
        PcLink_Heartbeat_t hb = {timestamp, PC_LINK_SRC_CAR,
                                 (gimbal_fb->mode != GIMBAL_MODE_RELAX) ? PC_LINK_STATE_NORMAL : PC_LINK_STATE_RELAX};
        len = (uint16_t)(len + PcLink_Pack(&buf[len], (uint16_t)(sizeof(buf) - len), PC_LINK_CMD_HEARTBEAT, &hb, sizeof(hb)));
    }

    if (PcLink_TakeEstopAck(&seq) != 0U)
    {
        PcLink_Ack_t ack = {PC_LINK_CMD_ESTOP, seq, PC_LINK_RESULT_OK};
        len = (uint16_t)(len + PcLink_Pack(&buf[len], (uint16_t)(sizeof(buf) - len), PC_LINK_CMD_ACK, &ack, sizeof(ack)));
    }

    /* RM-Link 无力时拿 gimbal_yaw、gimbal_pitch 同步目标，回中用 heading；mode、flags 的 ENABLE / ESTOP
       显示成模式和“已使能 / 急停锁存”，err_code 的 bit0 显示成“电机离线 (云台/发射)”。
       bit0 只看本板的 5 个电机：底盘的电机在底盘板上，0x110 只发不收，这里不知道。
       电池、速度、温度本板还没有，填 0（RM-Link 不显示）。按 tick 差判，理由同 0x110 */
    if ((now_tick - robot_cmd_status_tick) >= ROBOT_CMD_STATUS_PERIOD_MS)
    {
        PcLink_CarStatus_t status;

        memset(&status, 0, sizeof(status));
        status.mode = mode;
        status.flags = (uint8_t)(((mode != PC_LINK_MODE_RELAX) ? PC_LINK_FLAG_ENABLE : 0U) |
                                 ((PcLink_IsEstop() != 0U) ? PC_LINK_FLAG_ESTOP : 0U));
        status.heading = RobotCmd_ToCentiDeg(gimbal_fb->yaw_imu_deg - gimbal_fb->yaw_rel_deg);
        status.gimbal_yaw = RobotCmd_ToCentiDeg(gimbal_fb->yaw_imu_deg);
        status.gimbal_pitch = RobotCmd_ToCentiDeg(gimbal_fb->pitch_rel_deg);
        status.err_code = ((gimbal_fb->online == 0U) || (shoot_fb->online == 0U)) ? PC_LINK_ERR_MOTOR_OFFLINE : 0U;
        len = (uint16_t)(len + PcLink_Pack(&buf[len], (uint16_t)(sizeof(buf) - len), PC_LINK_CMD_CAR_STATUS, &status, sizeof(status)));
        robot_cmd_status_tick = now_tick;
    }

    /* 两条路都发，上位机从哪条路来都收得到。发送缓冲攒满时会丢掉这次的（心跳、急停上位机会重发，状态 50 ms 后再发） */
    if (len > 0U)
    {
        (void)PcLink_DMA_Send(buf, len);
        PcLink_USB_Send(buf, len);
    }
}

void RobotCmd_Update(uint32_t now_tick, const InsFeedback_t *imu, const GimbalFeedback_t *gimbal_fb,
                     const ShootFeedback_t *shoot_fb,
                     GimbalCmd_t *gimbal_cmd, ChassisCmd_t *chassis_cmd, ShootCmd_t *shoot_cmd)
{
    PcLink_RobotCmd_t rc;
    uint8_t active;

    /* 1. 串口、USB 新收到的字节交给解析器，再取最新的控制帧 */
    PcLink_DMA_Process();
    PcLink_USB_Process();
    active = PcLink_GetRobotCmd(&rc);

    /* 2. 上位机使能了、模式是 1~4、IMU 有效才动。IMU 无效时给云台 IMU 模式，云台会置故障锁在 RELAX，
          IMU 好了也不自己恢复；升温、标定时整车也不能动。IMU 好了就按当前帧动，和掉线恢复一样 */
    if ((imu->valid == 0U) || ((rc.flags & PC_LINK_FLAG_ENABLE) == 0U) ||
        (rc.mode < PC_LINK_MODE_FOLLOW) || (rc.mode > PC_LINK_MODE_PRECISE))
    {
        active = 0U;
    }

    /* 3. 云台：对地角闭环，上位机给的就是对地目标。上位机无力时用状态帧里的角同步目标，
          云台从无力进闭环时目标也从当前角开始、按斜坡走过去，所以使能那一下不跳 */
    gimbal_cmd->mode = (active != 0U) ? GIMBAL_MODE_IMU : GIMBAL_MODE_RELAX;

    /* 4. 云台实际不在 IMU 模式时，底盘、发射也无力：电机掉线时云台把自己锁在 RELAX，
          底盘跟随、小陀螺要云台对地稳住，发射要云台瞄着。看 feedback 不看指令，所以上面云台的指令不跟着这条走，
          不然从无力永远进不了 IMU；刚使能的那个周期 feedback 还是 RELAX，底盘、发射晚一个周期动 */
    if (gimbal_fb->mode != GIMBAL_MODE_IMU)
    {
        active = 0U;
    }

    /* 5. 云台目标：上位机的目标一帧跳一格，直接给斜坡会一格一顿、把 yaw 敲抖，所以先平滑。
          要放在第 4 步后面：云台还没进 IMU 的周期里两级都等于上位机的目标，使能、断线恢复时就从新目标开始，
          不会先往断线前的旧目标走 */
    gimbal_cmd->yaw_deg = RobotCmd_Smooth(robot_cmd_yaw_deg, (float)rc.yaw * 0.01f, active);
    gimbal_cmd->pitch_deg = RobotCmd_Smooth(robot_cmd_pitch_deg, (float)rc.pitch * 0.01f, active);

    /* 6. 底盘：PRECISE 当跟随（限速这版没做）；INDEPENDENT 底盘不转，上位机的 wz 不用 */
    chassis_cmd->mode = CHASSIS_MODE_RELAX;
    if (active != 0U)
    {
        switch (rc.mode)
        {
        case PC_LINK_MODE_SPIN:
            chassis_cmd->mode = CHASSIS_MODE_SPIN;
            break;
        case PC_LINK_MODE_INDEPENDENT:
            chassis_cmd->mode = CHASSIS_MODE_NO_FOLLOW;
            break;
        default:
            chassis_cmd->mode = CHASSIS_MODE_FOLLOW;
            break;
        }
    }
    chassis_cmd->vx_mps = (active != 0U) ? ((float)rc.vx * 0.001f) : 0.0f;
    chassis_cmd->vy_mps = (active != 0U) ? ((float)rc.vy * 0.001f) : 0.0f;
    chassis_cmd->gimbal_yaw_rel_deg = gimbal_fb->yaw_rel_deg;

    /* 7. 发射：开摩擦轮 SPINUP，再按开火 FEED（摩擦轮没就绪时发射模块自己不拨）。单发这版当连发 */
    shoot_cmd->mode = SHOOT_MODE_RELAX;
    if ((active != 0U) && ((rc.flags & PC_LINK_FLAG_FRICTION) != 0U))
    {
        shoot_cmd->mode = ((rc.flags & PC_LINK_FLAG_FIRE) != 0U) ? SHOOT_MODE_FEED : SHOOT_MODE_SPINUP;
    }
    shoot_cmd->friction_rpm = ROBOT_CMD_FRICTION_RPM;
    shoot_cmd->feeder_rpm = ROBOT_CMD_FEEDER_RPM;

    /* 8. 回帧：模式回整车实际在执行的，云台没进 IMU 时是无力 */
    RobotCmd_SendReplies(now_tick, gimbal_fb, shoot_fb, (active != 0U) ? rc.mode : (uint8_t)PC_LINK_MODE_RELAX);
}
