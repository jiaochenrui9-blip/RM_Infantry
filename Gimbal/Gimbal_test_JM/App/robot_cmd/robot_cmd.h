#ifndef ROBOT_CMD_H
#define ROBOT_CMD_H

#include "gimbal.h"
#include "shoot.h"
#include "chassis_link.h"
#include "ins.h"                /* 只用 InsFeedback_t 这个类型，不调 ins 的函数 */

/*
 * 指令源：把上位机（RM-Link）发来的控制帧翻译成云台、底盘、发射的指令，再给上位机回帧。
 * 收帧、拆帧在 pc_link / pc_link_dma 里，这里只取结果。
 * 下面任何一条成立就全部无力：没收到过控制帧、PC_LINK_TIMEOUT_MS 没收到、急停锁着、
 * 上位机没使能（flags 没有 ENABLE，或 mode 是 RELAX / AUTO）、IMU 无效（还在升温、标定，或者 10 ms 没有新样本）、
 * 云台实际不在 IMU 模式（电机掉线时云台把自己锁在 RELAX，上位机给一次无力才解开）。
 * 回给上位机的模式是整车实际在执行的，无力时是 RELAX；err_code 的“电机离线”看本板的云台、发射电机。
 */

/* 每个控制周期调一次。imu 传 INS_GetFeedback 的结果，两个反馈传上个周期 Update 完的 */
void RobotCmd_Update(uint32_t now_tick, const InsFeedback_t *imu, const GimbalFeedback_t *gimbal_fb,
                     const ShootFeedback_t *shoot_fb,
                     GimbalCmd_t *gimbal_cmd, ChassisCmd_t *chassis_cmd, ShootCmd_t *shoot_cmd);

#endif /* ROBOT_CMD_H */
