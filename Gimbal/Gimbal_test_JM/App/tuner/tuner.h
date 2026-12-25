#ifndef TUNER_H
#define TUNER_H

#include "chassis_link.h"
#include "gimbal.h"
#include "ins.h"

/*
 * 在线调参：处理上位机 RM-Tuner 经 ESP32 发来的调参帧（0x04xx），读写云台参数、发激励、回传波形。
 * 帧的格式在 pc_link.h；有哪些参数、每个波形通道是什么在 gimbal.c / gimbal.h，
 * IMU 那一组波形在 tuner.c 的 Tuner_GetImuWave。
 *
 * 云台平时听 robot_cmd 的，没有 RM-Link 的控制帧就无力，所以调参有自己的使能（SYS_CTRL 的 GIMBAL_MODE）：
 * 使能以后由这里给云台指令，停在使能那一刻的角上，激励加在这个角上；底盘、发射照旧听 robot_cmd，一直无力。
 * 云台用 IMU 模式使能着时可以再开小陀螺（SYS_CTRL 的 CHASSIS_SPIN），底盘原地转，转多快由底盘板定；换模式就停。
 * 下面任何一条成立就退出使能、云台无力、小陀螺停，条件没了也不自己恢复，要重新使能：
 *   急停锁着；上位机断开（TUNER_PC_TIMEOUT_MS 没收到它的帧）；RM-Link 的控制帧来了；
 *   云台电机掉线；IMU 模式下 IMU 失效。
 * 上位机断开、RM-Link 来了时波形也停，不占空口。
 */

/* 每个控制周期调一次，放在 RobotCmd_Update 和 Gimbal_SetCmd 之间：处理收到的调参帧，使能着就改写 gimbal_cmd，
   小陀螺开着就把 chassis_cmd 的模式改成 SPIN。
   imu 传 INS_GetFeedback 的结果，gimbal_fb 传上个周期 Update 完的 */
void Tuner_Update(const InsFeedback_t *imu, const GimbalFeedback_t *gimbal_fb,
                  GimbalCmd_t *gimbal_cmd, ChassisCmd_t *chassis_cmd);

/* 每个控制周期调一次，放在最后（Gimbal_Update 和各路 CAN 发完以后）：波形开着就采样，攒够一帧发出去 */
void Tuner_SendWave(uint32_t now_tick);

#endif /* TUNER_H */
