#ifndef ELRS_REMOTE_H
#define ELRS_REMOTE_H

#include <stdint.h>
#include "chassis.h"

/*
 * 读取 ELRS 遥控通道，完成在线判定、SA 拨杆使能、死区处理与物理速度映射，
 * 输出标准底盘控制指令 ChassisCmd_t（x 前、y 左、wz 俯视逆时针为正）。
 */
void ELRS_Remote_Update(uint32_t now_tick, ChassisCmd_t *cmd);

#endif /* ELRS_REMOTE_H */
