#ifndef CHASSIS_TEST_INFANTRY_H
#define CHASSIS_TEST_INFANTRY_H

#include "jm.h"
#include "chassis_link.h"       /* 只用 ChassisMode_e、ChassisCmd_t：两块板共用，所以定义在板间通信里；不调它的函数 */

/* Chassis_Update 的调用周期（ms），斜坡和速度环的 dt 也按它算。每个电机本来就 2 ms 才轮到一帧电流、回一帧反馈
   （jm.h 的 JM_SEND_PER_CALL），算得再快也发不出去 */
#define CHASSIS_UPDATE_PERIOD_MS    2U

/* 把 4 个 JM 注册到这路 CAN 的 manager，必须在 JM_Manager_Start() 之前调用。
   注册失败（节点号重复、不在 1~63）返回 HAL_ERROR。 */
HAL_StatusTypeDef Infantry_Chassis_Init(JM_Manager_t *manager);
/* 在 Chassis_Update 之前调，传最新的指令（双板时来自 ChassisLink_GetCmd）。非法模式当 RELAX。 */
void Chassis_SetCmd(const ChassisCmd_t *cmd);
/* 每 CHASSIS_UPDATE_PERIOD_MS 调一次：定模式 → 算 wz → 斜坡 → 坐标变换 → 逆运动学 → 速度环。发 CAN 帧由 robot.c 统一做。
   运动模式下任一电机离线（100 ms 没反馈，或者报了故障、多圈位置没建立）→ 无力并锁住，指令给一次 RELAX 才解除。 */
void Chassis_Update(uint32_t now_tick);

#endif //CHASSIS_TEST_INFANTRY_H
