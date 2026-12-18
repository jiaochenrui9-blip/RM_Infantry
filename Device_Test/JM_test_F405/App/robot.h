#ifndef ROBOT_H
#define ROBOT_H

/*
 * JM 单电机测试（F405 板 CAN1，PB8/PB9，STB 在 PC1）。main.c 只调这两个函数，测试全在 robot.c 里，步骤见本工程 notes.md。
 */

void Robot_Init(void);
/* 放在 while(1) 里一直调，内部按 HAL_GetTick 每 1 ms 跑一次。 */
void Robot_Loop(void);

#endif /* ROBOT_H */
