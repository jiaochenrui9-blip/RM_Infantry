#ifndef ROBOT_H
#define ROBOT_H

/* 外设初始化完成后调用一次：注册 JM 电机、启动 ELRS 串口 DMA 与 CAN1 接收 */
void Robot_Init(void);
/* 在 main.c 的 while(1) 中循环调用：处理 ELRS 解析、遥控映射、底盘 2ms 闭环与 CAN 1ms 发送 */
void Robot_Loop(void);

#endif /* ROBOT_H */
