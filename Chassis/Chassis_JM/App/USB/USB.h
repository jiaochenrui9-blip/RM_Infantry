#ifndef APP_USB_H
#define APP_USB_H

#include "ins.h"

/* Robot_Loop 里调：每 20 ms 经 USB 虚拟串口（VOFA JustFloat）发一次 yaw 角速度（°/s，绕竖直轴，俯视逆时针为正）。
   valid 为 0 时不发：没标定完时是 0，样本停了是旧值，发出去都是一条假的平线。 */
void Usb_SendGyro(const InsFeedback_t *imu);

#endif
