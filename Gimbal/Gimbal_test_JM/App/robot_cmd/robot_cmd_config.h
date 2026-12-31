#ifndef ROBOT_CMD_CONFIG_H
#define ROBOT_CMD_CONFIG_H

/* 回状态帧的间隔（20 Hz）。上位机无力时拿里面的云台角同步目标，使能那一下目标不跳 */
#define ROBOT_CMD_STATUS_PERIOD_MS  50U

/* 上位机只给开 / 关，转速在这里定，转子 rpm。主机模型里用过的值，实车还没定 */
#define ROBOT_CMD_FRICTION_RPM      5000
#define ROBOT_CMD_FEEDER_RPM        1000

/* 上位机目标的两级低通，每一级的时间常数，ms。越大越平，越不跟手。
   要和 RM-Link 的发送频率 100 Hz 配着用：仿真里匀速跟 90 °/s 时，50 Hz 发送的电流波动是 100 Hz 的约 3 倍 */
#define ROBOT_CMD_TARGET_TAU_MS     10.0f

#endif /* ROBOT_CMD_CONFIG_H */
