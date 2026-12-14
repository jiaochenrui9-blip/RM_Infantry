#ifndef ROBOT_CMD_CONFIG_H
#define ROBOT_CMD_CONFIG_H

/* 回状态帧的间隔（20 Hz）。上位机无力时拿里面的云台角同步目标，使能那一下目标不跳 */
#define ROBOT_CMD_STATUS_PERIOD_MS  50U

/* 上位机只给开 / 关，转速在这里定，转子 rpm。主机模型里用过的值，实车还没定 */
#define ROBOT_CMD_FRICTION_RPM      3000
#define ROBOT_CMD_FEEDER_RPM        1000

#endif /* ROBOT_CMD_CONFIG_H */
