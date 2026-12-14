#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

/*
 * 底盘参数，只有 Infantry_Chassis.c 用。轮子编号：俯视顺时针从前左开始，0 前左、1 前右、2 后右、3 后左。
 * 标“待标定 / 待调”的值上板实测，记到 notes.md 的标定记录里。
 */

/* JM 节点号：1~63，四台互不相同，别用 16（它的运控 ID 0x110 和板间帧相同）。
   1 前右、2 前左、3 后左、4 后右（俯视逆时针，从前右开始），和 3508 版的电调 ID 排法不同。电机上的节点号要和这里一样 */
#define CHASSIS_FL_NODE_ID         2U
#define CHASSIS_FR_NODE_ID         1U
#define CHASSIS_BR_NODE_ID         4U
#define CHASSIS_BL_NODE_ID         3U

/* 方向（1 或 -1）：轮子逻辑正转 = 推车体俯视逆时针转（Infantry_Chassis.c 的驱动方向角）。
   手转轮子、让它往“推车体逆时针转”的方向滚（架空时就是轮子顶上往俯视逆时针走），velocity_rad_s 应为正，否则改符号。
   JM 的正方向是从输出轴那面看逆时针：输出轴朝车外装的话，正转推车体顺时针，4 个都是 -1；朝车里就是 1。待核对 */
#define CHASSIS_FL_DIRECTION       (-1)
#define CHASSIS_FR_DIRECTION       (-1)
#define CHASSIS_BR_DIRECTION       (-1)
#define CHASSIS_BL_DIRECTION       (-1)

/* 电流限幅（A，Iq），速度环的输出限在这里。按同样的轮上力矩，3508 版的 3000 合 1.27 A；先给小，调好再放开。
   JM 驱动只把电流钳到固件上限 ±20 A */
#define CHASSIS_CURRENT_LIMIT_A    1.0f

/* 速度环：误差是轮子 rad/s，输出是 Iq（A）。积分限幅限的是 I 项的输出（A）。
   起点从 3508 版（Kp 5、Ki 20、积分限幅 1000）按“同样的轮速误差给同样的轮上力矩”换算：1 rad/s 轮速 = 183.4 转子 rpm，
   C620 16384 = 20 A，M3508 输出轴 0.3 N·m/A，RS02 输出轴约 0.86 N·m/A，Kp、Ki 乘 0.0778，积分限幅乘 0.000424。
   PID.c 的积分乘了 dt，Ki 按秒算，不随 Chassis_Update 的周期变。待调 */
#define CHASSIS_SPEED_KP           0.39f
#define CHASSIS_SPEED_KI           1.56f
#define CHASSIS_SPEED_KD           0.0f
#define CHASSIS_SPEED_I_LIMIT_A    0.42f

/* 尺寸（米），全向轮装在四角、轮轴指向车中心。这台车都待量：
   轮子半径和 ELRS 工程 Omni_Remote.c 一样是 0.076；旋转半径 = 轮心到底盘中心的距离，先用那份代码里的 0.20 */
#define CHASSIS_WHEEL_RADIUS_M     0.076f
#define CHASSIS_ROTATE_RADIUS_M    0.20f

/* 轮子转速上限（rad/s，JM 的输出轴就是轮子）：任一个轮子超过就 4 个一起等比例缩小。
   JM_test 直接给 Iq 空载实测能到约 20 rad/s，速度环要留余量 */
#define CHASSIS_WHEEL_MAX_RAD_S    15.0f

/* 跟随云台：wz = Kp × 云台相对角（度/秒 每 度），再限幅。只用 P。
   主机模型（加上 wz 斜坡）里 Kp 5 以内不超调，8 开始超调约 1.7°。待调 */
#define CHASSIS_FOLLOW_KP          3.0f
#define CHASSIS_FOLLOW_MAX_DPS     180.0f

/* 小陀螺转速，度/秒，正为俯视逆时针。待调。
   轮速 = R × ω / 轮子半径，R 0.20 时 36°/s ≈ 1.65 rad/s，10 s 转一圈 */
#define CHASSIS_SPIN_DPS           36.0f

/* 加速度限制：平移 m/s²（按速度向量的长度限），旋转 度/s²。待调 */
#define CHASSIS_ACCEL_MPS2         3.0f
#define CHASSIS_WZ_ACCEL_DPS2      720.0f

#endif /* CHASSIS_CONFIG_H */
