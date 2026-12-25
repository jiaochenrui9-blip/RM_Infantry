#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

/*
 * JM_C_ELRS 全向轮底盘与 ELRS 遥控配置
 * 轮子内部下标：俯视顺时针，从前左开始（0 前左、1 前右、2 后右、3 后左）。
 * 电机节点号（ID）：俯视顺时针，从左上角（前左）到左下角（后左）依次为 4、1、2、3。
 */

/* ===================== JM 电机节点号配置 ===================== */
/* 4 前左（左上）、1 前右（右上）、2 后右（右下）、3 后左（左下），节点号范围 1~63（勿用 16） */
#define CHASSIS_FL_NODE_ID          4U
#define CHASSIS_FR_NODE_ID          1U
#define CHASSIS_BR_NODE_ID          2U
#define CHASSIS_BL_NODE_ID          3U

/* ===================== 电机安装方向配置 ===================== */
/* 方向（1 或 -1）：逻辑正方向 = 推动车体俯视逆时针旋转。
 * JM 电机从输出轴端看逆时针为正；输出轴朝车外安装时，正转推车体顺时针，4 个均填 -1；朝车内填 1。
 * 上板后需在无力状态下逐轮手转核对。 */
#define CHASSIS_FL_DIRECTION        (-1)
#define CHASSIS_FR_DIRECTION        (-1)
#define CHASSIS_BR_DIRECTION        (-1)
#define CHASSIS_BL_DIRECTION        (-1)

/* ===================== 速度环与限流参数 ===================== */
/* 速度环输出电流限幅（A，Iq）：先给 1.0 A 架空测试，实测正常后再逐步放开（JM 固件上限 ±20 A） */
#define CHASSIS_CURRENT_LIMIT_A     1.0f

/* 速度环 PID 参数：输入误差为轮子角速度（rad/s），输出为目标电流 Iq（A），Ki 按秒计 */
#define CHASSIS_SPEED_KP            0.39f
#define CHASSIS_SPEED_KI            1.56f
#define CHASSIS_SPEED_KD            0.0f
#define CHASSIS_SPEED_I_LIMIT_A     0.42f

/* ===================== 底盘几何与限速参数 ===================== */
/* 四角全向轮，轮轴指向底盘中心（单位：米，旋转半径实车量得约 0.27，轮子半径待复测） */
#define CHASSIS_WHEEL_RADIUS_M      0.076f
#define CHASSIS_ROTATE_RADIUS_M     0.27f

/* 单个轮子角速度上限（rad/s）：超过时 4 轮等比例缩放以保持合成运动方向不变 */
#define CHASSIS_WHEEL_MAX_RAD_S     15.0f

/* 加速度斜坡限制：平移按速度向量模长限加速度（m/s^2），旋转单独限角加速度（deg/s^2） */
#define CHASSIS_ACCEL_MPS2          3.0f
#define CHASSIS_WZ_ACCEL_DPS2       720.0f

/* ===================== ELRS 遥控通道与映射参数 ===================== */
/* 通道号均为 1-based，沿用 Fruit_Picking 遥控器通道分配：
 * CH2：左摇杆左右（旋转，右推为正）
 * CH3：右摇杆上下（前后，上推为正）
 * CH4：右摇杆左右（左右，右推为正）
 * CH5：SA 两档拨杆（拨上约 -1.0 为使能，拨下约 +1.0 为锁定无力） */
#define ELRS_CH_WZ                  2U
#define ELRS_CH_VX                  3U
#define ELRS_CH_VY                  4U
#define ELRS_CH_ENABLE              5U

/* 摇杆归一化死区（0.0 ~ 1.0）与拨杆判定阈值 */
#define ELRS_STICK_DEADZONE         0.08f
#define ELRS_SWITCH_THRESHOLD       0.50f

/* 摇杆推满对应的底盘最大线速度（m/s）与最大旋转角速度（deg/s） */
#define CHASSIS_VX_MAX_MPS          1.0f
#define CHASSIS_VY_MAX_MPS          1.0f
#define CHASSIS_WZ_MAX_DPS          180.0f

#endif /* CHASSIS_CONFIG_H */
