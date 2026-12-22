#ifndef GIMBAL_CONFIG_H
#define GIMBAL_CONFIG_H

/*
 * 云台参数，gimbal.c 用。正方向：yaw 俯视逆时针为正，pitch 抬头为正。
 * 电机是 YHorizon-JM 驱动板（原生协议，直接给 Iq），本体按 WK4310H + 8:1 行星算：输出轴约 1.84 N·m/A，RS05 是 0.67。
 * 按 A 算的量（电流限幅、速度环 Kp / Ki、重力前馈）是 Gimbal_test_RS05 车上调好的值乘 0.67 / 1.84，
 * 出的力矩和 RS05 版一样；按度算的（角度环、斜坡、限位）原样。
 * yaw 的节点号、方向、中值底盘板也要用。F405 现在 include 的是 Gimbal_test_RS05 的这个文件、按 RS05 的帧收 yaw 反馈；
 * 整车换成本工程时，F405 要改成 include 这里的、改收 JM 的 0x300+ID，之后改这三个，两块板都要重编、重烧。
 * 标“待标定 / 待调”的值装好云台后实测，记到 notes.md 的标定记录里。
 */

/* JM 的节点号（1~63，原生镜像下用 yfoc-host 或板上按键设，两个电机要不同）。电机接在哪路 CAN 在 robot.c 里选。
   别用 16：节点 16 的运控指令 ID 是 0x110，和板间帧相同。 */
#define GIMBAL_YAW_CAN_ID              2U
#define GIMBAL_PITCH_CAN_ID            1U

/* 方向（1 或 -1）：手转云台往正方向转时，编码器角和角速度都应变大，否则取反。
   JM 正转是从输出轴那面看逆时针（JM_test 在 RS02 上实测）；正方向由相线接法和校准方向决定，换本体或重接线需重核。
   yaw：电机逆时针转时云台俯视顺时针转，与逻辑正方向相反。
   pitch：电机逆时针转时炮管抬头，与逻辑正方向同向；四连杆过最高点会反向，只用单调段。 */
#define GIMBAL_YAW_DIRECTION           (-1)
#define GIMBAL_PITCH_DIRECTION         1

/* 中值：云台朝正前方 / 炮管水平时 JM 的角度读数（motor.position_rad，rad）。
   JM 的读数是输出轴连续多圈的，零点就是 yfoc-host 里标零的位置：标零时让云台朝正前方 / 炮管水平，中值就是 0。
   没这样标就读出来填：编码器角 = 方向 × (读数 − 中值)，所以新中值 = 旧中值 + 方向 × 在基准位置读到的编码器角。
   写的是折到 ±π 的值：差值本来就折到 ±180°，整圈不影响。
   pitch 的“水平”按 IMU pitch 为 0 取（安装矩阵是单位阵，板子 x 轴沿炮管），车放在平地上。 */
#define GIMBAL_YAW_ZERO_RAD            (-0.3801f)
#define GIMBAL_PITCH_ZERO_RAD          (-0.3398f)

/* 软限位（度，编码器角，编码器 / IMU 两个模式都按它限），在机械极限基础上往里留几度。
   yaw 能 360° 转时写 -180 / 180 就是不限位。IMU 模式下底盘带着云台顶在限位上转时，
   云台会超出软限位约“底盘角速度 / 角度环 Kp”度（Kp 8、30°/s 时约 4°），余量按这个留。
   pitch：以水平为 0，无力时手推到两头读的编码器角（电机角，不是炮管角）是最下 −13.88°、最上约 +8.81°，各往里留 3° */
#define GIMBAL_YAW_MIN_DEG             (-180.0f)
#define GIMBAL_YAW_MAX_DEG             (180.0f)  /* 360° 转时写 -180 / 180 就是不限位 */
#define GIMBAL_PITCH_MIN_DEG           (-10.8f)
#define GIMBAL_PITCH_MAX_DEG           (5.8f)

/* 电流限幅（A，JM 的 Iq）。0.36 A 约 0.67 N·m，和 RS05 版的 1 A 一样。
   先给小，调好再放开（WK4310H + 8:1 额定约 1.6 A、峰值约 3.3 A）。 */
#define GIMBAL_CURRENT_LIMIT           0.36f
/* 角度环输出（目标角速度）限幅，度/秒 */
#define GIMBAL_SPEED_LIMIT_DPS         200.0f
/* 目标斜坡（梯形速度曲线）：指令一变，目标按最大加速度起步、最快按最大速度走，
   离指令只剩刹车距离（速度² / (2 × 最大加速度)）时按最大加速度减速，正好停在指令上。速度前馈就是目标的速度，
   起步、停下都连续变化。只限速度时目标走到头一下就停，速度前馈跟着一下没了，限幅电流刹停要走好几度，所以冲过头。
   最大加速度要比电机在电流限幅下能做到的小，留出摩擦和速度环的余量：RS05 版车上 yaw 在 −0.67 N·m 时刹车约 1700~2000°/s²，
   按一半左右取。需要的电流约 J × 加速度 / Kt（yaw J 约 0.02 kg·m²，Kt 见 gimbal.c）。
   代价：阶跃多走 最大速度 / 最大加速度 的时间；指令连续变化时，目标落后指令 速度² / (2 × 最大加速度)。 */
#define GIMBAL_RAMP_DEG_PER_MS         0.1f      /* 最大速度：每毫秒（一个周期）最多走多少度，×1000 就是 °/s */
#define GIMBAL_RAMP_ACCEL_DPS2         1000.0f   /* 最大加速度，°/s² */
/* 速度前馈系数：斜坡速度乘它加到速度环目标上（再按 GIMBAL_SPEED_LIMIT_DPS 限幅）。
   1 为完整前馈，0 为关闭；对比有无前馈时改这里。 */
#define GIMBAL_SPEED_FF_RATIO          1.0f
/* pitch 重力前馈：pitch 水平时抵消重力需要的电流（A），按 cos(pitch) 缩放。
   RS05 版用 pitch_gravity.py 量的是 0.40 A（约 0.27 N·m，实测不是 cos 形，见 Gimbal_test_RS05 的这个文件），换成 0.15 A。
   减速箱摩擦不同，换了电机本体要重测；结构或配重改了也要重测 */
#define GIMBAL_PITCH_GRAVITY_FF        0.15f
/* yaw 摩擦前馈：抵消 yaw 电机减速箱、轴承（上车后还有滑环）的动摩擦。摩擦跟着电机相对底盘的转速走；
   底盘转、云台对地不动时，这个转速就是 −底盘角速度，所以底盘带云台的那份摩擦也是它补。
   电流（A）= GIMBAL_YAW_FRICTION_FF × clamp(转速 / GIMBAL_YAW_FRICTION_BAND_DPS, −1, 1)
            + GIMBAL_YAW_VISCOUS_FF × 转速（°/s）。
   测法：模式 1 匀速转，匀速段的电流就是摩擦（Gimbal_test_RS05 的 tools/yaw_friction.py），按测出来的 80% 左右给：
   补过头等于往运动方向推，低速时会来回找。粘住（相对转速为 0）时是静摩擦，补不了，靠速度环。先给 0（关）。 */
#define GIMBAL_YAW_FRICTION_FF         0.0f    /* 库仑项，A */
#define GIMBAL_YAW_VISCOUS_FF          0.0f    /* 粘滞项，A/(°/s) */
/* 库仑项在 ±这个转速以内线性过渡，静止时转速读数的噪声就不会让电流来回跳。越窄，起转时补得越早，静止时电流也抖得越厉害。
   JM 的转速一格 0.1 rad/s（5.7°/s），这个宽度里只有一两格，开摩擦前馈前要重新定。 */
#define GIMBAL_YAW_FRICTION_BAND_DPS   10.0f
/* 加速度前馈：电流（A）= J × 斜坡的角加速度 / Kt，两个模式都加。斜坡加速、减速要的电流直接给出来；
   没有它时这部分全靠速度环误差产生，速度环 Kp 小，云台在减速段落在斜坡后面，斜坡停了照样冲过头。
   J 是转到电机这一侧的总转动惯量（kg·m²），0 就是不加。估小了补不全，估大了加速时会跑到斜坡前面。
   yaw：RS05 版车上 10° 阶跃刹车时估出 0.019~0.023，电机转子不一样，要重测，先沿用。
   pitch：没量。量法：给一个已知电流看角加速度，J = Kt × 电流 / 角加速度（重力、摩擦先扣掉）。 */
#define GIMBAL_YAW_INERTIA_KGM2        0.02f
#define GIMBAL_PITCH_INERTIA_KGM2      0.0f

/* PID。角度环：误差 deg → 目标角速度 dps；速度环：误差 dps → 电流（A）。两个模式共用一组，只能按模式 2 取。
   都是 Gimbal_test_RS05 车上调出来的（共振、四连杆间隙这些限制见那边的 notes.md）：角度环原样，
   速度环的 Kp、Ki 按 A 算，乘 0.67 / 1.84 换过来。减速箱、转子不一样，上车要重调。
   模式 1 的速度环反馈是电机转速，JM 一格 0.1 rad/s（5.7°/s），比 RS05 粗得多；模式 2 用 IMU 的角速度，不受影响。 */
#define GIMBAL_YAW_ANGLE_KP            8.0f
#define GIMBAL_YAW_ANGLE_KI            0.0f
#define GIMBAL_YAW_ANGLE_KD            0.0f
#define GIMBAL_YAW_SPEED_KP            0.0047f
#define GIMBAL_YAW_SPEED_KI            0.044f
#define GIMBAL_YAW_SPEED_KD            0.0f

#define GIMBAL_PITCH_ANGLE_KP          4.0f
#define GIMBAL_PITCH_ANGLE_KI          0.0f
#define GIMBAL_PITCH_ANGLE_KD          0.0f
#define GIMBAL_PITCH_SPEED_KP          0.0018f
#define GIMBAL_PITCH_SPEED_KI          0.018f
#define GIMBAL_PITCH_SPEED_KD          0.0f

#endif /* GIMBAL_CONFIG_H */
