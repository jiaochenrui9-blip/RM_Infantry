#ifndef GIMBAL_CONFIG_H
#define GIMBAL_CONFIG_H

/*
 * 云台参数，gimbal.c 用。正方向：yaw 俯视逆时针为正，pitch 抬头为正。
 * yaw 的 CAN ID、方向、中值底盘板也用：Chassis/ 下两个 F405 底盘工程（Chassis_3508、Chassis_JM）的 robot.c 都 include 这个文件，直接收 yaw RS05 的反馈算云台相对角。
 * 改了这三个，两块板都要重编、重烧，不然底盘跟随会对不正、平移方向会偏。
 * 标“待标定 / 待调”的值装好云台后实测，记到 notes.md 的标定记录里。
 */

/* RS05 的 CAN ID（上位机里设，1~127，两个电机要不同）。电机接在哪路 CAN 在 robot.c 里选。 */
#define GIMBAL_YAW_CAN_ID              1U
#define GIMBAL_PITCH_CAN_ID            2U

/* 方向（1 或 -1）：手转云台往正方向转时，角度和角速度都应变大，否则改成 -1。
   yaw：RS05 正转是从输出轴那面看顺时针（RS05_test 实测）。中间有齿轮也只看一件事：云台俯视逆时针转时，
   从输出轴那面看电机是逆时针（电机反转）就取 -1，顺时针就取 1。这台车是逆时针，取 -1。
   pitch：从输出轴那面看，曲柄顺时针转是抬头，取 1：从最下到最上，编码器角（−16.4 → 50°）和 IMU（−29.5 → 30°）一起变大。
   pitch 是四连杆，曲柄过了最高点方向就反过来，只能用单调的一段。 */
#define GIMBAL_YAW_DIRECTION           (-1)
#define GIMBAL_PITCH_DIRECTION         1

/* 中值：云台朝正前方 / 水平时 RS05 的角度读数（motor.position_rad，rad）。
   RS05 上电后在输出轴一圈内是绝对的（果园机器人工程实测），和 GM6020 一样写死。读数在 0~2π 还是 −π~π、
   通电时数了几圈都没关系：差的是整圈，gimbal.c 把差值折到 ±180° 时就没了。
   标法：编码器角 = 方向 × (读数 − 中值)，所以新中值 = 旧中值 + 方向 × 在基准位置读到的编码器角。
   yaw 中值为 0 时枪口朝车头读 −91°：0 + (−1) × (−91°) = +91°；
   pitch 中值为 −86° 时炮管水平读 18.5°：−86° + 18.5° = −67.5°。要更准就用 gimbal_watch.py 的 once 读 position_rad 填。 */
#define GIMBAL_YAW_ZERO_RAD            1.5882f      /* +91° */
#define GIMBAL_PITCH_ZERO_RAD          (-1.1781f)   /* −67.5° */

/* 软限位（度，编码器角，编码器 / IMU 两个模式都按它限），在机械极限基础上往里留几度。
   yaw 能 360° 转时写 -180 / 180 就是不限位。IMU 模式下底盘带着云台顶在限位上转时，
   云台会超出软限位约“底盘角速度 / 角度环 Kp”度（Kp 8、30°/s 时约 4°），余量按这个留。
   pitch：按上面的中值，机械最下 −34.9°、最上 +31.5°，各往里留 3° 多 */
#define GIMBAL_YAW_MIN_DEG             (-180.0f)
#define GIMBAL_YAW_MAX_DEG             (180.0f)  /* 360° 转时写 -180 / 180 就是不限位 */
#define GIMBAL_PITCH_MIN_DEG           (-31.0f)
#define GIMBAL_PITCH_MAX_DEG           (28.0f)

/* 电流限幅（A，RS05 的 iq）。约 0.67 N·m/A，1 A 和 GM6020 那版的 5000（约 0.68 N·m）差不多。
   先给小，调好再放开（RS05 额定 2.4 A、峰值 11 A）。 */
#define GIMBAL_CURRENT_LIMIT           1.0f
/* 角度环输出（目标角速度）限幅，度/秒 */
#define GIMBAL_SPEED_LIMIT_DPS         200.0f
/* 目标斜坡（梯形速度曲线）：指令一变，目标按最大加速度起步、最快按最大速度走，
   离指令只剩刹车距离（速度² / (2 × 最大加速度)）时按最大加速度减速，正好停在指令上。速度前馈就是目标的速度，
   起步、停下都连续变化。只限速度时目标走到头一下就停，速度前馈跟着一下没了，1 A 刹停要走好几度，所以冲过头。
   最大加速度要比电机在电流限幅下能做到的小，留出摩擦和速度环的余量：车上 yaw 在 −1 A 时刹车约 1700~2000°/s²，
   按一半左右取。需要的电流约 J × 加速度 / Kt（yaw J 约 0.02 kg·m²，Kt 0.67 N·m/A）。
   代价：阶跃多走 最大速度 / 最大加速度 的时间；指令连续变化时，目标落后指令 速度² / (2 × 最大加速度)。 */
#define GIMBAL_RAMP_DEG_PER_MS         0.1f      /* 最大速度：每毫秒（一个周期）最多走多少度，×1000 就是 °/s */
#define GIMBAL_RAMP_ACCEL_DPS2         1000.0f   /* 最大加速度，°/s² */
/* 速度前馈系数：斜坡速度乘它加到速度环目标上（再按 GIMBAL_SPEED_LIMIT_DPS 限幅）。
   1 为完整前馈，0 为关闭；对比有无前馈时改这里。 */
#define GIMBAL_SPEED_FF_RATIO          1.0f
/* pitch 重力前馈：pitch 水平时抵消重力需要的电流（A），按 cos(pitch) 缩放。
   用 tools/pitch_gravity.py 量：模式 1 以 5°/s 来回扫，上下两趟电流的平均是重力，按 FF × cos 拟合是 0.40。
   实测不是 cos 形：−10° 以下约 0.27~0.33、−6° 以上约 0.43~0.48，−8° ~ −5° 之间有个台阶
   （像机械上有东西被拉住或蹭到，还没查），填 0.40 时两边差的都在摩擦（约 ±0.15~0.25 A）以内，剩下的交给速度环积分。
   结构或配重改了要重测 */
#define GIMBAL_PITCH_GRAVITY_FF        0.40f
/* yaw 摩擦前馈：抵消 yaw 电机减速箱、轴承（上车后还有滑环）的动摩擦。摩擦跟着电机相对底盘的转速走；
   底盘转、云台对地不动时，这个转速就是 −底盘角速度，所以底盘带云台的那份摩擦也是它补。
   电流（A）= GIMBAL_YAW_FRICTION_FF × clamp(转速 / GIMBAL_YAW_FRICTION_BAND_DPS, −1, 1)
            + GIMBAL_YAW_VISCOUS_FF × 转速（°/s）。
   用 tools/yaw_friction.py 测（模式 1 匀速转，匀速段的电流就是摩擦），按测出来的 80% 左右给：
   补过头等于往运动方向推，低速时会来回找。粘住（相对转速为 0）时是静摩擦，补不了，靠速度环。先给 0（关）。 */
#define GIMBAL_YAW_FRICTION_FF         0.0f    /* 库仑项，A */
#define GIMBAL_YAW_VISCOUS_FF          0.0f    /* 粘滞项，A/(°/s) */
/* 库仑项在 ±这个转速以内线性过渡：静止时 RS05 转速读数有约 ±2.5°/s 的噪声，直接用 sgn 电流会来回跳。
   越窄，起转时补得越早，静止时电流也抖得越厉害。 */
#define GIMBAL_YAW_FRICTION_BAND_DPS   10.0f
/* 加速度前馈：电流（A）= J × 斜坡的角加速度 / Kt，两个模式都加。斜坡加速、减速要的电流直接给出来；
   没有它时这部分全靠速度环误差产生，速度环 Kp 小，云台在减速段落在斜坡后面，斜坡停了照样冲过头
   （notes.md「目标斜坡改成梯形」）。J 是转到电机这一侧的总转动惯量（kg·m²），0 就是不加。
   估小了补不全，估大了加速时会跑到斜坡前面；主机模型里 J 差三四成，超调也比不加小得多。
   运行中可以用 tools/gimbal_watch.py 的 set inertia / set pitch_inertia 改着试。
   yaw：车上 10° 阶跃刹车时 −1 A 的减速度估出 0.019~0.023（摩擦帮着刹，真值还要大一点），先取偏小的值。
   pitch：没量。量法：给一个已知电流看角加速度，J = Kt × 电流 / 角加速度（重力、摩擦先扣掉）；
   或者用 tools/pid_step.py 的 --inertia 试：“加速那一半”落后是 J 小了，超前是大了。 */
#define GIMBAL_YAW_INERTIA_KGM2        0.02f
#define GIMBAL_PITCH_INERTIA_KGM2      0.0f

/* PID。角度环：误差 deg → 目标角速度 dps；速度环：误差 dps → 电流（A）。两个模式共用一组，只能按模式 2 取。
   RS05 空载、1 A 限幅时 yaw 能到速度环 0.016 / 0.2、角度环 12（notes.md「单电机：yaw 跟着 C 板转」的「调 PID」）。
   yaw（notes.md「车上调 yaw」）：模式 2 下速度环 Kp 被炮头和电机之间那段软连接的共振（约 6~7 Hz）限住；
   角度环 12 起步快、超调大（10° 时 5°），取 8。
   pitch（notes.md「车上调 pitch、量重力」）：模式 2 的反馈在炮管上，四连杆的间隙（动起来炮管相对电机晃 6° 多）
   让速度环到 0.013 就振；模式 1 下 0.02 / 0.2 / 12 好得多（±3° 0.3~0.4 s 停稳）。 */
#define GIMBAL_YAW_ANGLE_KP            8.0f
#define GIMBAL_YAW_ANGLE_KI            0.0f
#define GIMBAL_YAW_ANGLE_KD            0.0f
#define GIMBAL_YAW_SPEED_KP            0.013f
#define GIMBAL_YAW_SPEED_KI            0.12f
#define GIMBAL_YAW_SPEED_KD            0.0f

#define GIMBAL_PITCH_ANGLE_KP          4.0f
#define GIMBAL_PITCH_ANGLE_KI          0.0f
#define GIMBAL_PITCH_ANGLE_KD          0.0f
#define GIMBAL_PITCH_SPEED_KP          0.005f
#define GIMBAL_PITCH_SPEED_KI          0.05f
#define GIMBAL_PITCH_SPEED_KD          0.0f

#endif /* GIMBAL_CONFIG_H */
