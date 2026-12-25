#ifndef GIMBAL_CONFIG_H
#define GIMBAL_CONFIG_H

/*
 * 云台参数，gimbal.c 用。正方向：yaw 俯视逆时针为正，pitch 抬头为正。
 * 电机是 YHorizon-JM 驱动板（原生协议，直接给 Iq），本体为 RS02 + 7.75:1 行星（YH-JM-6012 预设输出轴约 0.81 N·m/A，RS05 是 0.67）。
 * 中值、限位、电流限幅、斜坡加速度、PID 增益、前馈是装车后实测、调出来的，数据见 notes.md 的标定记录。
 * yaw 的节点号、方向、中值底盘板（Chassis_JM，include 的就是这个文件）也要用，改了这三个两块板都要重编、重烧。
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
   写的是折到 ±π 的值：差值本来就折到 ±180°，整圈不影响。 */
#define GIMBAL_YAW_ZERO_RAD            (-0.3801f)
#define GIMBAL_PITCH_ZERO_RAD          (-0.2857f)

/* 软限位（度，编码器角，编码器 / IMU 两个模式都按它限），在机械极限基础上往里留几度。
   yaw 能 360° 转时写 -180 / 180 就是不限位。IMU 模式下底盘带着云台顶在限位上转时，
   云台会超出软限位约“底盘角速度 / 角度环 Kp”度（Kp 8、30°/s 时约 4°），余量按这个留。
   pitch：以水平为 0，按零点修正 +3.1° 后对应旧硬限位约 −17.0° ~ +5.7°，各往里留 3°（上电先在 mode 0 手推核对两端硬限位） */
#define GIMBAL_YAW_MIN_DEG             (-180.0f)
#define GIMBAL_YAW_MAX_DEG             (180.0f)  /* 360° 转时写 -180 / 180 就是不限位 */
#define GIMBAL_PITCH_MIN_DEG           (-13.9f)
#define GIMBAL_PITCH_MAX_DEG           (2.7f)

/* 电流限幅（A，JM 的 Iq），限的是 PID 加前馈的总电流，两个轴共用。RS02 本体输出轴约 0.81 N·m/A，手册额定 7 A、6 N·m；空载起转约 0.3 A。
   手推云台时能顶住的最大力就是它：3 A 约 2.4 N·m，实测手一推就顶满，再偏多少只看推多久（6~46°）；5.5 A 约 4.5 N·m。
   要比大阶跃的峰值高（yaw 60°、120° 阶跃实测约 2.5 A）：加速时顶住限幅，欠的电流会攒进速度环积分，减速时放不完就冲过头。 */
#define GIMBAL_CURRENT_LIMIT           5.5f
/* 角度环输出（目标角速度）限幅，度/秒 */
#define GIMBAL_SPEED_LIMIT_DPS         450.0f
/* 目标斜坡（梯形速度曲线）：指令一变，目标按最大加速度起步、最快按最大速度走，
   离指令只剩刹车距离（速度² / (2 × 最大加速度)）时按最大加速度减速，正好停在指令上。速度前馈就是目标的速度，
   起步、停下都连续变化。只限速度时目标走到头一下就停，速度前馈跟着一下没了，限幅电流刹停要走好几度，所以冲过头。
   最大加速度要比电机在电流限幅下能做到的小，留出摩擦和速度环的余量；需要的电流约 J × 加速度 / Kt（Kt 见 gimbal.c）。
   加速度一换，加速度前馈的电流就跳一下，会敲响 yaw 约 33 Hz 的弹性（见 yaw 摩擦前馈那段），加速度越大敲得越响。
   代价：阶跃多走 最大速度 / 最大加速度 的时间；指令连续变化时，目标落后指令 速度² / (2 × 最大加速度)。 */
#define GIMBAL_RAMP_DEG_PER_MS         0.35f     /* 最大速度：每毫秒（一个周期）最多走多少度，×1000 就是 °/s */
#define GIMBAL_RAMP_ACCEL_DPS2         1500.0f   /* 最大加速度，°/s² */
/* 速度前馈系数：斜坡速度乘它加到速度环目标上（再按 GIMBAL_SPEED_LIMIT_DPS 限幅）。
   1 为完整前馈，0 为关闭；对比有无前馈时改这里。 */
#define GIMBAL_SPEED_FF_RATIO          1.0f
/* pitch 重力前馈：pitch 水平时抵消重力需要的电流（A），按 cos(pitch) 缩放。
   实测：RM-Tuner 给 pitch 发 ±5° 正弦（0.5 Hz、1 Hz 各 10 s），取动得快的那段，同一个角度上往上、往下的电流求平均，
   动摩擦正好抵消：两次 0.188、0.190 A，编码器角 −9.5° ~ −2° 里每格 0.15~0.21 A。
   云台上装、拆东西重心就变，要重测：多装一个电池盒时是 0.43 A。 */
#define GIMBAL_PITCH_GRAVITY_FF        0.19f
/* pitch 摩擦前馈：按斜坡速度 ramp_dps 的方向给纯开环库仑补偿，不引入反馈、不激发 15 Hz 弹性模态。
   公式：GIMBAL_PITCH_FRICTION_FF × clamp(ramp_dps / GIMBAL_PITCH_FRICTION_BAND_DPS, −1, 1)，填 0 关闭。
   实测动摩擦约 0.33 A（最小单格 0.285 A），按保守比例给并放宽过渡带，避免 50 Hz 鼠标慢推和临停撤力敲响 15 Hz 模态。 */
#define GIMBAL_PITCH_FRICTION_FF       0.12f
#define GIMBAL_PITCH_FRICTION_BAND_DPS 50.0f
/* yaw 摩擦前馈：抵消 yaw 电机减速箱、轴承（上车后还有滑环）的动摩擦。摩擦跟着电机相对底盘的转速走；
   底盘转、云台对地不动时，这个转速就是 −底盘角速度，所以底盘带云台的那份摩擦也是它补。
   电流（A）= GIMBAL_YAW_FRICTION_FF × clamp(转速 / GIMBAL_YAW_FRICTION_BAND_DPS, −1, 1)
            + GIMBAL_YAW_VISCOUS_FF × 转速（°/s）。
   测法：模式 1 匀速转，匀速段的电流就是摩擦（Gimbal_test_RS05 的 tools/yaw_friction.py）；或者从大阶跃的波形里扣掉惯性电流再按转速分档。
   实测随转速涨，约 0.5 A + 0.001~0.0016 A/(°/s) × 转速，和云台上装多少东西无关。粘滞项按斜率的上限给，
   顺带垫上一点没补的库仑摩擦，阶跃冲得更少。
   补过头等于往运动方向推，低速时会来回找。粘住（相对转速为 0）时是静摩擦，补不了，靠速度环。
   它按电机的实际转速给，是正反馈：电机和 IMU 之间有约 33 Hz 的弹性（阶跃时两边的转速反着晃），补多了会把压住这个振荡的阻尼抵掉。
   所以库仑项先给 0（关），要开从小的加起，看转动和停下时电流里约 30 ms 一个的锯齿有没有变大。 */
#define GIMBAL_YAW_FRICTION_FF         0.0f    /* 库仑项，A */
#define GIMBAL_YAW_VISCOUS_FF          0.0015f /* 粘滞项，A/(°/s) */
/* 库仑项在 ±这个转速以内线性过渡，静止时转速读数的噪声就不会让电流来回跳。越窄，起转时补得越早，静止时电流也抖得越厉害：
   JM 的转速一格 0.1 rad/s（5.7°/s），宽度里只有一两格时，仿真里停稳后会自激。 */
#define GIMBAL_YAW_FRICTION_BAND_DPS   50.0f
/* 加速度前馈：电流（A）= J × 斜坡的角加速度 / Kt，两个模式都加。斜坡加速、减速要的电流直接给出来；
   没有它时这部分全靠速度环误差产生，速度环 Kp 小，云台在减速段落在斜坡后面，斜坡停了照样冲过头。
   J 是转到电机这一侧的总转动惯量（kg·m²），0 就是不加。估小了补不全，估大了加速时会跑到斜坡前面。
   yaw：大阶跃里同一转速下加速、减速段的电流差 ÷ 角加速度差 × Kt（摩擦一样，差的只有惯性那份）。
   云台上装着树莓派和充电宝时算出 0.034~0.035，不装时约 0.021，装、拆东西就要重测。
   填小了减速段刹不住，实际角跑到斜坡前面，停下时冲过头：实际 0.034、填 0.024 时，80° 阶跃减速段超前 2.2~2.8°，冲 0.8~1.4°。
   J 越大，加速度一换电流跳得越高。
   pitch：6° 阶跃从加速、减速段的电流差估出约 0.009，填 0：没加摩擦前馈时试过 0.008，往下的阶跃减速段
   摩擦本来就在刹车，前馈再刹，斜坡走完时离目标还差 0.85° 就停住了；加了摩擦前馈以后没再试。 */
#define GIMBAL_YAW_INERTIA_KGM2        0.034f
#define GIMBAL_PITCH_INERTIA_KGM2      0.0f

/* 模式 2 下 yaw 速度环反馈里，底盘自转角速度的低通时间常数，ms（gimbal.c 的 Gimbal_YawRateFeedback）。
   分界频率 = 1000 / (2π × 它)，10 ms 是 16 Hz：比它慢的跟 IMU，比它快的跟电机转速。
   底盘加速、减速时低通一直落后 加速度 × 时间常数，云台偏出 落后量 / 角度环 Kp 度才抵得掉，加大速度环增益没有用：
   32 ms、底盘按 720 °/s² 起转时落后 23 °/s，角度环 Kp 14，光这一项就要偏 1.6°（实车起转偏 1.9~2.0°）。
   所以要小；但太小，33 Hz 的弹性又混进速度环（0 就是直接用 IMU 角速度，见 PID 那段）。
   仿真里 6~12 ms 离自激最远，更小、更大都变近。10 ms、速度环 0.03 / 0.30、角度环 15 实车起转偏 0.8~1.1°，稳转不抖。 */
#define GIMBAL_YAW_CHASSIS_TAU_MS      10.0f

/* PID。角度环：误差 deg → 目标角速度 dps；速度环：误差 dps → 电流（A）。两个模式共用一组。
   yaw 两个模式的反馈不同（模式 2 的角度环用 IMU 对地角，速度环用电机转速加底盘自转），按模式 2 取；
   pitch 两个模式都用编码器角和电机转速，是同一个环（用 IMU 反馈时增益一大就在传动里约 15 Hz 的弹性上自激，见 notes.md）。
   电机转速 JM 一格 0.1 rad/s（5.7°/s），比 RS05 粗得多，两个轴、两个模式的速度环都用它。
   yaw 速度环 Kp 跟着 J 定：J 大了 Kp 不加，响应变慢、阻尼变小。
   yaw 推不推得动看两个乘积：角度环 Kp × 速度环 Kp 是推开 1° 马上回多少 A，角度环 Kp × Ki 是之后每秒再加多少 A。
   电机和 IMU 之间那段约 33 Hz 的弹性拟合出来是 3~13 N·m/°，比控制给的硬得多：推着软是控制软，不是机械软。
   增益能加多大看速度环用哪个反馈：直接用 IMU 角速度时，J 约 0.021、速度环 0.022 / 0.18、角度环 12 在车上就高频自激；
   用 Gimbal_YawRateFeedback 时，先碰到的是电机转子在传动间隙里来回撞，约 72 Hz：低通 32 ms、速度环 0.04 / 0.30、角度环 14，
   小陀螺稳转时电流抖到 RMS 1~2 A、峰值 3~4.5 A，停转以后还会接着抖。云台几乎不跟着动，IMU 上看不出来，方波里也没有，
   所以加增益要开着小陀螺看电流。
   松手会甩到另一边：推的时候攒的 I 项，要反着偏一段才放得完。
   pitch 这组的阶跃结果见 notes.md 的标定记录。 */
#define GIMBAL_YAW_ANGLE_KP            15.0f
#define GIMBAL_YAW_ANGLE_KI            0.0f
#define GIMBAL_YAW_ANGLE_KD            0.0f
#define GIMBAL_YAW_SPEED_KP            0.03f
#define GIMBAL_YAW_SPEED_KI            0.30f
#define GIMBAL_YAW_SPEED_KD            0.0f

#define GIMBAL_PITCH_ANGLE_KP          14.0f
#define GIMBAL_PITCH_ANGLE_KI          0.0f
#define GIMBAL_PITCH_ANGLE_KD          0.0f
#define GIMBAL_PITCH_SPEED_KP          0.020f
#define GIMBAL_PITCH_SPEED_KI          0.25f
#define GIMBAL_PITCH_SPEED_KD          0.0f

#endif /* GIMBAL_CONFIG_H */
