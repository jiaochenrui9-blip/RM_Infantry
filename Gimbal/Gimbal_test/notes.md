# Gimbal_test 笔记（云台测试工程）

> 本工程的进度与注意事项。跨模块约定（分层、接口、单位、正方向、CAN 分配、C 板引脚）见 `RM_Infantry/notes.md`；驱动移植细节和验证记录见本目录 `README.md`；BMI088 / Attitude 的接入说明见 `Shared/Devices/BMI088/README.md`。
> 最后更新：2026-12-14 目录整理：本工程从 `Test_Module/Gimbal/Gimbal_test` 挪到 `Gimbal/Gimbal_test`，CMake 的 `SHARED_DIR` 改成 `../../Shared`；代码没改，`.bin` 和挪之前逐字节相同，不用重烧。文中还在用的路径改了，旧记录里的路径按根目录 notes「2026-12-14 仓库目录重新分类」那节的对照表找。2026-11-21（板间 0x110 降到 100 Hz：robot.c 按 tick 差每 `CHASSIS_LINK_PERIOD_MS` 发一帧，和 Gimbal_test_RS05 一起改的；ARM 0 警告，HostTest 15 过 1 跳过；没上板。见「板间通信」，细节在根目录 notes 最后一节）。2026-11-07（更正「换 RS05」的「中值（零点）」：11-04 写的"上电可能差整数个 46.45°"是错的，用户的果园机器人工程实测过 RS05 上电位置在输出轴一圈内是绝对的，中值能像 GM6020 那样写死）。2026-11-05（v2 第 3 步加热恒温：用户第一版审查出 12 处要改，用户让 Claude 改好了，ARM 编译无警告、主机模型里符合预期，还没上板，见「第 3 步进度」。2026-11-04 定了接口，.ioc 配好 TIM10 并生成。11-04 早些时候：云台电机可能换成 RS05：驱动写好放在 Shared/Devices/RS05，本工程还是 GM6020、代码没动；换的步骤见「换 RS05」）

## 当前状态

- .ioc：CAN1 已改到 PD0/PD1；SPI1 + DMA、BMI088 片选和数据就绪输入已配置；IMU 加热的 TIM10_CH1（PF6，21 kHz PWM）2026-11-04 配好并生成，ins 在用。IST8310 的 I2C3 还没配。
- App：编码器定角度（v1，2026-10-29 加了速度前馈）+ ins（v2 第 1 步）+ 云台 IMU 模式（v2 第 2 步），共 790 行。v1 主机闭环模型测试通过（见 README）。**云台还没接电机上板**：方向、中值、限位、PID 都是占位值。
- v2（IMU 定角度）接口 2026-10-29 已定，见「v2 接口」一节；用户自己写第一版。第 1 步 ins 已改好并接入 robot.c。2026-10-30 首次上板（只接调试器 3.3 V、没接电机）：程序正常跑，ins 桌面验收全部通过（单位矩阵下符号都符合约定），C 板轴向对应到实物的哪条边待用户确认，见「第 1 步进度」。第 2 步（云台 IMU 模式）2026-10-31 用户写了第一版，Claude 按审查意见改好：ARM 清理编译无警告（FLASH 36568 B、RAM 3376 B），主机模型测试通过；**还没上板**，见「第 2 步进度」。
- v2 第 3 步（IMU 加热恒温，C 板 TIM10_CH1 / PF6）：2026-11-04 定接口、改 .ioc，用户写了第一版。11-05 审查出 12 处要改，最要紧的是标定完以后温度一出范围就重新标定，且第二次标定会把零偏写成 0；用户让 Claude 改好。ARM 清理编译无警告（FLASH 40384 B、RAM 3520 B），主机模型里接 24 V 约 40 s 到温、之后 valid 一直是 1；**还没上板**，上板要接 24 V（加热电源只来自 24 V），见「第 3 步进度」。
- 之前带 IMU 模式的完整版（935 行）备份在 `Gimbal/Backup/App_full_2026-10-27`，不参与编译。用户觉得变量太多、太乱，所以重写成现在这版；反思写进了全局 CLAUDE.md。v2 以新接口为准，备份只作参考。
- 2026-11-01 用户把 yaw 软限位改成 ±180（不限位）。
- 板间通信（双板，云台板每 1 ms 给底盘板发底盘指令）：2026-11-03 定了接口，见「板间通信」一节。`chassis_link.c/.h` 已从 Chassis_test 搬到 `Shared/Link`（两块板共用一份），本工程 CMake 已加；同日用户写了第一版（`ChassisLink_SendCmd`、gimbal_test、robot.c），审查发现 vx 的高字节写错（1 m/s 收成 0.488、−0.5 收成 +0.012）、联锁看的是指令模式而不是实际模式；用户让 Claude 按审查改好：ARM 清理编译无警告（FLASH 37112 B、RAM 3384 B），主机往返、联锁测试全过；**还没上板**，见「板间通信」的「第一版审查」。
- 2026-11-04：云台电机可能从 GM6020 换成灵足 RS05。用户让先把旧 RS05 工程（`C:\Clion\RS05`）按云台需要改好、驱动搬进 `Shared/Devices/RS05`，**本工程先不动，还是 GM6020**。同日用户想在 CLion 里看到它，CMake 加了 rs05.c 和 include 目录，没有代码调用，固件和加之前逐字节相同。换的时候按「换 RS05」改。
- 遥控器（DR16 + robot_cmd，取代调试器用的 gimbal_test_cmd）：2026-11-04 定了接口，见「遥控器：DR16 + robot_cmd」一节；用户写第一版。.ioc 的 USART3 等 IMU 加热、USB 两项提交后由 Claude 改。DR16 手册还没放进 `docs/硬件资料/`。

## 已知问题 / 坑

1. CAN1 引脚：已改为 PD0/PD1（原来 PB8/PB9 是错的）。
2. 驱动里 `speed_rpm`、`total_encoder` 和输出电流都乘了 `motor_direction`，但 `encoder`（0~8191 原始值）没乘 → `Gimbal_AxisRead()` 里自己乘了方向。
3. `DJI_Motor_GetFeedback()` 返回 0 表示没有新帧、不填结构体 → `Gimbal_AxisRead()` 直接返回，沿用上一次的值。
4. GM6020 用电流控制（0x1FE/0x2FE）：固件 ≥1.0.11.2，并在 RoboMaster Assistant（≥2.7）里打开电流环。手册没写未打开时收到 0x1FE 会怎样；“有反馈但不动”先查这个。
5. `motor_control` 的位置模式以第一次进入位置模式时的位置为零点，只能用编码器和 rpm 做反馈，不适合云台 → 云台电机设成 `MOTOR_MODE_CURRENT`，串级 PID 在 gimbal.c 里算。
6. 调试器暂停时控制帧停发，GM6020 会不会保持最后的电流手册没写，第一次上电用小电流限幅试一下。
7. 锁定：闭环时电机掉线，或 IMU 模式下 `ins_feedback.valid` 变 0 → 锁在 RELAX（`gimbal_fault = 1`），要先把 `gimbal_test.mode` 改成 0 再改回去。上电时电机还没反馈就要求闭环、ins 还没 valid 就切 IMU 模式，同样会锁住。v2 第 3 步加了加热以后，ins 要先升温再标定 5 s：接 24 V 时上电后多久 valid 待实测（主机模型里约 40 s），没接 24 V 要等 `INS_HEAT_TIMEOUT_MS`（120 s）超时再加 5 s。
8. `Robot_Init()` 里配置类错误（ID 冲突、注册失败）会进 `Error_Handler()`（关中断死循环），现象是板子像“死了”。
9. 斜坡：不限位的轴（限位写成 ±180）按最短方向走；有限位的轴不跨 ±180°，避免从背面绕（旧版有这个问题，已修）。v2 起目标先在编码器系里拉回限位内再走斜坡，所以从限位外进闭环时目标直接拉回限位，不再按斜坡走回来（主机模型：pitch 靠在 -20°、软限位 -15° 时进闭环，最多到 -14.8°，v1 是 -14.4°）。
10. IMU 模式下底盘带着云台顶在限位上转时没有前馈（diff = 0），云台会超出软限位约“底盘角速度 / 角度环 Kp”（主机模型：Kp 8、底盘 30°/s 时 3.8°，底盘停下后回到限位）。软限位余量按这个留，或调大角度环 Kp；yaw 有滑环（±180）就没有这个问题。
11. 只接调试器 3.3 V 时 CAN 用不了：CAN 收发器的 VCC 接 VCC_5V（24 V 或 USB 才有），发出的显性位读回来是隐性，CAN1 几毫秒内进入 bus-off（2026-10-30 实测：TEC 248、最近错误“显性位错误”）。.ioc 里两路 CAN 的 Automatic Bus-Off Management 都没开，bus-off 后不会自己恢复：先接调试器、后上 24 V 时要复位一次板子，或者以后在 .ioc 里打开它。

## 代码结构

```
Gimbal_test/App/
├── robot.c / robot.h            装配层：robot_can1/2、初始化顺序、1 ms 调度、CAN 接收回调
├── gimbal/
│   ├── gimbal.c / gimbal.h      云台模块（合并时整个文件夹搬走）
│   └── gimbal_config.h          ID、方向、中值、限位、限幅、斜坡、速度前馈、重力前馈、PID
├── ins/
│   ├── ins.c / ins.h            惯导：BMI088 采样、标定、换坐标、姿态解算（v2 第 1 步）；IMU 加热恒温（第 3 步）
│   └── ins_config.h             安装矩阵、恒温目标、加热 PI、到温超时
└── test_cmd/
    └── gimbal_test_cmd.c / .h   调试器指令源（合并后由 robot_cmd 取代）
Shared/Algorithm/user_math.*     Math_Clamp、Math_WrapDeg180
Shared/Link/chassis_link.*       板间通信，和底盘板共用一份：云台板只调 ChassisLink_SendCmd
Shared/Devices/RS05/rs05.*       RS05 驱动：编了但还没调用，换 RS05 时用（见「换 RS05」）
```

`Robot_Loop()` 每 1 ms：`INS_Update` → `INS_GetFeedback` → `Gimbal_SetImu` → `Gimbal_GetFeedback` → `GimbalTestCmd_Update` → `Gimbal_SetCmd` → `Gimbal_Update` → 每路 CAN `SendAll` 一次 → `ChassisLink_SendCmd` 把底盘指令发给底盘板。HAL 的 SPI 完成 / 出错回调也在 robot.c，转给 BMI088 驱动。

主机测试在 `Sim/HostTest`（2026-11-03 合进 main）：电脑上编译 gimbal.c、gimbal_test_cmd.c、DJI 驱动、PID、user_math、chassis_link 的真代码，接两个刚体轴 + 底盘 + 理想 IMU 的模型，16 个场景（RELAX、阶跃、斜坡前馈、限位、扶住松手、IMU 自稳、跨 ±180°、模式切换、各种锁定、滑环一直转、板间指令和跟随 / 小陀螺降级）。按 `gimbal_config.h` 的 yaw 限位自动选场景，有限位 / 不限位都应 0 失败。**改了 gimbal / test_cmd / DJI 驱动 / chassis_link 就跑一遍**，用法见其 README。以前 notes 里记的“主机模型测试”是临时目录里的版本，以这个为准。滑环一直转时纯 P 会有稳态落后（模型里 360°/s 约 1.5°），见 README 第 5 节。

gimbal.h 对外：`GimbalMode_e`（RELAX / ENCODER / IMU）、`GimbalCmd_t`（模式 + 两个目标角，坐标系跟着模式走）、`GimbalFeedback_t`（模式 + 编码器角、IMU 角各两个），以及 Init / SetImu / SetCmd / Update / GetFeedback 五个函数。gimbal.h include ins.h 只为用 `InsFeedback_t` 类型。

gimbal.c 内部每个轴一个 `GimbalAxis_t`（9 个字段）：电机、中值、上下限位、角度环和速度环 PID、编码器角、电机角速度、斜坡后的目标（存在本模式的坐标系里，IMU 模式下是对地的角）。IMU 数据存一份 `gimbal_imu`。`Gimbal_Update` 按模式分两支，各显式调两次 `Gimbal_AxisControl`，只是传的反馈不同；RELAX 不调，电流为 0。方向存在 `motor.motor_direction`，环的输出就看 `angle_pid.out` / `speed_pid.out`，不另存。速度环目标 = 角度环输出 + 速度前馈（斜坡每毫秒走的角度换算成 dps），再限幅到 `GIMBAL_SPEED_LIMIT_DPS`，看 `speed_pid.target`。

## 怎么用（CLion 调试器）

| 变量 | 内容 |
|---|---|
| `gimbal_test` | 指令：`gimbal_mode`（0 无力 / 1 编码器闭环 / 2 IMU 闭环；2026-11-03 用户从 `mode` 改名）、`yaw_deg`、`pitch_deg`（模式 1 相对底盘，模式 2 相对地面）；底盘（经板间 CAN 发给底盘板）：`chassis_mode`（0 无力 / 1 不跟随 / 2 跟随 / 3 小陀螺）、`vx_mps`、`vy_mps`（云台坐标系：沿枪口、枪口左边为正）；方波：`yaw_square_deg`、`pitch_square_deg`（幅值，0 为不加）、`square_period_ms` |
| `gimbal_yaw`、`gimbal_pitch` | 每个轴：`angle_deg`、`rate_dps`、`target_deg`、`speed_pid.target`（目标角速度，含前馈）、`angle_pid.out`（其中角度环的部分）、`speed_pid.out`（电流）、`motor.encoder`（原始编码器） |
| `gimbal_mode`、`gimbal_fault` | 实际模式、是否被锁定（电机掉线，或 IMU 模式下 IMU 失效） |
| `gimbal_imu` | 云台收到的 IMU 数据（`Gimbal_SetImu` 拷进来的 `InsFeedback_t`），应和 `ins_feedback` 一样 |
| `ins_feedback` | IMU 输出：`valid`、`yaw_deg`、`pitch_deg`、`yaw_rate_dps`、`pitch_rate_dps`（已按全车约定） |
| `ins_init_status`、`ins_calibrate_count`、`ins_last_tick` | BMI088 初始化结果（0 正常，见 `BMI088_Status_t`）；标定进度（到温后数到 5000 为止，升温时停在 0）；最后一次样本的 tick（正常时跟着 HAL tick 走） |
| `ins_bmi088_temp_pid` | IMU 加热：`target` 目标温度、`actual` 最近读到的温度（℃）、`out` 占空比（0~1）；实际写进去的是 `htim10.Instance->CCR1`（0~1000）。只接调试器或 USB 时加热没电 |
| `BMI088_DATA` | 驱动里的原始数据（C 板坐标系）：`acc_g`、`gyro_dps`（已减零偏）、`gyro_offset`。标定 C 板轴向时看它 |

流程：上电 → RELAX 下手转标定中值和方向 → `gimbal_test.gimbal_mode` 改成 1（IMU 模式改成 2，等 `ins_feedback.valid` 变 1 再切：要先升温再标定，见已知问题第 7 条）→ 再改 `yaw_deg` / `pitch_deg`。改 mode 时目标会自动同步成新模式下的当前角，所以要先切模式、再改目标。

## 版本规划

- **v1 编码器定角度**：代码已完成，待上板标定和调参。
- **v2 IMU 定角度**：接口已定（见下一节），分三步：ins（已完成，桌面验收通过）→ 云台 IMU 模式（代码 10-31 改好、主机模型测试通过；上板验收要等 v1 调通、C 板装到云台）→ 加热恒温（2026-11-04 定接口、.ioc 已配；用户第一版 11-05 审查后由 Claude 改好，主机模型里符合预期，待上板验收，要接 24 V）。
- **v3 遥控器**：2026-11-04 定接口（DR16 驱动 + robot_cmd，见「遥控器：DR16 + robot_cmd」），用户写第一版。
- **板间通信（双板）**：2026-11-03 定了云台板发底盘指令的接口（见「板间通信」），用户写；两块 C 板就能验收，不用电机。
- **合并准备**：定单板 / 双板；按根目录 notes.md 的 CAN 表分配负载。

## v2 接口（2026-10-29 定，用户自己写第一版）

分三步，每步单独验收：

1. **ins 模块**：BMI088 + 姿态解算。C 板单独放桌上就能测，不依赖云台，现在就能写。
2. **云台 IMU 模式**：代码可以先写；上板验收等 v1 调通、C 板装到云台后再做。两个模式用同一套串级 PID，PID 没调好时两边的问题会叠在一起。
3. **加热恒温**：2026-11-04 定接口（见本节最后）。C 板单独放桌上、接 24 V 就能测。

按 **C 板装在 pitch 上、随枪管俯仰** 设计。如果装在 yaw 上，IMU 测的是 yaw 平台的姿态，pitch 的 IMU 角要改成 IMU 角 + 编码器角，到时重定。

数据流：BMI088（DMA）→ ins（乘安装矩阵 → `Attitude_Update` → 换成全车约定）→ robot.c 把 `INS_GetFeedback` 的结果原样传给 `Gimbal_SetImu` → gimbal。gimbal.h include ins.h 只为用 `InsFeedback_t` 这个类型，不调 ins 的函数（根目录 notes 第 2 节规则 1 的例外）。

`Robot_Loop()` 每 1 ms（第 2 步之后）：`INS_Update` → `INS_GetFeedback` → `Gimbal_SetImu` → `Gimbal_GetFeedback` → `GimbalTestCmd_Update` → `Gimbal_SetCmd` → `Gimbal_Update` → 每路 CAN `SendAll`。

### 第 1 步：ins（App/ins/ins.h、ins.c、ins_config.h）

```c
/* ins.h */
typedef struct
{
    uint8_t valid;              /* 1：初始化成功、标定完、最近 10 ms 内有新样本 */
    float yaw_deg;              /* 俯视逆时针为正，-180~180。没有磁力计：以上电朝向为 0，会漂 */
    float pitch_deg;            /* 抬头为正 */
    float yaw_rate_dps;         /* 绕竖直轴的角速度 */
    float pitch_rate_dps;       /* 绕 pitch 轴（云台头 y 轴）的角速度，抬头为正 */
} InsFeedback_t;

/* 只做 BMI088_Init（阻塞约 85 ms）。返回 BMI088_Status_t，0 为成功；失败时 valid 一直为 0，编码器模式照常用。 */
uint8_t INS_Init(SPI_HandleTypeDef *hspi);
/* 每 1 ms 调一次：先处理上个周期 DMA 读回的样本，再 BMI088_StartSample() 启动下一次。
   前 1000 个样本（约 1 s，整车静止）求陀螺仪零偏，之后才解算。 */
void INS_Update(uint32_t now_tick);
void INS_GetFeedback(InsFeedback_t *feedback);
```

```c
/* ins_config.h */
/* 安装矩阵：v_head = M · v_board。云台头坐标系：x 朝枪口、y 朝左、z 朝上（云台在中值、水平时）。
   每行只有一个 ±1：第 i 行 = 云台头第 i 轴是 C 板的哪个轴、什么符号。待标定 */
#define INS_INSTALL_MATRIX  {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}
```

- 安装矩阵代替旧版的 `ROBOT_IMU_PITCH_USE_ROLL` 开关和几个符号宏，C 板怎么装都只改这一处。
- 零偏标定（用户第一版的做法，比原定的阻塞 `BMI088_CalibrateGyro` 好）：在 `INS_Update` 里用前 1000 个 DMA 样本求平均，`BMI088_SetGyroOffset()` 写回驱动。Robot_Init 不卡住，标定期间云台、CAN 照常跑；以后加热只是在标定前多一个阶段。
- ins.c 内部 static：`INS_Init` 的返回值、标定计数（阶段由它决定：前 1000 个样本标定，之后解算）、最后一次样本的 tick、标定用的角速度和加速度累加和、`InsFeedback_t`。dt 用宏写死 0.001f。
- 初始姿态：标定时顺便累加加速度，标定结束用平均值（转到云台头坐标系后）调 `Attitude_InitFromAcc`，roll / pitch 由重力算、yaw = 0，所以标定完姿态就是对的，不用预热。平均加速度不在 0.8~1.2 g 时清零重新标定。
- `valid` = 初始化成功 && 标定完 && 最近 10 ms 内有新样本，初值 0，每次 `INS_Update` 都重算。
- `INS_Update`：不管有没有新样本，最后都要 `BMI088_StartSample()`，不能提前 return。有新样本 → `BMI088_ProcessSample` + `BMI088_GetData`（C 板坐标系）→ 标定阶段累加；之后：局部副本里的 `gyro_dps`、`acc_g` 原地乘安装矩阵 → `Attitude_Update(&副本, NULL, dt)` → 换成全车约定写进 feedback。
- 故障恢复：`BMI088_Init` 失败就一直无效，不在 1 ms 循环里重试（它里面的 HAL_Delay 共约 85 ms，会卡住云台控制）；单次 SPI / DMA 出错由驱动处理（错误回调置 ERROR，下一次 `BMI088_StartSample` 自动复位重试）；一直没样本就靠 10 ms 超时让 valid 变 0，恢复后自动回到 1。ins 不锁定，锁定由云台的 `gimbal_fault` 做。
- 换成全车约定（gx、gy、gz 为云台头坐标系的陀螺仪）：`yaw = Attitude 的 yaw`；`pitch = −Attitude 的 pitch`，`pitch_rate = −gy`；`yaw_rate = cos(pitch)·gz + sin(pitch)·gx`。
- robot.c：`Robot_Init()` 里在 `DJI_MotorManager_Start()` 之前 `(void)INS_Init(&hspi1)`；`Robot_Loop()` 第一步 `INS_Update(now)`；`HAL_SPI_TxRxCpltCallback` / `HAL_SPI_ErrorCallback` 转给 `BMI088_SPI_TxRxCpltCallback` / `BMI088_SPI_ErrorCallback`。
- CMake 加 `App/ins/ins.c` 和 include 目录 `App/ins`（BMI088.c、Attitude.c 已经在里面）。.ioc 不用改。

容易错的地方：

1. 安装矩阵必须是旋转（右手系，行列式 +1）。只把一个轴取反会变成镜像：转动时陀螺仪往一个方向积分，停下后加速度计又把角度慢慢拉到反方向。做法：先定 z（云台水平静止时读 +1 g 的轴）和 x（朝枪口的轴），再按 y = z × x 定 y。
2. C 板上 BMI088 的轴向在用户手册的 IMU 章节里没写，要实测：看 `BMI088_DATA.acc_g` 哪个轴朝上时读 ≈ +1；按右手定则转板子，看 `BMI088_DATA.gyro_dps` 哪个轴为正。
3. 矩阵乘在 Mahony 之前：gyro、acc 两个向量先转到云台头坐标系再喂给 `Attitude_Update`，不要解算完再换欧拉角（C 板竖着装时，C 板系的欧拉角在 pitch ±90° 附近奇异）。
4. pitch 取负的原因：`Attitude` 是 ZYX 欧拉角，在 x 前、y 左、z 上的坐标系里绕 +y 正转是低头。yaw 绕 +z 正转本来就是俯视逆时针，不用改。
5. yaw 角速度不能只用 gz：云台抬头 θ 时，竖直轴在云台头坐标系里是 (sin θ, 0, cos θ)，只用 gz 会小 cos θ 倍（20° 时小 6%）。这里用 IMU 自己的 pitch，没算 roll，平地上够用。
6. 初始姿态：`Attitude_InitializeQuaternion` 要求磁场在 30~70 µT，没有磁力计用不了。从单位四元数起步时 roll / pitch 靠加速度计拉回来，时间常数约 1/Kp = 0.5 s（主机测试：低头 15° 起步，0.5 s 到 63%，约 2.5 s 到位）。陀螺仪的平均值只是零偏，不含姿态信息，初始化四元数要用加速度的平均值。
7. 零偏标定时整车不能动：被碰了零偏就算错，yaw 会明显漂，重新上电即可。

桌面验收（C 板单独放桌上，先用单位矩阵）：

1. `INS_Init` 返回 0（1 / 2 是 ID 不对，4 是 SPI 出错，5 是配置回读不对）。
2. 静止：`ins_last_tick` 跟着 HAL tick 走（说明每毫秒都有新样本）；`ins_calibrate_count` 约 1 s 数到 1000，同时 `valid` 变 1，之前一直是 0；pitch 稳定。
3. 记下 C 板轴向（见上面第 2 条），按“C 板平放在桌上”写安装矩阵，让 x 前、y 左、z 上。
4. 手转板子：俯视逆时针 → `yaw_deg` 增大、`yaw_rate_dps` 为正；x 轴那头抬起 → `pitch_deg` 增大、`pitch_rate_dps` 为正；转 90° 再转回来，角度也跟着变 90° 再回来。
5. 静止 1 分钟，记 yaw 漂了多少（没有恒温时漂得明显是正常的，见第 3 步）。

#### 第 1 步进度

- 2026-10-29 用户写了第一版（原样备份在 `Test_Module/Gimbal/Backup/ins_v0_2026-10-29`）。审查发现：没有启动 DMA 采样；valid 一上来就是 1 且不再更新；函数名和头文件不一致（robot.c 一调用就链接失败）；没用安装矩阵，pitch 和 pitch_rate 符号反，yaw_rate 只用 gz；`ins_Error` 置的 INITING 状态没有代码处理；没接入 robot.c。零偏标定的计数和求平均是对的。
- 同日用户让 Claude 按审查意见改好：重写 ins；`Shared/Algorithm/Attitude` 加 `Attitude_InitFromAcc`；robot.c 接入 `INS_Init` / `INS_Update` 和两个 SPI 回调；CMake 把 ins.c 放进 `target_sources`，加 include 目录 `App/ins`。
- 验证：ARM 清理编译无警告（FLASH 36124 B、RAM 3352 B）。主机测试用 ins.c 原文件 + 真 Attitude.c + 模拟 BMI088（测试代码在临时目录，不在工程里），单位矩阵和“C 板竖装”矩阵各 21 项全部通过：标定中 valid = 0；第 1000 个样本处理完 valid = 1，此刻 pitch 已是真值；零偏估计准确；抬头时 pitch_rate 为正；抬头 20° 时 yaw_rate = 30.000；最后一个样本之后 11 ms valid 变 0，恢复后自动回 1；初始化失败、加速度全 0 时一直无效。故意用错安装矩阵时测试会失败。
- 2026-10-30 首次上板（只接调试器 3.3 V，板子静止）：用 OpenOCD 读内存、不停核，板子 Flash 与 CLion 编出的 ELF 逐字节一致。主循环每 1 ms 正常跑（`robot_last_tick` 跟着 HAL tick），没有 HardFault 记录；时钟 168 MHz，PD0 / PD1 是 AF9。`ins_init_status` = 0（加速度计 ID 0x1E、陀螺仪 ID 0x0F），标定完成，`valid` = 1，`ins_last_tick` 与 HAL tick 相同。桌面验收第 1、2 条通过；数据见标定记录。
- 2026-10-30 手转测试（单位矩阵，OpenOCD 不停核约 32 Hz 连续读 `ins_feedback`、`ATTITUDE_DATA`、`BMI088_DATA`）：
  - 俯视逆时针转约 90°：yaw +93.4°，yaw_rate 峰值 +242 dps，陀螺仪积分绕 +z +92.7°；转回：yaw −93.9°。
  - 抬起 +x 那一侧约 29°：pitch +29.0°，抬的过程中 pitch_rate 为正；抬起 −x 那一侧约 32°：pitch −31.9°，和用加速度算出的倾角 31.9° 一致；放平后 pitch 回到约 0.5°~0.9°（板子本身的倾斜）。
  - 抬起 +y 那一侧到接近竖直：roll +88.9°，加速度 y 读 +0.98 g，pitch 基本不变。
  - 结论：BMI088 坐标系是右手系，单位矩阵下 yaw、pitch 和两个角速度的符号都符合约定（俯视逆时针为正、抬头为正）；valid 全程为 1。桌面验收第 1~5 条通过。
- 下一步：用户确认抬的几条边对应实物上的哪条边，把 C 板轴向记进标定记录（装到云台后定安装矩阵要用）。第 2 步已开始写。

### 第 2 步：云台 IMU 模式（2026-10-30 细化，用户自己写第一版）

代码现在就能写。上板验收要 C 板装到 pitch 上、接 24 V 和电机，并且先按「v1 调试步骤」调通编码器模式（两个模式共用一套 PID）。只接调试器 3.3 V 时电机离线，ENCODER / IMU 一进就被掉线锁定，只能验编译、看 RELAX 下 `gimbal_imu` 跟着 `ins_feedback` 变。

```c
/* gimbal.h 的改动 */
#include "ins.h"                /* 新增：只用 InsFeedback_t 这个类型，不调 ins 的函数 */

typedef enum
{
    GIMBAL_MODE_RELAX = 0,
    GIMBAL_MODE_ENCODER,        /* 目标角相对底盘正前方 */
    GIMBAL_MODE_IMU             /* 目标角相对地面：pitch 以水平为 0，yaw 以上电时的朝向为 0 */
} GimbalMode_e;

/* GimbalCmd_t 结构不变，只改注释：yaw_deg / pitch_deg 的坐标系跟着 mode 走 */

typedef struct
{
    GimbalMode_e mode;          /* 实际模式，可能和指令不同 */
    float yaw_rel_deg;          /* 原 yaw_deg 改名（根目录 notes 第 3 节）：任何模式下都是编码器角，底盘跟随用它 */
    float pitch_rel_deg;
    float yaw_imu_deg;          /* 新增：IMU 角，指令源切到 IMU 模式时用它同步目标 */
    float pitch_imu_deg;
} GimbalFeedback_t;

/* 新增：每周期在 Gimbal_GetFeedback、Gimbal_Update 之前调，robot.c 把 INS_GetFeedback 的结果直接传进来。
   valid 为 0 时不许进 IMU 模式；IMU 模式中变 0 → 无力并锁住 */
void Gimbal_SetImu(const InsFeedback_t *imu);
```

gimbal.c：

- 新增 static `InsFeedback_t gimbal_imu`，`Gimbal_SetImu` 整个拷进来（和 `gimbal_cmd` 一样存一份）；初值全 0，即 valid = 0。`GimbalAxis_t` 不加字段。
- `Gimbal_SetCmd`：ENCODER、IMU 原样收下，其他值当 RELAX。
- `Gimbal_AxisControl(axis, cmd_deg, fb_deg, fb_dps)`：多两个参数，传本模式的反馈角和反馈角速度。编码器模式传 `axis->angle_deg`、`axis->rate_dps`；IMU 模式传 `gimbal_imu` 里这个轴的角度和角速度。`target_deg` 存在本模式的坐标系里（IMU 模式下是对地的角）。按这个顺序算（wrap = `Math_WrapDeg180`，clamp = `Math_Clamp`）：
  1. `offset = wrap(fb_deg − axis->angle_deg)`：本模式坐标系比编码器系多出来的角，编码器模式下正好是 0。
  2. `cur = clamp(wrap(target_deg − offset), min, max)`：现在的目标换到编码器系，并拉回限位内。
  3. `goal = clamp(wrap(cmd_deg − offset), min, max)`：指令换到编码器系再限位。
  4. `diff = goal − cur`；不限位的轴（限位差 ≥ 360°）折到 ±180°；再限到 ±`GIMBAL_RAMP_DEG_PER_MS`。
  5. `target_deg = wrap(cur + diff + offset)`：换回本模式坐标系。前馈仍是 `GIMBAL_SPEED_FF_RATIO × diff / dt`。
  6. 后面和 v1 一样，只是角度环的反馈换成 `fb_deg`，速度环的反馈换成 `fb_dps`。
- 编码器模式下 offset = 0，结果和 v1 只有一处不同：目标在限位外时（比如刚进闭环时 pitch 靠在机械限位上），第 2 步直接把它拉回限位内，不再按斜坡走回来（角速度仍受 `GIMBAL_SPEED_LIMIT_DPS` 限制）。
- `Gimbal_UpdateMode`：
  - 锁定多一个条件：指令是 IMU 而 `gimbal_imu.valid == 0` → `gimbal_fault = 1`；解除方法不变（指令给一次 RELAX）。
  - 模式变了：两个角度环都清；两个速度环只在从 RELAX 进闭环时清，ENCODER ↔ IMU 之间不清。
  - 目标同步成新模式的反馈角：IMU 模式用 `gimbal_imu` 的角，其他用编码器角。
- `Gimbal_Update`：两种闭环模式各按自己的反馈调 `Gimbal_AxisControl`；pitch 重力前馈两种模式都加，继续用编码器 pitch。
- `Gimbal_GetFeedback`：rel 填编码器角，imu 填 `gimbal_imu` 的角。

为什么这样写：

- 限位按编码器角，因为机械限位是相对底盘的。不要在 IMU 坐标系里直接比大小：底盘朝向 170° 时，±90° 的限位在 IMU 坐标系里是一段跨过 ±180° 的区间。
- 斜坡步长在编码器系里算、加到本模式的目标上：底盘转、指令不变时，`goal − cur` 里的 offset 抵消，diff = 0，云台对地不动，前馈也是 0。
- 第 2 步先把目标拉回限位内：底盘转得比斜坡（100°/s）快时，目标也不会被带到限位外；到了限位，目标每周期被拉回限位，云台跟着底盘走。2026-10-29 的草稿没有这一步，目标会暂时落在限位外。
- 速度环在 ENCODER ↔ IMU 之间不清：它的积分抵消的是重力、摩擦，和用哪个坐标系无关；清掉的话，pitch 靠积分扛重力时一切模式就往下掉。角度环要清：编码器角和 IMU 角可能差上百度，PID 里存的上一次反馈不清掉，微分项会冲一下。
- IMU 模式的速度环用 IMU 角速度，不用电机转速：电机转速是相对底盘的，底盘一转就和对地角速度不一样。
- 重力前馈继续用编码器 pitch：代码不用改；编码器中值按水平标定，平地上和 IMU pitch 一样。严格说重力矩跟着对水平面的角度走，上坡时 IMU pitch 更准，以后需要再改。

gimbal_test：`mode` 多一个 2（IMU）；切模式时按新模式同步目标：2 用 `yaw_imu_deg` / `pitch_imu_deg`，其他用 `yaw_rel_deg` / `pitch_rel_deg`。

robot.c：`Robot_Loop()` 第 0 步改成 `INS_Update(now)`、`INS_GetFeedback(&ins)`、`Gimbal_SetImu(&ins)` 三行，往下和现在一样。CMake、.ioc 不用改（没有新文件，`App/ins` 已经在 include 目录里）。

容易错的地方：

1. IMU 角和编码器角方向相反时，IMU 模式是正反馈，一闭环就甩到限位。所以上板先在 RELAX 下手转核对方向（验收第 1 条）；不一致改安装矩阵，不改电机方向（电机方向在 v1 已按编码器标好）。
2. 上电后 ins 还在标定时 valid = 0（原来约 1 s；第 3 步加了加热，要先升温，见已知问题第 7 条），这时切 IMU 模式会锁住，给一次 RELAX 再切。标定期间别碰云台，零偏会算错。
3. 没有磁力计、没有恒温，yaw 会漂（2026-10-30 实测静止约 0.3°/分钟）：IMU 模式下底盘不动，云台也会相对底盘慢慢转。这是 ins 的问题，不用在控制里找；pitch 有重力校正，不漂。
4. 调试器里看 IMU 模式：`gimbal_yaw.target_deg` 是对地的角；`angle_deg`、`rate_dps` 还是编码器角和电机转速；PID 实际用的反馈看 `angle_pid.actual`、`speed_pid.actual`。

验收（C 板装在 pitch 上、接 24 V 和电机、v1 已调通）：

0. 定安装矩阵：云台在中值、水平时静止，`BMI088_DATA.acc_g` 读 +1 g 的轴是 z（矩阵第 3 行），C 板朝枪口的轴是 x（第 1 行），y = z × x（第 2 行），见第 1 步容易错的第 1 条。
1. RELAX 下手转云台：`gimbal_imu` 的角度、角速度和编码器角（`gimbal_yaw.angle_deg` 等）同方向变；水平时 IMU pitch 和编码器 pitch 应接近。
2. 编码器模式和 v1 一样（回归）。
3. IMU 模式：手慢慢转底盘，云台对地朝向不变；转到超过 yaw 限位后，云台被限位带着走；底盘前后倾（不超过 pitch 限位），枪管仰角不变。
4. 0 / 1 / 2 来回切，云台不跳；1 ↔ 2 切换时 pitch 不往下掉。
5. IMU 失效：暂停，把 `BMI088_DATA.initialized` 改成 0 再继续（暂停期间控制帧停发，见已知问题第 6 条，电流限幅保持小值）→ 驱动不再启动采样，10 ms 内 `ins_feedback.valid` 变 0，云台无力、`gimbal_fault` = 1。改回 1 → valid 回到 1，云台仍锁着，直到 `gimbal_test.mode` 给一次 0。2026-10-29 草稿写的是改 `ins_init_status`，不行：`INS_Update` 看到它非 0 直接 return，valid 不重算，一直停在 1。

#### 第 2 步进度

- 2026-10-30 细化接口（相对 10-29 草稿改了三处：限位前先把目标拉回限位内；ENCODER ↔ IMU 切换不清速度环；验收第 5 条换成改 `BMI088_DATA.initialized`）。
- 同日在主机上只验证了上面 `Gimbal_AxisControl` 第 1~5 步的算法（真 user_math.c，测试代码在临时目录，不是用户的代码）：编码器模式、目标在限位内起步时，200 组随机指令各 2 万周期和 v1 逐周期一致；目标在限位外起步时直接拉回限位（v1 是按斜坡走回）；IMU 模式指令不变、底盘慢转（峰值 50°/s）时对地目标不动、diff = 0；限位 ±90° 时底盘 360°/s 一直转，编码器系里的目标最大 90.0000°，不出限位；不限位的 yaw 底盘 720°/s 转，对地目标不变；底盘朝 170°、指令跨 ±180° 时不从背面绕。
- 2026-10-31 用户觉得在主循环里逐字段拷太乱：删掉 `GimbalImu_t`（字段和 `InsFeedback_t` 完全一样），`Gimbal_SetImu` 直接收 `const InsFeedback_t *`，gimbal.h include ins.h 只用类型；根目录 notes 第 2 节规则 1、2 同步改。
- 2026-10-31 用户写了第一版的 gimbal.c / gimbal.h / robot.c（gimbal_test_cmd 还没改，整个工程还编不过）。审查方法：单文件 ARM 编译；主机模型（两个刚体轴，J = 0.005 kg·m²，无重力，编码器和 rpm 按实际量化）跑用户原文件，只在测试用的包装文件里补了一句 `Gimbal_SetImu`，和 v1（git HEAD）对比。
  - 对的：枚举、`GimbalFeedback_t`、`Gimbal_SetCmd` 收 IMU、`#include "ins.h"` + `InsFeedback_t gimbal_imu`、按模式选反馈再传进 `Gimbal_AxisControl`、`Gimbal_GetFeedback`。编码器模式阶跃（0→20°）峰值 21.1°、293 ms 进 ±0.5°；IMU 模式在限位内时底盘转动、对地朝向保持住。
  - 要改：① RELAX 也在算 PID、输出电流（切 RELAX 后电流打到 5000，yaw 转遍 ±180°；v1 为 0）；② 斜坡步长写成了 `goal − fb_deg`（v1 是 `goal − target_deg`）：云台跟不上时目标一直往前跑（推到 +10° 扶 1 s 松手，冲到 −48.4°；v1 −0.2°），前馈变成增益 1000/s 的位置 P 项（停在 20° 时电流 −891~1005；v1 −6~7）；③ IMU 模式没按编码器系限位（底盘 30°/s 转到 150°，编码器角到 −150°，限位 −90° 没起作用）；④ 切 IMU 模式时目标同步成编码器角（IMU yaw 比编码器大 40° 时对地甩 12°）；⑤ 没检查 valid（运动中 IMU 冻结、valid = 0，1 s 内又转了至少 180°，电流 3773）；⑥ 没写 `Gimbal_SetImu` 的定义（robot.c 一调用就链接失败）；⑦ robot.c 删了下指令的三行（云台收不到指令，`feedback`、`cmd` 未使用警告）。另外：重力前馈、速度目标限幅（±`GIMBAL_SPEED_LIMIT_DPS`）丢了；ENCODER ↔ IMU 仍清速度环；两个轴用 for 循环 + 三目 + 指针比较选数据，不如两次显式调用清楚（循环里也不好单独给 pitch 加重力前馈）。`Gimbal_Select_Parameter` 本身按模式、按轴取的反馈是对的；RELAX 输出电流的根子在 `Gimbal_Update` 不分模式都调控制。
  - 同日用户让 Claude 按审查意见改（用户第一版的 gimbal.c / gimbal.h / robot.c 原样备份在 `Gimbal/Backup/gimbal_imu_v0_2026-10-31`）：`Gimbal_AxisControl` 前半段按上面第 1~5 步写，速度目标限幅加回；`Gimbal_Update` 按模式分两支显式调用，RELAX 不调，重力前馈两个闭环模式都加；`Gimbal_UpdateMode` 加 IMU 失效锁定、切 IMU 时目标同步成 IMU 角、速度环只在从 RELAX 进闭环时清；删掉 `Gimbal_Select_Parameter`；补 `Gimbal_SetImu`；robot.c 加回下指令的三行、`Gimbal_SetImu` 挪到第 0 步；gimbal_test 加模式 2、按新模式同步目标；gimbal_config.h 的限位注释写明两个模式都按编码器角限。
  - 验证：ARM 清理编译无警告（FLASH 36568 B、RAM 3376 B）。主机模型（同上）：编码器模式 T1 RELAX 电流 0、0→20° 阶跃峰值 21.76° / 430 ms、指令超限位、手推 10° 扶 1 s 松手（-0.17°~10°）、停住时电流 -6~7，和 v1 逐项相同；IMU 模式：IMU 与编码器差 40° 时切模式对地 0.000° 不动；0/1/2 来回切 7 次，切换后 300 ms 内 yaw、pitch 最多动 0.000°；对地 0→20° 阶跃峰值 21.70° / 432 ms；转动中 IMU 冻结、valid = 0 → 下一周期锁住、电流 0，valid 恢复后仍锁着，给一次 RELAX 再切才回 IMU；上电标定中（valid = 0）切 IMU → 锁住；IMU 模式电机掉线 → 锁住；底盘 30°/s 转 150°：对地朝向保持（2 s 时 0.12°），到限位后被带着走，最多超出 3.8°（见已知问题第 10 条）。pitch 加 0.2 N·m 重力、速度环 Ki 200 时编码器 → IMU 切换只掉 0.085°（四个 PID 全清时掉 3.69°）；yaw 限位改成 ±180、底盘 360°/s 小陀螺 5 s，对地朝向偏 1.45°（速度环只有 P，抵消摩擦的稳态误差）。
  - 下一步：上板。先按「v1 调试步骤」调通编码器模式，再做上面的验收 0~5。

### 第 3 步：加热恒温（2026-11-04 定接口，用户自己写第一版）

原因：规格书里陀螺仪零偏温漂典型值 ±0.015 °/s/K。标定后板子如果升温 10 ℃，零偏可能变 0.15 °/s，yaw 每分钟漂约 9°。恒温以后零偏不跟着环境温度变。

硬件（2026-11-04 查 C 板用户手册第 15 页、原理图、BMI088 规格书）：

- 加热电阻在 IMU 小板上（10 个 430 Ω 并联，约 43 Ω），电源 Heat_Power 5 V，经 MOS 管 YJL3400A 接地，栅极接 TIM10_CH1（PF6），有 10 kΩ 下拉。PF6 高电平就加热，一直高电平时 0.58 W（手册）；复位、PF6 没配置时不加热。
- **只有接 24 V 才能加热**：Heat_Power 经电感 L9 接 VCC_5V_M（原理图 Sheet 7），VCC_5V_M 只由 24 V 经 TPS54540 降压得到（Sheet 3，标 "for Motor"，PWM 口的 5 V 也是它）；USB 的 VBUS 只接 VCC_5V（Sheet 6）。只接调试器或只插 USB 时，PF6 怎么输出板子都不会升温。
- 温度传感器在 BMI088 的加速度计里（规格书 5.3.7 节、表 6）：0.125 ℃/LSB，每 1.28 s 更新一次；TEMP_MSB 读到 0x80 表示无效（驱动返回 `BMI088_ERR_DATA`）；25 ℃ 时绝对误差 ±1 K（恒温只要读数稳，绝对值差一点不要紧）。
- 手册建议目标温度比板子正常工作时高 15~20 ℃。

.ioc（用户选让 Claude 改，CubeMX 6.15 命令行生成）：TIM10 Activated，Channel1 = PWM Generation CH1，引脚 PF6（AF3）；PSC 7、ARR 999，即 168 MHz / 8 / 1000 = 21 kHz，占空比每格 0.1%；Pulse 0、PWM1、高电平有效，没开中断。生成了 `tim.c` / `tim.h`（`htim10`）；main.c 在 `Robot_Init()` 之前调 `MX_TIM10_Init()`（只配置，不启动 PWM）；`stm32f4xx_hal_conf.h` 打开 TIM 模块；`cmake/stm32cubemx/CMakeLists.txt` 加了 tim.c 和 HAL 的两个 TIM 文件，顶层 CMakeLists 不用改。清理编译无警告（FLASH 39404 B、RAM 3456 B，代码还没用 TIM10）。PWM 频率对加热没影响（热的时间常数是秒级），21 kHz 只是在听觉范围以外、ARR 999 读数直观。

用户 11-04 定的三点：标定从 1 s 改成 5 s；一直到不了温度时，超时后照常标定；“等温度到”用标定计数表示，不加状态枚举。

```c
/* ins.h：InsFeedback_t 不变，只把 valid 的注释改成“初始化成功、到温后标定完、最近 10 ms 内有新样本”。
   INS_Init 多传加热 PWM 的定时器；INS_Update 声明不变，注释改 */

/* 初始化 BMI088（阻塞约 85 ms），成功后启动加热 PWM（占空比 0）。返回 BMI088_Status_t，0 为成功；
   失败时不加热、valid 一直为 0，编码器模式照常用。htim 传加热电阻那路（C 板 TIM10，通道 1） */
uint8_t INS_Init(SPI_HandleTypeDef *hspi, TIM_HandleTypeDef *htim);

/* 每 1 ms 调一次：处理上个周期 DMA 读回的样本，读温度、更新加热占空比，再启动下一次采样。
   上电后先升温（要接 24 V）；温度在目标 ±0.25 ℃ 内连续 5000 个样本（约 5 s，整车静止）就标定好零偏和初始姿态。
   上电 INS_HEAT_TIMEOUT_MS 后还没到温（比如没接 24 V），就不管温度直接标定 */
void INS_Update(uint32_t now_tick);
```

下面 ins_config.h、ins.c 两部分是 11-05 改好以后的样子：名字用的是用户第一版的（`INS_TEMP_PID_KP` / `KI`、`ins_bmi088_temp_pid`、`INS_Temp_Update`、`INS_SetPWM`），读温度的位置也照第一版放在 `INS_Update` 开头。11-04 定的原稿和它的区别见「第一版审查」。

```c
/* ins_config.h 新增 */
/* 恒温目标（℃）：比板子不加热时的温度高 15~20 ℃（C 板用户手册）。待定：按验收第 1 步测完不加热时的温度再改 */
#define INS_TEMP_TARGET_C   40.0f
/* 加热 PI：温度误差 ℃ → 占空比 0~1（1 为满功率 0.58 W），Ki 的单位是 1/(℃·s)。
   占位值（主机模型里不来回摆），按验收第 2 步测出来的升温曲线算 */
#define INS_TEMP_PID_KP     0.5f
#define INS_TEMP_PID_KI     0.05f
/* 上电后最多等多久到温（ms），过了就不管温度直接标定；写 0 就是不等（只插 USB、只接调试器时用）。
   待定：取实测到温时间的 2 倍左右。比到温时间短的话，会在升温途中标定 */
#define INS_HEAT_TIMEOUT_MS 120000U
```

ins.c：

- 宏：`INS_CALIBRATE_SAMPLES` 1000 → 5000；新增 `INS_TEMP_BAND_C 0.25f`（标定期间温度要一直在目标 ±这么多以内）。
- 新增 static：
  - `TIM_HandleTypeDef *ins_heat_tim`：`INS_Init` 传进来的 PWM 定时器。
  - `PID_t ins_bmi088_temp_pid`：target 是目标温度，actual 是最近一次读到的温度，out 是占空比（0~1）。温度、占空比都不另存，调试器里直接看它；驱动里的 `BMI088_DATA.temperature` 也是这个温度。
- 新增 `INS_RestartCalibration()`：计数和两个累加和一起清。`INS_Init`、`INS_Calibrate` 里“加速度不对就重来”、标定中温度出了范围，都调它。
- `INS_Init`：清零之后，存 htim；`PID_Init(&ins_bmi088_temp_pid, INS_TEMP_PID_KP, INS_TEMP_PID_KI, 0, 0, 1, 0, 1)`（输出、积分都限在 0~1）；`PID_SetTarget` 设目标温度；`BMI088_Init` 成功才 `HAL_TIM_PWM_Start(htim, TIM_CHANNEL_1)`。
- `INS_Temp_Update()`：`BMI088_ReadTemperature` 读到局部变量，成功才 `PID_Calculate(..., INS_DT_S)` 并返回占空比；读失败返回 0，这一周期不加热。
- `INS_SetPWM(占空比)`：乘 (ARR + 1) 写进 CCR（`__HAL_TIM_GET_AUTORELOAD`、`__HAL_TIM_SET_COMPARE`）。
- `INS_Update`：
  0. 初始化成功之后，第一件事 `INS_SetPWM(INS_Temp_Update())`。
  1. 有新样本：`BMI088_ProcessSample`、`BMI088_GetData`、记 tick（不变）。
  2. 标定阶段（`ins_calibrate_count < INS_CALIBRATE_SAMPLES`）：`|actual − target| > INS_TEMP_BAND_C` 并且 `now_tick < INS_HEAT_TIMEOUT_MS` → `INS_RestartCalibration()`；否则照原来调 `INS_Calibrate`。
  3. 解算阶段不变。
  4. 分支外面（`BMI088_StartSample`、valid 的计算）不变：中间不能 return，valid 不看温度。

robot.c：`#include "tim.h"`，`(void)INS_Init(&hspi1, &htim10);`，注释改成“上电先升温（要接 24 V），到温后约 5 s 标定零偏和初始姿态，标定期间整车别动”。CMake 不用改（PID.c 已经在编）。

HostTest：ins.h 的声明用到 `TIM_HandleTypeDef`，`HostTest/stub/main.h` 已补了这个类型（2026-11-04，Claude；CarSim 用的也是这个 stub）。补完两个主机测试照跑通过（HostTest 16 个场景 0 失败，CarSim 12 个 0 失败）。

为什么这样写：

- 温度在 `BMI088_StartSample()` 之前读（现在放在 `INS_Update` 开头）：`BMI088_ReadTemperature` 是阻塞读，DMA 在跑时驱动直接返回 `BMI088_ERR_BUSY`。上一周期启动的 DMA 约 50 µs 就读完，到下一周期开头早就空闲了。
- 每个样本都读、PI 每 1 ms 算一次：寄存器 1.28 s 才变，重复读到同一个值不要紧（零阶保持），省得再加计时变量。代价是每毫秒多一次阻塞 SPI（4 次 HAL 调用，估计十几微秒，上板可以量）。
- PI 用 Shared 的 PID：输出饱和、误差同向时它不积分，所以升温时一直满功率，积分不会攒起来，快到温时才开始积；积分限在 0~1，加热器不能制冷。D 取 0：温度 1.28 s 才更新一次，微分只在更新那一拍跳一下。
- 占空比乘 ARR + 1，不写死 1000：.ioc 改了 PSC / ARR 代码不用动；out = 1 时 CCR = ARR + 1，PWM1 模式下一直是高电平，是真正的 100%。
- 标定期间温度要一直在 ±0.25 ℃ 内：PI 有过冲时温度会先冲过目标再回来，只等“第一次到温”就标定，标的可能是过冲时的零偏。0.25 ℃ 是 2 个 LSB，按典型 TCO 差 0.25 ℃ 零偏差约 0.004 °/s（yaw 约 0.23°/分钟）。
- 用标定计数表示阶段：温度不在范围内就把计数清零，升温时计数停在 0。“等温度到”不用另外计时，valid 的判断不变；10-29 设想的状态枚举省掉了。
- 标定 5 s：按规格书陀螺仪噪声密度典型值 0.014 °/s/√Hz，平均 T 秒的零偏随机误差约 0.014 / √(2T) °/s：1 s 约 0.01 °/s（yaw 每分钟约 0.6°），5 s 约 0.0044 °/s（约 0.27°/分钟）。实测单样本噪声 0.20~0.25 dps，比按典型值、116 Hz 带宽算的 0.15 大，实际误差可能还要大一些。10-30 隔 9 分钟两次标定差 ≤ 0.012 dps，量级对得上。所以 1 s 标定时测到的平均 −0.3°/分钟在标定随机误差的范围内，单看平均值分不出有多少是温漂；前后两段的速度差（−0.4 → −0.24）不受标定误差影响，更像温漂。
- 超时：只接调试器、只插 USB 时加热没电，环境比目标还热时也降不下来，不加超时 IMU 就一直用不了。超时从上电算（直接和 `now_tick` 比），不另存时间。
- 目标温度写死，不按上电时的温度加 15：每次上电恒温在同一个温度，零偏才一致；热启动时上电温度本来就偏高。
- 读温度失败时这一周期不加热（用户第一版的做法，比 11-04 原稿写的“不动占空比”保守）：只有 SPI 出错或数据无效（0x80）才会失败，这时样本多半也坏了；一直读不到温度时一直不加热，不会停在 100%。PID 这一周期不算，下次读成功接着算。

容易错的地方：

1. 没接 24 V：温度不升，`ins_calibrate_count` 一直是 0，到超时才开始标定。
2. 读温度放到 `BMI088_StartSample()` 后面：每次都是 `BMI088_ERR_BUSY`，温度永远读不到、一直不加热，现象和第 1 条一样。
3. BMI088 初始化失败时别启动 PWM：读不到温度，不能盲加热。
4. 调试器暂停时 TIM10 照常输出暂停前的占空比（定时器不跟着内核停），板子继续按那个功率加热，继续运行后 PI 再拉回来。测漂移时别暂停，用 OpenOCD 不停核读内存。
5. 标定的时间变了：原来是上电后 1 s 内，现在是到温以后的 5 s（上电后多久要实测）。这段时间别碰板子；云台在 valid 变 1 之前切 IMU 模式会被锁住（已知问题第 7 条）。
6. 先接调试器、过了超时才接 24 V：标定已经在冷的时候做完，接着升温十几度，按典型 TCO 零偏变 0.2 °/s 以上，yaw 每分钟漂十几度。接上 24 V 后复位一次。
7. 标定只能做一次，或者先把驱动里的零偏清 0 再做：`INS_Calibrate` 累加的是驱动减过零偏的角速度，第一次标定时驱动里的零偏是 0，累加的才是原始值。标定完再标，算出来的是残差（≈ 0），`BMI088_SetGyroOffset` 是覆盖不是叠加，零偏就被改成 ≈ 0（11-05 审查时在模型里查出来的，见下面「第一版审查」第 2 条）。以后要做运行中重新标定，先 `BMI088_SetGyroOffset(0, 0, 0)`。
8. 超时比实际到温时间短：会在升温途中标定，接着温度还在升，零偏跟着变（主机模型里升温慢、约 3 分钟才到 40 ℃ 时，120 s 超时在 37.4 ℃ 就标定了）。超时按验收第 3 步实测的到温时间取 2 倍左右。

验收（C 板单独放桌上，接 24 V；调试器接着，测的时候不暂停。温度、占空比、yaw 由 Claude 用 OpenOCD 不停核连续读 `ins_bmi088_temp_pid`、`ins_calibrate_count`、`ins_feedback` 记下来）：

1. 不加热的板温和基准漂移：临时把 `INS_TEMP_TARGET_C` 写 0、`INS_HEAT_TIMEOUT_MS` 写 0（不加热、上电就标定，和 10-30 一样，只是标定 5 s），上电静置 10 分钟。记最后的温度 T0（板子正常工作的温度）和 yaw 每 5 分钟一段的漂移速度。目标定成 T0 + 15~20 ℃。
2. 升温曲线和整定：目标改成上一步定的值、超时改回去，冷板上电，记温度和占空比。开头满功率那段读出升温速度 k（℃/s）和延迟 θ（s），按 SIMC 规则（当积分对象）算：Kp = 1 / (k·(λ + θ))，Ki = Kp / (4·(λ + θ))，λ 是想要的闭环时间常数，先取 10~20 s。改完参数，等板子凉了再测一次。稳定后的占空比要明显低于 100%（比如 70% 以下），不然余量不够，目标降一点。现在的占位值 Kp 0.5、Ki 0.05 是在主机模型里挑的（模型的升温速度是猜的，约 0.24~0.58 ℃/s 时不来回摆）；11-04 原稿的 Kp 0.2、Ki 0.004 积分太慢，见「第一版审查」第 9 条。
3. 恒温：过冲不超过 0.5 ℃（暂定）；稳定后读数在目标 ±0.125 ℃（1 个 LSB）内跳；升温期间 `ins_calibrate_count` 停在 0、valid 为 0；到温后约 5 s 数到 5000，valid 变 1。记从上电到 valid = 1 用了多久，`INS_HEAT_TIMEOUT_MS` 取它的 2 倍左右。
4. 恒温下静止 10 分钟：同第 1 步算两段漂移速度，和第 1 步比。两段速度之差比平均值更能看出温漂（平均值里有标定的随机误差，5 s 标定约 0.27°/分钟，1σ）。10-30 的不恒温数据（1 s 标定）：平均 −0.3°/分钟，前 5 分钟 −0.4、之后 −0.24。
5. （可选）扰动：杯子扣住板子或对它吹风几分钟。不加热时漂移速度会跟着变；加热时温度稳住，漂移速度基本不变。
6. 回归：手转符号和第 1 步一样；只接调试器上电，温度不升，到超时后开始标定，valid 变 1。
7. ARM 清理编译无警告；HostTest、CarSim 照跑通过。

#### 第 3 步进度

- 2026-11-04 定接口（见上）；.ioc 由 Claude 改好并生成；HostTest 的 stub 补了 `TIM_HandleTypeDef`。
- 2026-11-04 用户写了第一版：ins.c / ins.h / ins_config.h / robot.c，另外在 `Shared/Algorithm/user_math` 加了 `Math_GetAbs`。2026-11-05 审查，见下面。

##### 第一版审查（2026-11-05）

审查方法：
- ARM 清理编译：无警告（FLASH 40732 B、RAM 3520 B）。ins.c 单独加 `-Wall -Wextra -Wconversion` 编译，只有第 147 行 uint32 转 float 一个警告，不要紧。
- HostTest 16 个场景 0 失败、CarSim 12 个 0 失败（它们不编 ins.c，只用 ins.h 的类型）。user_math 改了以后 Chassis_test 清理编译无警告，FLASH / RAM 和之前一样（20876 B / 2952 B：`Math_GetAbs` 没调用，被裁掉）。
- 主机模型（测试代码在临时目录，不在工程里）：用户的 ins.c 原文件 + 真 PID / Attitude / user_math + 假 BMI088 + 一阶热模型。
  - 假 BMI088：DMA 采样，温度寄存器每 1.28 s 更新、0.125 ℃ 量化，零偏按典型 TCO 随温度变（z 0.015 °/s/K），每个样本噪声 0.2 dps。
  - 热模型的参数是猜的：满功率最多升 29 K，τ 60 s，延迟 1 s，不加热时 28 ℃。
  - 跑了三个场景，各 10~20 分钟：接 24 V；没接 24 V；接 24 V 时环境降 3 ℃。

对的：
- `INS_Init` 多传 htim，robot.c 传 `&htim10`、include tim.h。
- 用 Shared 的 PID，D 取 0（理由写对了），Kp / Ki 放在 ins_config.h。
- 读温度在 `BMI088_StartSample()` 之前。放在函数开头、ProcessSample 之前也可以：上一周期启动的 DMA 约 50 µs 就读完，到这里驱动早已空闲。
- 读温度失败时输出 0、关掉加热：比 notes 写的“不动占空比”更保守，可以保留。
- 占空比先限幅再写 CCR，用 `__HAL_TIM_GET_AUTORELOAD` 换算，没把 999 写死。

要改（会出错的）：
1. **温度检查放在了标定判断外面（第 170~174 行），标定完以后也生效。** 运行中温度一出范围（读数到 39.75 或 40.25，见第 4 条），计数就清零：valid 变 0，云台 IMU 模式被锁住；接着在运行中重新标定，车在动时标出来的零偏是错的。模型里接 24 V 跑 20 分钟：第一次 valid 在 34 s，之后 valid 掉了 90 次，20 分钟里 valid 只有 50 s，标定做了 90 次。温度检查只能放在 `ins_calibrate_count < INS_CALIBRATE_SAMPLES` 的分支里。
2. **重新标定会把零偏写成 0（模型里查出来的）。** `INS_Calibrate` 累加的是驱动减过零偏的角速度：第一次标定时驱动里的零偏是 0，累加的就是原始值（ins.c 第 66 行的注释）。标定完再标一次，算出来的是残差（≈ 0）；`BMI088_SetGyroOffset` 是覆盖不是叠加，零偏就被改成 ≈ 0，再下一次又对了。模型里第 2、4、6 次标定，z 轴零偏误差 −0.07~−0.08 dps（真零偏 0.09 差不多全丢了），x 轴 −0.22 dps，yaw 每分钟漂约 5°。改了第 1 条，运行中不再标定，就不会出现（“容易错的地方”第 7 条）。
3. **清零只清了计数，没清两个累加和。**
   - 标定到一半温度跑出去时，前面累加的还在。下次从 0 数到 1000，和里多了上一次那部分：比如多 81 个样本，零偏和加速度平均值就偏大 8%。多出来的超过约 200 个时，平均加速度超过 1.2 g，才会被 `Attitude_InitFromAcc` 拦下重来。
   - 标定成功后累加和也没清（原来只标一次，不用清）。运行中一清计数，下一次的和就是 2000 个样本，平均加速度 2 g，被拦下。
   - 改法：清计数的地方一起清累加和，抽成一个函数，`INS_Calibrate` 里“加速度不对就重来”那里也用它。
4. **`>= 0.25f` 实际只放行 ±0.125。** 读数是 0.125 的整数倍，39.75、40.25 正好算出范围，实际只放行 39.875~40.125 三个读数。按 notes 写 `> INS_TEMP_BAND_C`，放行 39.75~40.25 五个读数。
5. **`return` 跳过了 `BMI088_StartSample()` 和 valid 的计算。** 温度不在范围内时，这一周期不启动采样，下一周期就没有样本，所以只有一半的周期有样本：模型里没接 24 V 跑 10 分钟，只处理了 299950 个样本，应该约 60 万个。valid 也停在上一周期的值。原来的注释写的就是“不管这周期有没有样本都启动下一次”，不能提前 return。
6. **valid 那行括号放错了（第 196 行）。** `Math_GetAbs(ins_bmi088_temp, INS_BMI088_DEGREE <= 0.25f)` 先算 `40 <= 0.25` 得 0，变成 |温度 − 0| ≈ 40，永远为真，这个条件等于没写；`-Wall -Wextra -Wconversion` 都不报警告。括号改对了也不该有这个条件：温度只在标定时管，标定完 valid 不看温度，温度偶尔出范围不该让云台锁住。
7. **没有超时（`INS_HEAT_TIMEOUT_MS`）。** 只接调试器或只插 USB 时，IMU 永远不会 valid。模型里没接 24 V 跑 10 分钟，valid 一次都没变 1。
8. **标定还是 1000 个样本。** 按 11-04 定的改成 5000。
9. **温度 PI 的参数大了几百到几千倍。**
   - Ki 的单位是“占空比 /（℃·s）”：1 ℃ 的误差持续 1 s，积分项加 Ki，而占空比一共才 0~1。Ki 20 时，读数差 1 个 LSB（0.125 ℃），积分项 0.4 s 就从 0 积到 1，比温度 1.28 s 更新一次还快，等于开关控制。Kp 3 时，差 1 个 LSB 占空比就跳 37.5%。
   - 模型里（第 1~8 条都改好、只留这组参数）一半以上时间占空比是 0% 或 100%，真实温度在 39.6~40.55 ℃ 之间来回摆。
   - 参数按验收第 2 步测出来的升温曲线算。在那之前可以先用 Kp 0.5、Ki 0.02~0.05 这个量级，模型里不再来回摆。notes 原来的占位值 Kp 0.2、Ki 0.004 积分太慢：模型里标定时温度 39.71 ℃，最后稳在 39.95 ℃。
10. **PID 输出下限写了 −1。** 加热器最小是 0（`INS_SetPWM` 里截到 0），PID 却以为能输出负的。输出在 −1~0 时它认为没饱和，照样往下积分：模型里温度过冲时积分项积到 −0.6，温度回落以后要先把负积分积回来才开始加热，更容易来回摆。`PID_Init` 的 outMin、integralMin 写 0，outMax、integralMax 写 1（这个 PID 的积分限幅限的是 Ki × 积分，单位和输出一样）。这样 `INS_SetPWM` 里的限幅就多余了（PID 已经限过），可以删。
11. **目标温度 `INS_BMI088_DEGREE 40.0f` 放在了 ins.c。** 按 notes 放 ins_config.h，叫 `INS_TEMP_TARGET_C`（DEGREE 容易看成角度）。值等验收第 1 步测了不加热时的温度再定。
12. **`INS_SetPWM` 用的是全局 `htim10`（ins.c include 了 tim.h），`INS_Init` 的 htim 参数只用来启动。** 把它存进 static `ins_heat_tim`，SetPWM 用它，ins.c 就不用 include tim.h（和 hspi 一样由 robot.c 传进来）。

建议改（不影响结果）：
- `HAL_TIM_Base_Start` 不用调，`HAL_TIM_PWM_Start` 会启动计数器。现在 BMI088 初始化失败时 PWM 也启动了，不过那时 `INS_Update` 直接 return，CCR 一直是 0，不会加热；按 notes 写成初始化成功才启动，意思更清楚。返回值前加 `(void)`。
- 换算用 ARR + 1：现在占空比 1 时 CCR = 999，是 99.9%，差得不多。
- `ins_bmi088_temp` 和 PID 里的 `actual` 是同一个温度，存了两份。读温度用局部变量，范围判断用 `ins_bmi088_temp_pid.actual`（全局 CLAUDE.md：一个量只存一份）。
- `Math_GetAbs` 加进了 Shared：它就是 `fabsf(value − standard)`，ins.c 已经 include 了 math.h，用 fabsf 就行，user_math 的两处改动可以撤掉（user_math.c 末尾还少一个换行）。要留的话，按根目录 notes 第 2 节规则 8 在第 7 节记一笔。
- 注释：
  - `ins_bmi088_temp_pid` 的注释写“输出给 BMI088_SetGyroTempCompensation”，没有这个函数。
  - ins.h 里 `INS_Init` / `INS_Update` 的注释、robot.c 第 36 行的注释还写着“1 s 内标定”，按 notes 改。
  - `/*传入TIM10_CH1*/` 可以并进 ins.h 的函数注释。
- 逗号后面加空格：`(SPI_HandleTypeDef *hspi, TIM_HandleTypeDef *htim)`。

按 notes 写法的对照（Claude 在临时目录照接口写了一份，只给模型对比，不在工程里）。Kp 0.2、Ki 0.004、范围 ±0.25 ℃、5000 个样本、超时 120 s：
- 接 24 V：96 s 时 valid 变 1，之后 20 分钟一直是 1，只标定 1 次；温度 39.71~39.96 ℃，占空比约 41%，没饱和过。
- 没接 24 V：到超时（125 s）开始标定，valid 变 1。
- 环境降 3 ℃：温度在 39.63~40.33 ℃，valid 不掉。
- 换成 Kp 0.5、Ki 0.05：40 s 到温，标定时 39.93 ℃。
- 模型参数是猜的，只能说明量级，上板以实测为准。

改正（2026-11-05，用户让 Claude 按审查改；第一版原样备份在 `Gimbal/Backup/ins_heat_v0_2026-11-04`，含 user_math 的两个文件）：
- ins_config.h：安装矩阵挪回它的注释下面；加 `INS_TEMP_TARGET_C`（40 ℃，用户第一版的值）、`INS_HEAT_TIMEOUT_MS`（120 s）；Kp / Ki 改成 0.5 / 0.05，名字用户第一版的 `INS_TEMP_PID_KP` / `KI` 没改。
- ins.c：
  - 删了 `INS_BMI088_DEGREE`、`ins_bmi088_temp`、`#include "tim.h"`、`"user_math.h"`；温度检查挪进标定分支，用 `fabsf`、`>`，加超时条件；去掉中间的 return 和 valid 里的温度条件。
  - 新增 `INS_RestartCalibration()`（三处清零都用它）、static `ins_heat_tim`；`INS_CALIBRATE_SAMPLES` 改成 5000，新增 `INS_TEMP_BAND_C`。
  - `PID_Init` 的限幅改成 0~1；PWM 只在 BMI088 初始化成功时启动，去掉 `HAL_TIM_Base_Start`；`INS_SetPWM` 用 `ins_heat_tim`、乘 ARR + 1，删掉自己的限幅；`INS_Temp_Update` 读到局部变量。
  - 注释：PID 那行改对，`INS_Calibrate` 的注释补上“只能标定一次”。用户的函数名、读温度放在 `INS_Update` 开头、读失败关加热都保留。
- ins.h：两个函数和 valid 的注释按现在的行为改，逗号后加空格。robot.c：注释改，逗号后加空格。
- `Shared/Algorithm/user_math.c/.h` 撤回到改之前（`git checkout HEAD`），`git diff` 没有差别，Shared 净改动为零。

改正后的验证：
- ARM 清理编译无警告（FLASH 40384 B、RAM 3520 B）。ins.c 单独加 `-Wall -Wextra -Wconversion -Wfloat-conversion -Wdouble-promotion` 也没有警告。
- 把 `INS_HEAT_TIMEOUT_MS` 写成 0：工程的编译选项（`-Wall`）下没有警告；加 `-Wextra` 会多一个“unsigned < 0 永远为假”的警告，不要紧。
- HostTest 16 个场景 0 失败，CarSim 12 个 0 失败。
- 主机模型（同上，跑改好的 ins.c 原文件）：
  - 接 24 V：39.6 s 到温，标定 1 次，之后 20 分钟 valid 一直是 1。标定时真实温度 39.93 ℃，之后 39.93~40.01 ℃（读数 39.875~40.000），占空比约 41%，没饱和过；每毫秒都有样本。
  - 没接 24 V：120 s 超时后开始标定，125.0 s valid 变 1，之后不掉。
  - 10~13 分钟环境降 3 ℃：温度 39.83~40.20 ℃，valid 不掉。
  - 20 分钟 yaw 漂 0.33°/分钟，和 5 s 标定的随机误差（约 0.27°/分钟，1σ）是一个量级；模型的零偏只随温度变，没有别的漂移。
- **还没上板。**

下一步：上板，按上面的验收第 1~7 条做（先测不加热的板温，再定目标温度和 PI 参数）。要接 24 V。

## 板间通信：云台板发底盘指令（2026-11-03 定接口，用户写）

双板方案里云台板是主控：每 10 ms（`CHASSIS_LINK_PERIOD_MS`；2026-11-21 以前是每 1 ms，见下面「为什么这样写」最后一条）把底盘指令 `ChassisCmd_t` 经板间 CAN 帧 0x110 发给底盘板。底盘板的接收 2026-11-01 已写好，帧格式见 `Shared/Link/chassis_link.h` 开头（解释见 Chassis_test/notes.md「接口」）。

2026-11-03 已做（Claude，按用户的选择）：`chassis_link.c/.h` 从 Chassis_test/App 原样搬到 `Shared/Link`，`ChassisMode_e`、`ChassisCmd_t` 从 Infantry_Chassis.h 移进 chassis_link.h，两个工程编译同一份，帧格式和模式编号只有一处；chassis_link.h 加了 `ChassisLink_SendCmd` 的声明；本工程 CMake 加了 `Shared/Link/chassis_link.c` 和 include 目录 `Shared/Link`。代码逻辑没改：两个工程清理编译无警告，烧进 Flash 的内容和搬之前逐字节相同。

数据流：`gimbal_test`（调试器改）+ `Gimbal_GetFeedback` 的 `mode`、`yaw_rel_deg` → `GimbalTestCmd_Update` → `ChassisCmd_t` → `ChassisLink_SendCmd(&hcan1, …)` → 0x110 → 底盘板 `ChassisLink_GetCmd` → `Chassis_SetCmd`。合并后指令源换成 robot_cmd（遥控 / 键鼠），发送这一段不变。

```c
/* Shared/Link/chassis_link.h（声明已加，函数体写在 chassis_link.c） */
/* 主循环每 1 ms 调一次，放在各路 SendAll 之后；hcan 传两块板之间那路（云台板默认 CAN1）。按上面的帧格式打包发出。
   只发不收，不用 Init：CAN 已由 DJI_MotorManager_Start 启动。速度、角度先限到 int16 装得下的范围再转换。
   cmd 为 NULL 返回 HAL_ERROR；其余返回 CAN_Bus_SendStdData 的结果，3 个发送邮箱都满时是 HAL_BUSY（这一帧丢掉，下一毫秒照常发）。 */
HAL_StatusTypeDef ChassisLink_SendCmd(CAN_HandleTypeDef *hcan, const ChassisCmd_t *cmd);

/* gimbal_test_cmd.h：include chassis_link.h（只用它的类型），GimbalTest_t 加 3 个字段，Update 多一个输出。
   字段名按用户第一版：原来的 mode 改名 gimbal_mode，三个新字段放在 pitch_deg 后面 */
#include "chassis_link.h"

typedef struct
{
    GimbalMode_e gimbal_mode;
    float yaw_deg;
    float pitch_deg;
    ChassisMode_e chassis_mode;     /* 底盘：0 无力 / 1 不跟随 / 2 跟随云台 / 3 小陀螺 */
    float vx_mps;                   /* 平移速度，沿枪口为正，m/s */
    float vy_mps;                   /* 枪口左边为正，m/s */
    /* ……三个方波字段不变…… */
} GimbalTest_t;

void GimbalTestCmd_Update(uint32_t now_tick, const GimbalFeedback_t *feedback,
                          GimbalCmd_t *gimbal_cmd, ChassisCmd_t *chassis_cmd);
```

要写的三处：

1. chassis_link.c 的 `ChassisLink_SendCmd`：
   - `data[0]` = mode，`data[1]` = 0；
   - vx、vy × 1000 是 mm/s，云台角 × 100 是 0.01°；每个先 `Math_Clamp` 到 ±32767，再 `roundf` 四舍五入，再转 `int16_t`；
   - 高字节在前写进 `data[2..7]`：照文件里的 `ChassisLink_ReadS16` 反着写一个 WriteS16（高字节 `(uint8_t)((uint16_t)v >> 8)`，低字节 `(uint8_t)v`）；
   - 最后 `return CAN_Bus_SendStdData(hcan, CHASSIS_LINK_CMD_ID, data, 8U);`；
   - 要加 `#include <math.h>`（roundf）和 `"user_math.h"`（两个工程都编了 user_math.c）。
2. `GimbalTestCmd_Update`：底盘指令的 mode、vx、vy 取 `gimbal_test` 的三个新字段，`gimbal_yaw_rel_deg` 填 `feedback->yaw_rel_deg`；mode 是 FOLLOW 或 SPIN、而云台**实际**模式 `feedback->mode` 不是 IMU 时，降成 NO_FOLLOW。`gimbal_test` 的初值不用改：没写的字段为 0，底盘就是 RELAX、速度 0。
3. robot.c 的 `Robot_Loop`：多一个 `ChassisCmd_t chassis_cmd`（原来的 `cmd` 改名 `gimbal_cmd`，免得分不清）；第 1 步改成 `GimbalTestCmd_Update(now, &feedback, &gimbal_cmd, &chassis_cmd)`；第 3 步两个 SendAll 之后加 `(void)ChassisLink_SendCmd(&hcan1, &chassis_cmd);`；加 `#include "chassis_link.h"`。`Robot_Init`、CAN 接收回调、CMake 都不用改。

为什么这样写：

- 打包写在 chassis_link 里、不写在 robot.c：帧格式（字节位置、单位、字节序）和底盘板的解包在同一个文件里，改的时候对着改。
- 不加 Init、模块里不存 hcan：只发不收，不用配过滤器；hcan 每次传进去，发送这边没有状态。
- 发的是 `yaw_rel_deg`（编码器角，相对底盘）：底盘的坐标变换和跟随环要的就是云台相对底盘的角，不是对地的 IMU 角；它在任何云台模式下都有。
- FOLLOW、SPIN 只在云台 IMU 模式下放行（Chassis_test/notes.md「容易错的地方」第 1 条）：编码器模式下云台跟着底盘转，yaw_rel 不变——FOLLOW 时只要 yaw_rel 不为 0，底盘就一直转下去；SPIN 时云台被底盘带着转，平移方向也跟着转，车在地上走圆圈。云台 RELAX（包括被锁住）时没力，可能被底盘靠摩擦带着转，跟随就可能一直追。
- 降成 NO_FOLLOW 而不是 RELAX：底盘还有力，wz 按斜坡停下来（720°/s² 时从 180°/s 停下约 0.25 s），平移照常；RELAX 是断电滑行。判断用实际模式、不用指令：云台被锁在 RELAX 时，指令还是 IMU。
- 联锁放在指令源：链路只管传；底盘板不知道云台在什么模式。
- SendCmd 放在 SendAll 之后：每毫秒 CAN1 上云台板只发 0x1FE 和 0x110 两帧，3 个邮箱够用；两帧都在邮箱里时 bxCAN 按 ID 先发 0x110（`TransmitFifoPriority = DISABLE`），先后其实无所谓。
- 每 1 ms 发：底盘板 50 ms 超时，偶尔丢一帧不要紧；云台角的延迟也小（小陀螺 180°/s 时 1 ms 差 0.18°）。2026-11-21 改成每 10 ms：RS05 那一路加 1 kHz 的 0x110 负载 64%~78%，降到 100 Hz 是 54%~65%；50 ms 超时是连丢 5 帧；底盘拿到的相对角每 10 ms 才更新，每 100°/s 比 1 kHz 时最多多落后约 1°（180°/s 时约 1.8°），跟随环比这慢得多。见根目录 notes 最后一节。

容易错的地方：

1. float 转 int16 前先限幅：超出范围直接转在 C 里是未定义行为。本工程的编译器实际是先转成 32 位、再取低 16 位（`vcvt.s32.f32` + `sxth`，2026-11-03 看过汇编），40 m/s 的 40000 会变成 −25536，方向反了。
2. 用 roundf，别直接截断：float 存不准小数，2.10° × 100 截断是 209、1.004 m/s × 1000 截断是 1003（主机上试过：0.001~5 m/s 每 1 mm/s 取一个值，45 个少 1；0.01~180° 每 0.01° 取一个值，1143 个少 1）。对控制没影响，但验收对数时会以为错了。
3. 字节序：高字节在前，和底盘板的 `ChassisLink_ReadS16` 对应。负数直接转成 uint16 再拆高低字节（有符号转无符号按模 65536 算，C 里有定义）。
4. 返回 HAL_OK 只说明进了发送邮箱，不说明底盘板收到：本工程 `AutoRetransmission = DISABLE`，每帧只发一次，总线上没有别的节点应答（底盘板和电机都没上电）就丢掉，下一帧照常进邮箱。收没收到只能在底盘板上看。
5. 只接调试器 3.3 V 时这路 CAN 发不出去：收发器的 5 V 没电，几毫秒就 bus-off（已知问题第 11 条）。本工程 .ioc 没开 Automatic Bus-Off Management，bus-off 后要复位才恢复；底盘工程开了。两块板都要有 5 V（接 24 V 或插 micro USB）。想省掉复位，就在本工程 .ioc 里也把两路 CAN 的这一项改成 Enable，再生成代码。
6. 上电默认 RELAX，RELAX 要保持一段时间：底盘电机还没反馈时收到运动模式，底盘会锁住，要再收到一次 RELAX 才解除（和云台一样）。两块板的 1 ms 不同步，底盘板每毫秒只取最新一帧，偶尔有一帧被下一帧盖掉、没被读到，所以 RELAX 不能只发一帧。调试器改值、遥控拨杆都远长于 1 ms，现在不成问题；以后 robot_cmd 别写成“只发一帧 RELAX”。

验收（两块 C 板就能做，不用电机）：

1. 接线：两块板的 CAN1（2-pin 口）直连，CANL 接 CANL、CANH 接 CANH；两块板都接 24 V 或插 USB。按原理图两块板都有板载 120 Ω（根目录 notes 第 5 节），正好是总线两头的两个终端；以后这路上挂 GM6020 时，它们的终端电阻都关。
2. 只有一个调试器时：云台板上把 `gimbal_test` 的初值临时写成 `.gimbal_mode = GIMBAL_MODE_IMU, .chassis_mode = CHASSIS_MODE_FOLLOW, .vx_mps = -1.234f, .vy_mps = 0.567f`，烧好后让它自己跑；调试器接底盘板（Chassis_test），看：
   - `chassis_link_tick` 跟着 HAL tick 走（每 10 ms 跳一次，离 HAL tick 不超过 10 ms 左右；2026-11-21 以前是每毫秒都收到）；
   - Infantry_Chassis.c 的 `chassis_cmd`：mode 1、vx −1.234、vy 0.567、gimbal_yaw_rel_deg 0（yaw 电机没接，编码器角一直是 0）。云台指令是 IMU，但没电机时被锁在 RELAX，联锁看实际模式才会把 FOLLOW 降成 1；收到 2 就是联锁看成了指令模式。vx 取负数、绝对值超过 0.256 m/s，高字节才不为 0，字节拼错能看出来（第一版的错误会收成 −0.210）。底盘没电机，`chassis_fault` = 1、`chassis_mode` 是 RELAX，这是对的；`chassis_cmd` 是收到的指令，不受影响。
   - 测完把初值改回去。有两个调试器就直接在云台板上改 `gimbal_test`。
   - 这一条原来（2026-11-03 定接口时）写的是 vx 0.123、云台保持无力：vx 的高字节正好是 0，云台指令和实际都是 RELAX，下面「第一版审查」里的两个错都看不出来，已改。
3. 断线：拔掉板间线，50 ms 后 `chassis_cmd` 变成 RELAX、速度 0；插回后恢复。云台板被调试器暂停也一样（停发就等于断线）。
4. 接上 yaw 电机（24 V）后：RELAX 下手转云台，底盘板的 `chassis_cmd.gimbal_yaw_rel_deg` 跟着变，俯视逆时针为正。
5. 全车（电机都在时）：Chassis_test/notes.md「上板步骤」的第 3 步。

### 第一版审查（2026-11-03）

用户写了 chassis_link.c 的 `ChassisLink_BuildFrame` + `ChassisLink_SendCmd`、gimbal_test 的三个字段和联锁、robot.c 的发送。审查方法：ARM 清理编译；主机测试（CLion 自带的 MinGW gcc 13.1，`-Wall -Wextra`；chassis_link.c、gimbal_test_cmd.c 原文件 + 假 HAL，测试代码在临时目录），把云台这边打包的帧直接喂给同一个文件里的底盘解包，看收到的值。

- 对的：帧 ID、DLC、mode 字节、`data[1]` 为 0（`data` 初始化成 0）；vy 和云台角的高低字节；先限幅再转 int16；NULL 返回 HAL_ERROR；底盘指令的 vx、vy、云台角分别取自 gimbal_test 和 feedback；robot.c 在 SendAll 之后发。ARM 清理编译无警告（FLASH 37008 B、RAM 3384 B）；Chassis_test 的固件没变（底盘板不调发送，被裁掉）。
- 要改：
  1. chassis_link.c 第 91 行 `data[2] = (int8_t)cmd->vx_mps;`：写进去的是 m/s 的整数部分，不是 `vx_int16` 的高字节。主机测试 9 组里错 7 组：0.5 → 0.244、1.0 → 0.488、2.0 → 0.720、−0.5 → +0.012（方向反了）、−1.0 → −0.232。只改这一行后 9 组全对。vx 在 0~0.255 m/s 时高字节本来就是 0，所以小的正速度看不出来。
  2. 联锁（gimbal_test_cmd.c 第 38 行）看的是 `gimbal_test.gimbal_mode`（指令），应该看 `feedback->mode`（实际）：云台被锁在 RELAX（上电 1 s 内就切 IMU、IMU 失效、电机掉线）时指令仍是 IMU，FOLLOW、SPIN 照样发出去（主机测试：指令 IMU、实际 RELAX，给 SPIN 发出 3）。
  3. 联锁把降级写回了 `gimbal_test.chassis_mode`（第 41 行），调试器里的输入被改掉：先给底盘 FOLLOW、再把云台切 IMU，云台进了 IMU，底盘还是 NO_FOLLOW，要重新输一次 2。用局部变量降级、只改发出去的指令即可。第 2、3 条这样改后，主机测试 7 项全过。
- 建议改（不影响结果）：
  - 删掉第 4、5 行的 `<sys/types.h>`、`<sys/_intsup.h>`（应该是 CLion 自动加的）：用不到；`_intsup.h` 是 newlib 的内部头文件，换个编译器就没有（主机测试要放一个空文件才编得过）。
  - 6 个 `(int8_t)` 改成 `(uint8_t)`（`data` 是 uint8_t）：现在靠 GCC 的实现定义行为（有符号数右移、超出范围转 int8）才对，开 `-Wconversion` 时这 6 行都报警告。按上面写一个和 `ChassisLink_ReadS16` 对应的 WriteS16，3 个量各调一次，就不会再出第 1 条那种抄错一行的问题。
  - BuildFrame 里写上 `data[1] = 0U;`：帧的 8 个字节在一个函数里写全，不依赖调用者清零。
  - 没用 roundf：截断最多差 1 个单位（2.10° 收成 2.09°），对控制没影响，验收对数时注意。
  - robot.c 第 78 行的注释不对：SendAll 只是把帧放进发送邮箱就返回，不等发完；两帧都在邮箱里时硬件按 ID 先发 0x110，也谈不上阻塞电机帧。放在 SendAll 之后，只是邮箱不够时先让电机帧进邮箱。调用前加 `(void)`（和 SendAll 一致）；robot.c 直接用到 `ChassisCmd_t` 和 `ChassisLink_SendCmd`，自己 `#include "chassis_link.h"`（现在是经 gimbal_test_cmd.h 间接带进来的，换成 robot_cmd 后就没了）。
  - gimbal_test_cmd.h：第 26 行注释还写着“改 mode”；`vx_mps`、`vy_mps` 没写坐标系和正方向；Update 的声明里形参叫 `cmd`、定义里叫 `gimbal_cmd`。gimbal_test_cmd.c 第 47 行的注释：底盘板不只用云台角做跟随，平移的坐标变换也用它。
- 改正（2026-11-03，用户让 Claude 按上面改）：
  - chassis_link.c：删掉两个 `sys/` 头文件，加 `<math.h>`；加 `ChassisLink_WriteS16`（和 ReadS16 对应，先转 uint16 再拆高低字节）；BuildFrame 里三个量限幅后 `roundf` 再转 int16，`data[1] = 0U`，三个量各调一次 WriteS16；SendCmd 里 `data` 不再先清零（BuildFrame 8 个字节都写）。
  - gimbal_test_cmd.c：联锁看 `feedback->mode`，用局部变量 `chassis_mode` 降级，不改 `gimbal_test`；云台角那行的注释改成“坐标变换和跟随都用它”。gimbal_test_cmd.h：补了 vx、vy 的坐标系和正方向、chassis_mode 的降级说明，注释里的 mode 改成 gimbal_mode，声明的形参名和定义一致。
  - robot.c：`#include "chassis_link.h"`；调用前加 `(void)`；注释改成实际原因（邮箱不够时先让电机帧进邮箱；两帧都进了邮箱时硬件按 ID 先发 0x110，和调用顺序无关）。
- 改正后的验证：ARM 清理编译无警告（Gimbal_test FLASH 37112 B、RAM 3384 B；Chassis_test 的固件和改之前逐字节相同）；chassis_link.c 加 `-Wextra -Wconversion` 也没有警告；主机测试（同上，不再需要给 `_intsup.h` 放空文件）：往返 9 组全对（2.10° 收成 2.10），验收值 vx −1.234、vy 0.567 收到原值，超范围饱和在 ±32.767 m/s、±327.67°、不翻符号，NULL 返回 HAL_ERROR；联锁 7 项全过（指令 IMU、实际 RELAX 时 FOLLOW / SPIN 发 1，云台进了 IMU 后 FOLLOW 自动恢复，`gimbal_test.chassis_mode` 不被改）。
- 下一步：按上面验收的第 1~3 条在两块 C 板上测。

## 遥控器：DR16 + robot_cmd（2026-11-04 定接口，用户写第一版）

上车后底盘落地跑之前，要有遥控器随时让全车无力。robot_cmd 取代调试器用的 gimbal_test_cmd，把遥控器（以后还有键鼠）转成 `GimbalCmd_t` 和发给底盘板的 `ChassisCmd_t`。DR16 驱动放 `Shared/Devices/DR16`，robot_cmd 放 `App/robot_cmd`。键鼠这一版不做：键鼠数据从 DR16 来还是从图传链路来，要看用的图传和当年规则，确认后再加。

用户 11-04 定的：左摇杆走、右摇杆瞄；右拨杆管云台（下 = 全车无力）、左拨杆管底盘；robot.c 只调 robot_cmd，gimbal_test_cmd 留着；右拨杆在上、IMU 还没好时先发编码器模式；.ioc 由 Claude 用 CubeMX 命令行改。

### 硬件和 .ioc

- DBUS 口和 PWM 口共用一个 24-pin 排针（C 板手册第 12~13 页）：C8 = DBUS 信号，B8 = 5 V，A8 = GND。信号经三极管 PMBT3904 反相后接 UART3_RX（PC11），STM32 按普通串口收。
- **接收机的 5 V 只有接 24 V 才有**：B 排是 VCC_5V_M（24 V 经 TPS54540 降压），手册原话“USB 供电只供给电源网络 VCC_5V，不支持由电源网络 VCC_5V_M 供电的板载外设，例如 PWM 外设接口”。只插 USB、只接调试器时接收机不上电。
- PC10（USART3_TX）：原理图里 UART3_TX 只出现在 MCU 引脚旁，没找到接到别处，.ioc 里让 USART3 占着它没关系。
- .ioc（Claude 用 CubeMX 命令行改，等 IMU 加热、USB 虚拟串口两项的 .ioc 改动提交后叠在上面）：USART3 Asynchronous，引脚选 PC11 RX / PC10 TX；100000 bps，Word Length 9 Bits（含校验位）、Parity Even、Stop Bits 1，Data Direction Receive Only；USART3_RX 用 DMA1 Stream1（通道 4），外设到内存、Normal、字节宽度；打开 USART3 全局中断（空闲中断靠它），抢占优先级 5（和 SPI1、DMA 一样；CAN 是 0）。生成 `usart.c/.h`（`huart3`），main.c 多一行 `MX_USART3_UART_Init()`。
- 帧格式（DR16 手册 `docs/硬件资料/` 里还没有，下面是照大疆例程记的，手册到了核对）：8 位数据、偶校验、1 位停止；每帧 18 字节，帧间隔约 14 ms（以手册为准）。各字段从第 0 字节的最低位起连续排，低位在前：

| 位 | 内容 | 值 |
|---|---|---|
| 0~10 | ch0（例程：右摇杆左右） | 364~1684，中值 1024 |
| 11~21 | ch1（例程：右摇杆上下） | 同上 |
| 22~32 | ch2（例程：左摇杆左右） | 同上 |
| 33~43 | ch3（例程：左摇杆上下） | 同上 |
| 44~45 | 拨杆 sw[0]（大疆步兵例程当右拨杆用） | 1 上、3 中、2 下 |
| 46~47 | 拨杆 sw[1]（左拨杆） | 同上 |
| 48~127 | 鼠标 x / y / z（int16）、左右键、键盘 | 这一版不解 |
| 128~143 | 保留（新固件是拨轮） | 不解 |

哪个通道是哪个摇杆、推哪边变大、哪个拨杆在左，网上资料说法不一，按桌面验收第 2 条实测，`robot_cmd_config.h` 里的下标跟着改。

### 数据流

DR16 →（DMA + 空闲中断）→ dr16（中断里解码、检查，存最新一帧）→ robot.c `DR16_GetData` → robot_cmd（加上 ins 的 valid、云台反馈）→ `GimbalCmd_t` → `Gimbal_SetCmd`；`ChassisCmd_t` → `ChassisLink_SendCmd` → 0x110 → 底盘板。

`Robot_Loop()` 每 1 ms：`INS_Update` → `INS_GetFeedback` → `Gimbal_SetImu` → `Gimbal_GetFeedback` → `DR16_GetData` → `RobotCmd_Update` → `Gimbal_SetCmd` → `Gimbal_Update` → 每路 CAN `SendAll` → `ChassisLink_SendCmd`。

### DR16 驱动（Shared/Devices/DR16/dr16.h、dr16.c）

```c
/* dr16.h */
#include "main.h"

#define DR16_CH_MAX         660     /* 摇杆偏离中值最大 660（原值 364~1684，中值 1024） */
#define DR16_TIMEOUT_MS     100U    /* 超过这么久没收到合法帧算掉线（约 7 帧） */

typedef enum
{
    DR16_SW_UP = 1,
    DR16_SW_DOWN = 2,
    DR16_SW_MID = 3
} DR16_Switch_e;                    /* 数值就是帧里的原值 */

typedef struct
{
    uint8_t online;                 /* 最近 DR16_TIMEOUT_MS 内收到过合法帧；上电后还没收到过时为 0 */
    int16_t ch[4];                  /* 摇杆，减过中值：-660~660 */
    DR16_Switch_e sw[2];            /* 两个拨杆 */
} DR16_Data_t;

/* 记下 huart，开始接收（DMA + 空闲中断）。返回 HAL_UARTEx_ReceiveToIdle_DMA 的结果。 */
HAL_StatusTypeDef DR16_Init(UART_HandleTypeDef *huart);
/* robot.c 的 HAL_UARTEx_RxEventCallback 里调：收到完整一帧就解码、检查、存下，再重新启动接收。 */
void DR16_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size);
/* robot.c 的 HAL_UART_ErrorCallback 里调：HAL 出错时已经停了接收，这里重新启动。 */
void DR16_ErrorCallback(UART_HandleTypeDef *huart);
/* 主循环每 1 ms 调：关中断拷一份最新一帧，按 now_tick 算 online。 */
void DR16_GetData(uint32_t now_tick, DR16_Data_t *data);
```

dr16.c：

- static：huart（Init 时存；两个回调先比是不是它，以后别的串口的回调也走 robot.c 的同一个函数）；DMA 缓冲区 36 字节（两帧长）；最新的合法帧（`DR16_Data_t`，其中 online 不用）；收到它时的 tick；收到过没有。
- 启动接收：`HAL_UARTEx_ReceiveToIdle_DMA(huart, 缓冲区, 36)`，Init 和两个回调都调它。
- `DR16_RxEventCallback`：事件类型是空闲（`HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_IDLE`）并且 size == 18，才解码 → 检查 → 合法就存下、记 tick（`HAL_GetTick()`）、置“收到过”。之后除了半满事件（HT），都重新启动接收。
- 解码：按上表取 4 个通道、2 个拨杆，通道减 1024。
- 检查（大疆例程的做法）：4 个通道减完都在 ±700 以内，两个拨杆都是 1~3；有一项不对整帧丢掉，不存、不记 tick。
- `DR16_GetData`：关中断（`__get_PRIMASK` / `__disable_irq` / `__set_PRIMASK`，同 chassis_link）拷最新帧、tick、收到过；online = 收到过 && `(int32_t)(now_tick − tick) <= DR16_TIMEOUT_MS`。

### robot_cmd（App/robot_cmd/robot_cmd.h、robot_cmd.c、robot_cmd_config.h）

```c
/* robot_cmd.h */
#include "gimbal.h"         /* GimbalCmd_t、GimbalFeedback_t */
#include "chassis_link.h"   /* ChassisCmd_t */
#include "dr16.h"           /* DR16_Data_t */
#include "ins.h"            /* InsFeedback_t，只看 valid */

/* 指令层：遥控器 → 云台指令、底盘指令（底盘指令经板间 CAN 发给底盘板）。以后键鼠、视觉也加在这里。
   每 1 ms 在 Gimbal_GetFeedback、DR16_GetData 之后，Gimbal_SetCmd 之前调。没有 Init：内部状态初值为 0。 */
void RobotCmd_Update(uint32_t now_tick, const DR16_Data_t *rc, const InsFeedback_t *imu,
                     const GimbalFeedback_t *feedback, GimbalCmd_t *gimbal_cmd, ChassisCmd_t *chassis_cmd);
```

```c
/* robot_cmd_config.h */
/* 通道、拨杆的下标：先照大疆例程填，桌面验收第 2 条实测后改这里 */
#define ROBOT_CMD_CH_VX             3       /* 左摇杆上下：推上 = 前进 */
#define ROBOT_CMD_CH_VY             2       /* 左摇杆左右：推右 = 往右（vy 为负） */
#define ROBOT_CMD_CH_YAW            0       /* 右摇杆左右：推右 = 往右转（yaw 减小） */
#define ROBOT_CMD_CH_PITCH          1       /* 右摇杆上下：推上 = 抬头 */
#define ROBOT_CMD_SW_GIMBAL         0       /* 右拨杆：下 全车无力 / 中 编码器 / 上 IMU */
#define ROBOT_CMD_SW_CHASSIS        1       /* 左拨杆：下 不跟随 / 中 跟随 / 上 小陀螺 */

/* 上电后先发这么久 RELAX：两块板的电机都有反馈了再给闭环 / 运动模式，不然会被锁住 */
#define ROBOT_CMD_STARTUP_MS        2000U
/* 摇杆死区（原值，满量程 660）：松手后不一定正好回中 */
#define ROBOT_CMD_DEADBAND          10
/* 摇杆推满时：底盘速度（m/s，先给小）；云台目标角每秒变多少（°/s，云台斜坡 100°/s，超过它也走不快）。
   方向反了把对应的值写成负数 */
#define ROBOT_CMD_VX_MAX_MPS        1.0f
#define ROBOT_CMD_VY_MAX_MPS        1.0f
#define ROBOT_CMD_YAW_MAX_DPS       90.0f
#define ROBOT_CMD_PITCH_MAX_DPS     60.0f
/* 目标最多领先实际角多少度；超过以后摇杆再往那边推，目标不再加 */
#define ROBOT_CMD_LEAD_MAX_DEG      10.0f
```

robot_cmd.c 内部 static 只要三个：上一周期发出去的云台模式、yaw 目标、pitch 目标（坐标系跟着模式走，和 `GimbalCmd_t` 一样）。`RobotCmd_Update` 按这个顺序：

1. 定模式。掉线（`rc->online` 为 0），或者上电不到 `ROBOT_CMD_STARTUP_MS`（直接和 `now_tick` 比）→ 云台、底盘都 RELAX。否则按下面两张表。右拨杆在中时，跟随、小陀螺会被第 4 步的联锁降成不跟随。

| 右拨杆 | 云台 | 底盘 |
|---|---|---|
| 下 | RELAX | RELAX（全车无力） |
| 中 | ENCODER | 看左拨杆 |
| 上 | IMU；`imu->valid` 为 0 时 ENCODER | 看左拨杆 |

| 左拨杆 | 底盘 |
|---|---|
| 下 | NO_FOLLOW |
| 中 | FOLLOW |
| 上 | SPIN |

2. 发出去的云台模式和上一周期不同 → 两个目标同步成新模式下的当前角：IMU 用 `feedback->yaw_imu_deg` / `pitch_imu_deg`，其他用 `yaw_rel_deg` / `pitch_rel_deg`（和 gimbal_test_cmd 一样）。
3. 云台不是 RELAX 时，摇杆累加到目标：过了死区才算，角速度 = 摇杆 / 660 × 最大角速度（yaw 取负：推右往右转），每周期加 角速度 × 0.001。领先量 = `Math_WrapDeg180(目标 − 本模式的当前角)`：角速度为正且领先量已经 ≥ `ROBOT_CMD_LEAD_MAX_DEG`，或者角速度为负且领先量 ≤ −它，这一周期不加。加完 `Math_WrapDeg180`。两个轴一样，写成一个函数调两次。
4. 底盘：vx = 摇杆 / 660 × `ROBOT_CMD_VX_MAX_MPS`，vy 取负（推右是往右，y 朝左为正），都过了死区才算；跟随、小陀螺在云台**实际**模式（`feedback->mode`）不是 IMU 时降成 NO_FOLLOW（和 gimbal_test_cmd 一样）；`gimbal_yaw_rel_deg` 填 `feedback->yaw_rel_deg`。

### robot.c、CMake

- robot.c（用户写）：`#include "usart.h"`、`"dr16.h"`、`"robot_cmd.h"`，去掉 `"gimbal_test_cmd.h"`；`Robot_Init` 里 `DR16_Init(&huart3)`，失败进 `Error_Handler()`；`Robot_Loop` 第 1 步改成 `Gimbal_GetFeedback(&feedback)` → `DR16_GetData(now, &rc)` → `RobotCmd_Update(now, &rc, &imu, &feedback, &gimbal_cmd, &chassis_cmd)` → `Gimbal_SetCmd(&gimbal_cmd)`；加 `HAL_UARTEx_RxEventCallback(huart, Size)` 转给 `DR16_RxEventCallback`，`HAL_UART_ErrorCallback(huart)` 转给 `DR16_ErrorCallback`。
- 顶层 CMakeLists.txt（Claude，文件建好后加）：`App/robot_cmd/robot_cmd.c`、`${SHARED_DIR}/Devices/DR16/dr16.c`，include 目录 `App/robot_cmd`、`${SHARED_DIR}/Devices/DR16`。`gimbal_test_cmd.c` 照编（没人调用，链接时被裁掉）。要方波调参时，在 robot.c 里把 `RobotCmd_Update` 那行换回 `GimbalTestCmd_Update`；这时遥控器管不了车，底盘别落地。

### 为什么这样写

- 掉线判断在驱动，“掉线 → 全车无力”在 robot_cmd：驱动只报数据新不新，怎么处理是指令层的事。chassis_link 超时直接给 RELAX，是因为它的数据本身就是指令；DR16 的全 0 不是合法数据，驱动不替上层定“安全值”。
- 掉线恢复后直接按拨杆位置恢复，不要求先拨到下：比赛中遥控偶尔断一下，不该要操作手重新解锁。云台、底盘被锁住时，照旧要拨一次下（RELAX）。
- 右拨杆下 = 全车无力：一个动作停全车；全车 RELAX 也是解除云台、底盘锁定的办法。
- IMU 没好时先发编码器模式（用户 11-04 选的）：加热恒温以后，上电约 1 分钟 IMU 才 valid（见「第 3 步」）。照原来的做法，右拨杆在上就会被锁成无力，也不好判断 IMU 什么时候好。降成编码器模式时，跟随、小陀螺被联锁降成不跟随；IMU 好了自动切过去，目标同步、不跳。运行中 IMU 失效也在同一周期退到编码器模式（robot.c 里 `Gimbal_SetImu` 和 `RobotCmd_Update` 用的是同一份 ins 数据），云台的“IMU 失效锁定”只在指令源仍要 IMU 时才会触发。
- 上电 2 s RELAX：底盘、云台在电机还没反馈时收到运动 / 闭环模式会锁住（「板间通信」容易错的第 6 条、已知问题第 7 条）。两块板同时上电，2 s 够电机报到；IMU 不靠这个等，见上一条。用 `now_tick` 判，不另存变量。
- 摇杆给角速度，目标在 robot_cmd 里累加：`GimbalCmd_t` 是角度，以后视觉也给角度；松手云台停在当前目标。斜坡、加速度限制云台和底盘模块里都有，robot_cmd 不再加。
- 领先量限制代替限位：robot_cmd 不知道云台限位（`gimbal_config.h` 只给 gimbal.c 用），IMU 模式下限位在对地坐标系里还随底盘倾斜变；看领先量就不用知道限位。不加这个，顶在限位上推住摇杆 2 s，目标会跑出去 120°，反推要等 2 s 才有反应。只停止累加、不把目标往实际角拉：被手扶住、被打偏时目标不跟着跑（云台第一版的 hold_release 问题）。
- 解码放在中断里：检查要先解码；18 字节解码只是几十条移位指令，主循环只拷结构体。
- DMA 用 Normal、每帧重启：空闲中断自动对齐帧头，上电时从一帧中间开始收也只丢这一帧；Circular 要自己算环形缓冲区里的位置。
- gimbal_test_cmd 留着：HostTest、CarSim 的 28 个场景都用它给精确的角度、速度，调参的方波也在它里面。

### 容易错的地方

1. Word Length 选 9 Bits：STM32 的字长包含校验位，选 8 Bits + Even 只剩 7 位数据。
2. 出错要重启接收：DMA 接收时出任何错（校验、帧、噪声、溢出），HAL 都会停掉接收，再调 `HAL_UART_ErrorCallback`（本工程 HAL 1.8.5 的 `HAL_UART_IRQHandler`）。不在里面重新启动，插拔一次接收机、上电时一个毛刺就再也收不到，看起来就是遥控器掉线、整车无力。
3. 半满事件：`ReceiveToIdle_DMA` 也开了 DMA 半满中断。缓冲区 36 字节时，第 18 个字节一到就回调一次（类型 HT，size 也是 18），接着空闲再回调一次（类型 IDLE）。只认 IDLE；HT 时别重启（DMA 还在跑，会返回 HAL_BUSY）。
4. 缓冲区要比一帧长：等于 18 时一帧正好收满，HAL 只回调“传输完成”（类型 TC），空闲那次不回调；按第 3 条只认 IDLE，就一帧也收不到。
5. 上电还没收到过帧：tick 初值是 0，只按 `now − tick ≤ 100` 算，上电前 100 ms 会判成在线，存的拨杆却是 0（不是合法值）。要单独记“收到过”。
6. 中断里写、主循环读：关中断整体拷，不然会读到半新半旧的一帧；超时按有符号数比（同 chassis_link）。
7. 判坏帧的门限留余量：满量程是 660，大疆例程用 ±700。卡在 660 的话，万一哪个遥控器推满读到 661，推满时的帧全被丢掉，100 ms 后整车无力。
8. 同步看“发出去的”云台模式，不看拨杆：掉线恢复、上电满 2 s、IMU 好了自动切 IMU，这几种情况拨杆都没动，发出去的模式却变了，都要同步，不然云台会转向旧目标。
9. 4 个通道都要过死区：松手后差几个数，云台目标会慢慢转（2 / 660 × 90°/s ≈ 0.3°/s），底盘会慢慢走。
10. 领先量先 `Math_WrapDeg180` 再比：yaw 不限位时，目标 179°、实际 −179° 差的是 −2°，不是 358°。
11. 拨杆从上拨到下会经过中间档，可能有一帧（约 14 ms）是编码器模式；有第 8 条的同步，不会跳。

### 验收（C 板 + DR16 + 遥控器，接 24 V，不用电机）

0. 准备：DR16 手册放进 `docs/硬件资料/`，核对上面的帧格式和串口参数；接收机和遥控器对频（步骤见手册）。DR16 的线插 DBUS 口（C8 信号、B8 5 V、A8 GND，别插反）。
1. 收帧：遥控器开机，dr16.c 里存最新帧的变量有值，tick 每 14 ms 左右变一次。
2. 摇杆和拨杆：每个摇杆推到四个方向的头，记哪个通道变、推满读多少（应约 ±660）；松手记回中后的读数（定死区）；每个拨杆拨三档，记哪个 sw 变、读数是不是 1 / 3 / 2。和 `robot_cmd_config.h` 的下标、方向不一样就改宏。
3. 掉线：关遥控器 → 100 ms 后 online 变 0，gimbal.c 的 `gimbal_cmd.mode` 变 0（RELAX）；开机后恢复，模式按拨杆。
4. 接收恢复：拔插接收机的线、调试器暂停几秒再继续，之后都能回到在线。
5. robot_cmd（没电机时云台被锁在 RELAX，看指令就行）：右拨杆中 → `gimbal_cmd.mode` 为 1；上 → IMU 没好时 1，好了（`ins_feedback.valid` 变 1）自动变 2；推右摇杆，robot_cmd 的 yaw 目标往负走，走到比当前角小 10° 停住（领先量限制），松手不动。底盘指令在云台板上是局部变量；有第二块板时，按「板间通信」验收那样接，在底盘板上看 `chassis_cmd`。
6. ARM 清理编译无警告；HostTest、CarSim 照跑通过，加上 robot_cmd 的场景（Claude 写）。

### 主机测试（Claude 写）

- dr16：假 HAL 的 `HAL_UARTEx_ReceiveToIdle_DMA` 记下驱动给的缓冲区，测试往里填字节、再调回调：已知帧解出来的值；HT 事件不重复处理、不重启；长度不对、超范围、拨杆为 0 的帧丢掉；出错回调重新启动接收；上电还没收到过时 online 为 0；100 ms 超时，有符号比较。
- robot_cmd：HostTest 的模型里把指令源换成 robot_cmd（给假的 `DR16_Data_t`）：上电 2 s 内 RELAX；拨杆组合 → 模式；IMU 没好 → 编码器，好了自动切 IMU、不跳；掉线 → 全车 RELAX，恢复后不跳；跟随、小陀螺降级；摇杆方向和推满的速度；死区；pitch 顶在限位上推住 2 s，再反推立刻有反应。

#### 进度

- 2026-11-04 定接口（见上）。DR16 手册还没放进来。下一步：用户写 dr16.c/.h、robot_cmd.c/.h、robot_cmd_config.h、robot.c 的第一版；.ioc 等 IMU 加热、USB 两项提交后由 Claude 改，CMake 等文件建好后加。

## 换 RS05（2026-11-04 定方案；2026-11-08 做成了并列工程，本工程没换）

用户 2026-11-03 定的：云台只用电流模式，别的都去掉；两个轴都换；接 CAN1；canTimeout 100 ms；CAN1 打开自动重发。2026-11-04 用户让先只做驱动，本工程不动。

2026-11-08 用户让按这一节写一份 RS05 版、和本工程并列：`Test_Module/Gimbal/Gimbal_test_RS05`（主机测试 `Test_Module/Gimbal/HostTest_RS05`），进度和区别见其 notes.md。本工程还是 GM6020，代码没动。下面这几节是那边照着改的依据，RS05 的注意事项也还记在这里。

现状：驱动 `Shared/Devices/RS05/rs05.c/.h`，和 `C:\Clion\RS05` 里的是同一份（用法、协议、主机测试、单电机上板步骤见 `C:\Clion\RS05\notes.md`）。主机测试 98 项全过，**还没上板**。本工程的 CMake 2026-11-04 已经加了 rs05.c 和 include 目录（用户想在 CLion 里看到），还没有代码调用，链接时整个被裁掉，烧进 Flash 的内容和加之前逐字节相同。

### 要改的地方

| 文件 | 改什么 |
|---|---|
| gimbal.h | `#include "dji_motor_manager.h"` 换成 `"rs05.h"`；`Gimbal_Init` 的两个参数换成 `RS05_Manager_t *` |
| gimbal.c | 见下面的几条 |
| gimbal_config.h | `*_ESC_ID` → `*_CAN_ID`（上位机里设，两个电机要不同）。<br>`*_ECD_OFFSET` → `*_ZERO_RAD`（float，RELAX 下扶到中值，读 `motor.position_rad`；和 GM6020 一样写死，见下面「中值（零点）」）。<br>`GIMBAL_CURRENT_LIMIT` 5000 → 1.0（A，约 0.67 N·m，和 GM6020 的 5000 ≈ 0.68 N·m 差不多）。<br>速度环 PID 占位值按同样力矩换算：GM6020 单位 × 约 0.0002（3/16384 × 0.741 / 0.67），Kp 20 → 0.004；不换的话 1°/s 的误差就给 20 A。<br>`GIMBAL_PITCH_GRAVITY_FF` 单位改成 A |
| robot.c | 两个 DJI manager 换成一个 `RS05_Manager_t`（CAN1）。<br>Init 顺序：`RS05_Manager_Init` → `Gimbal_Init` → `INS_Init` → `RS05_Manager_Start`。<br>接收回调里把 CAN1 的帧交给 `RS05_Manager_ProcessRxFrame`；第 3 步换成 `RS05_Manager_SendAll`。<br>云台板上没有大疆电机了，DJI manager 删掉，以后加发射机构再加回来 |
| CMakeLists.txt | `Shared/Devices/RS05/rs05.c` 和 include 目录已经加了（2026-11-04）；换的时候去掉 DJI_Driver 的 6 个 .c 和 include 目录 |
| Gimbal_test.ioc | CAN1 的 Automatic Retransmission 改成 Enable（.ioc 里是 `CAN1.NART=ENABLE`，生成 `AutoRetransmission = ENABLE`；以前这里写的 `NART=DISABLE` 是错的，2026-11-08 在 Gimbal_test_RS05 上生成确认过），用 CubeMX 重新生成 |
| test_cmd、ins、chassis_link | 不动 |
| HostTest、CarSim（主机测试，2026-11-03 进的仓库） | 现在按 GM6020 模拟：编 DJI 驱动，模型发 0x205 / 0x206 反馈，从 0x1FE 取电流。<br>换了以后改成编 rs05.c；模型按 RS05 应答：每收到一帧指令回一帧类型 2，走使能序列，从写 iq_ref 的帧取电流（约 0.67 N·m/A）。<br>两个假 can_bus 还要补 `CAN_Bus_SendExtData`、`CAN_Bus_ConfigExtIdMask`。电机模型可以照 `C:\Clion\RS05\notes.md` 里主机测试的写法 |

gimbal.c：

- `GimbalAxis_t`：`DJI_Motor_t motor` → `RS05_Motor_t motor`，`ecd_offset` → `zero_rad`，加 `int8_t direction`。RS05 驱动不管方向，方向只在下面两处用。
- `Gimbal_AxisInit`：`RS05_Register(bus, &axis->motor, can_id)`，不用 MotorControl。
- `Gimbal_AxisRead`：每周期直接读电机里的反馈，不用判断有没有新帧。
  - `angle_deg = direction × Math_WrapDeg180((position_rad − zero_rad) × 57.2958)`
  - `rate_dps = direction × velocity_rad_s × 57.2958`
  - 角度是 ±4π 循环的，差值折到 ±180° 后和循环无关。
- `Gimbal_AxisOutput`：`RS05_SetCurrent(&axis->motor, gimbal_mode != GIMBAL_MODE_RELAX, direction × 限幅后的电流)`。RELAX 时驱动发停止帧，电机进 Reset、真的没力。
- 在线判断换成 `RS05_IsOnline(&motor, now_tick, GIMBAL_OFFLINE_TIMEOUT_MS)`：100 ms 内有反馈，并且没有故障位。
- 单位宏 `GIMBAL_DEG_PER_ECD`、`GIMBAL_DPS_PER_RPM` 换成 `GIMBAL_DEG_PER_RAD`。
- 去掉 `dji_gm6020.h`、`motor_control.h`，直接 `#include "PID.h"`（现在是经 motor_control.h 间接带进来的）。
- `Gimbal_AxisControl`、`Gimbal_UpdateMode`、IMU 模式、重力前馈都不动。

### 中值（零点，2026-11-07 改：以果园机器人工程的实测为准）

- 能和 GM6020 一样写死。RS05 上电位置在输出轴一圈以内是绝对的（圈数不保存）：用户的果园机器人工程 2026-10-22 两次断电验证过（`C:\Project\Fruit-picking robot\notes.md` 第 2 节「RS05」，细节摘在 `C:\Clion\RS05\notes.md`「零点」）。2026-11-04 这里按手册公式推断"上电可能差整数个 46.45°"，是错的（果园工程当时也这么推过，被实测推翻），已删掉。
- 做法就是上面 `Gimbal_AxisRead` 的写法：RELAX 下扶到中值，读 `motor.position_rad` 填进 `*_ZERO_RAD`；`angle_deg = direction × Math_WrapDeg180((position_rad − zero_rad) × 57.2958)`。和 GM6020 的 (ecd − offset) 折到 ±4096 一样：通电时数的圈、类型 2 的 ±4π 循环、上电读数范围（zero_sta 为 0 时 0~2π、为 1 时 −π~π）差的都是 2π 的整数倍，折一下就没了。不用类型 6 设零，也不用管 zero_sta。
  - 例：果园那台 RS05 断电前读 8.709，断电重启读 2.426（差 2π）。中值假如是 3.741，两次 (position − zero) 折到 ±π 都是 −1.315 rad。
- 前提：RS05 直接带 yaw / pitch 轴（1:1）。中间有传动比 n 时，上电只能确定到轴的 360° / n（果园的机械臂经过履带，RS05 要转约 285° 机械臂才转 180°，又用 CSP 绝对目标，所以才要处理跳变点）。
- 还要上板确认：果园测的是 mechPos（0x7019，类型 17 读），这里用的是类型 2 的角度；两者是不是一回事，果园工程也还没确认。按 RS05 notes 上板第 7 步测一次。

### CAN（这几条是换的时候必须注意的）

- 负载：每个 RS05 每毫秒一帧指令 + 一帧应答，都是扩展帧（131~160 bit）。两个 RS05 加 0x110 约 64%~78%，现在两个 GM6020 是 44%~54%（都是 0x110 1 kHz 时算的；2026-11-21 降到 100 Hz 以后约 54%~65%、34%~42%）。双板方案嫌 CAN1 太满，可以把 RS05 接云台板的 CAN2（单板方案 CAN2 是底盘，不行），只改 robot.c 一处；不过 0x110 要的 CAN1 就得另外启动（现在是电机 manager 的 Start 顺带启动的）。
- 仲裁：RS05 应答（类型 2）的前 11 位是 0x080~0x0BF，比 0x110、比发给 RS05 的所有指令（使能 0x0C0、停止 0x100、写参数 0x480）都优先。
  - 现在 CAN1 是 `AutoRetransmission = DISABLE`，仲裁输了也不重发。按现在 robot.c 的顺序（先发电机帧、后发 0x110）：yaw 指令先发出去，邮箱里 0x110 比 pitch 指令优先，接着发 0x110。0x110 发完时，yaw 的应答如果已经准备好，就和 pitch 指令同时起步，pitch 指令输掉、丢掉；RELAX 时丢的是 0x110。
  - 会不会撞上取决于电机回应答的延迟（手册没写）。GM6020 时没这个问题，因为 0x1FE、0x110 都比它的反馈（0x205、0x206）优先。
  - 所以要开自动重发。代价：总线上没有别的节点应答时（电机、底盘板都没上电），3 个邮箱一直重发、占着，新帧返回 HAL_BUSY；有节点上电后先发出邮箱里最多 3 帧旧帧。RELAX 时那是停止帧，闭环时是旧的 iq_ref，电机刚上电在 Reset，不会执行。
  - 不开的话，robot.c 要先发 0x110、再发 RS05，让 C 板这三帧背靠背发完。这靠时序，主循环被中断拖慢就可能又撞上。
  - 不开重发还有一个后果：使能序列里某一帧在总线上丢了，驱动发现不了（"2 ms 没回反馈就重来"只看电机有没有在回话）。比如刚上电的电机丢了 run_mode 那一帧，就会停在运控模式里，写 iq_ref 不出力、反馈却显示在运行，要给一次 RELAX 再进闭环才恢复。
- 邮箱：F4 每路 3 个发送邮箱。每周期 yaw、pitch 各一帧，加 0x110，正好 3 个，这一路上别再加别的周期帧（0x110 降到 100 Hz 以后只有发它的那个周期用满，再加周期帧要错开那个周期）。
- 过滤器：RS05 用 CAN1 组 1（can_bus.h 预留的），只收类型 2。底盘板的 CAN1 也在这一路上，它的过滤器只收标准帧，RS05 的帧进不来。

### 和 GM6020 不一样的地方

- RELAX 时电机断开（停止帧，进 Reset）。闭环时驱动先发 4 帧使能序列（写 run_mode、写 canTimeout、写 iq_ref = 0、使能），约 4 ms 后才出力。
- 调试器暂停：暂停时 HAL tick 不走，云台不会判掉线（GM6020 也是）。区别在电机侧：RS05 设了 canTimeout，100 ms 收不到指令就进 Reset；继续运行后驱动自己重新使能（约 5 ms）。暂停期间 pitch 会掉下来，继续后按速度限幅（200°/s）拉回来。
- 故障位（欠压、三相电流、过温、磁编码、堵转过载、未标定）不为 0 → 算掉线 → 云台锁住。pitch 一直顶在机械限位上出力可能触发堵转过载。这一版不清故障，出现了给电机断电重启。
- 有 7.75:1 减速箱，齿隙手册没写。IMU 模式下齿隙在环里，调参时留意。
- 断电后圈数不保存，只剩输出轴一圈内的位置；云台代码把差值折到 ±180°，不受影响（见「中值（零点）」）。
- 和 C 板一起上电时，RS05 约 1.4 s 内不回话（果园工程实测）。这段时间里要求闭环会锁住，和上电时电机还没反馈就要求闭环一样；等它回话后给一次 RELAX 再进。
- 角速度分辨率约 0.09°/s（GM6020 是 6°/s），速度环的 D 项能用了。

### 上板顺序

1. 先单电机上板走一遍，确认类型 2 的角度上电就是一圈内的绝对角（见上面「中值（零点）」最后一条）。2026-11-09 起用 `Device_Test/RS05_test`（步骤见其 notes.md；原来的 `C:\Clion\RS05` 第 7 步也是测这个）。
2. 再按上面改本工程，连同 HostTest、CarSim 的电机模型一起改，两个主机测试都跑通后再上板，然后按「v1 调试步骤」从头标定、调参。

## v1 调试步骤与验收

1. 看反馈：上电默认 RELAX，只发 0 电流。手转时 `gimbal_yaw.motor.encoder` 跟着变。
2. 标定：扶到正前方 / 水平，记下 `motor.encoder` 填进 `GIMBAL_*_ECD_OFFSET`；pitch 推到上下极限记 `angle_deg`，填软限位（留几度余量）；按约定正方向手转，`angle_deg` 和 `rate_dps` 都应变大，否则方向改 -1。
3. 首次闭环：电流限幅保持小值，`mode` 改 1，把目标改动 5° 左右，云台应往目标方向走。
4. 速度环：看 `speed_pid.target`（目标角速度）和 `rate_dps` 的跟随，先调 P 再加 I（pitch 有重力，P 不够时会下垂，靠 I 或 `GIMBAL_PITCH_GRAVITY_FF`）。
5. 角度环：手推看回位；把 `yaw_square_deg` 设成 10 左右用方波看超调和调节时间（斜坡会把阶跃变缓，看阶跃时可临时把 `GIMBAL_RAMP_DEG_PER_MS` 调大）。斜坡运动中 `target_deg - angle_deg` 应接近 0；把 `GIMBAL_SPEED_FF_RATIO` 改成 0 可对比无前馈时的落后量（约为斜坡速度 / 角度环 Kp）。前馈在斜坡停下时会突然归零，若停止时有超调，可把系数调到 1 以下或提高速度环带宽。
6. 保护：拔掉一个电机的 CAN 线，整个云台应无力，`gimbal_fault` 变 1。

验收：两轴稳在设定角，手推回位不振荡，阶跃无明显超调，掉线自动无力。电流限幅调好再放开。

调参看波形：USB 虚拟串口（CubeMX 开 USB_OTG_FS Device_Only + USB_DEVICE 的 CDC 类，时钟 PLLQ 改 7 得到 48 MHz）+ VOFA+ 等上位机。VOFA+ 的 JustFloat 格式：若干个小端 float，后接帧尾 `0x00 0x00 0x80 0x7F`。

## 标定记录（测完填）

| 项 | 值 |
|---|---|
| yaw / pitch 所在总线、电调 ID | 代码默认 CAN1，ID1 / ID2，待按实际接线确认 |
| yaw 中值（encoder） | 待测 |
| pitch 中值（encoder） | 待测 |
| pitch 上限 / 下限（deg） | 待测（代码占位 20 / -15） |
| yaw 限位 | 代码 2026-11-01 用户改成 ±180（不限位）；以前占位 ±90 |
| yaw / pitch 的 motor_direction | 待测 |
| 速度环 / 角度环 PID | 待调（代码占位：角度 Kp 8，速度 Kp 20） |
| C 板轴向（静止时读 +1 g 的轴朝哪、各轴右手定则正转方向） | 2026-10-30 实测：板子平放时 +z 朝上（读 +0.99 g，当时哪面朝上待确认）；手转测试第一段第 4 步抬起的边在 +y 方向，第二段先抬的边在 −x 方向、后抬的在 +x 方向。面对 +y 那条边时 +x 在右手边。对应实物的哪条边待用户确认 |
| 陀螺仪零偏、噪声（未恒温） | 2026-10-30：零偏 (0.226, −0.027, 0.090) dps，约 9 分钟后复测均值差 ≤ 0.012 dps；单个样本噪声 0.20~0.25 dps；加速度噪声约 3.5 mg，静止时模长约 0.991 g |
| 安装矩阵 `INS_INSTALL_MATRIX` | 待定（C 板装到云台后定；代码占位为单位矩阵）。2026-11-10 用户：整车第一版 C 板装在炮管上，X 朝前、Y 朝左、Z “朝右”（按右手系应是朝上，待确认）；Z 朝上就是单位矩阵。上车时用 `BMI088_DATA.acc_g` 确认：水平静止 ≈ (0, 0, +1)，抬炮口时 `acc_g[0]` 变正 |
| 静止 yaw 漂移（未恒温） | 2026-10-30：上电后约 9 分钟内平均约 −0.3°/分钟（前 5 分钟约 −0.4，之后约 −0.24），前提是期间板子没动 |
