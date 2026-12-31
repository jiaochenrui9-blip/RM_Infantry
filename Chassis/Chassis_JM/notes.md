# Chassis_JM 笔记（F405 底盘，四个轮子换 YHorizon-JM）

> 队友打的 F405 板当底盘主控，四个轮子的电机换成 YHorizon-JM 驱动板 + 灵足 RS02 本体（7.75:1），走 JM 原生协议、直接给电流（Iq），驱动是 `Shared/Devices/JM`。和同级的 `Chassis_3508`（四个 C620 + M3508）并列：板子、`.ioc`、底盘逻辑都一样，只改电机那一层。
> 板子的硬件（网表、引脚表、STB、插座线序、上板记录）见 `../Chassis_3508/notes.md` 和它的 README；底盘的接口、模式、计算顺序见 `Chassis/Chassis_test/notes.md`；JM 的协议、驱动、实测见根目录 notes 最后 JM 那节和 `Device_Test/JM_test/notes.md`。跨模块约定见 `RM_Infantry/notes.md`。
> 最后更新：2026-12-27 底盘自转角速度经板间帧 `0x0A0` 发给云台板，INS 去掉恒温和姿态解算、改成静止标定（见「当前状态」第一条），ARM 0 警告、没上板。2026-12-26 限功率的代码写好、没上板，上限 1000 W 等于不限，设真实上限前先拟合系数，录数据的方案定了、代码没写（见「以后」的功率控制）；同日算了变速小陀螺和平移时的实际转速（也在「以后」），代码没改。2026-12-25 上车核对过：`CHASSIS_SPIN_DPS` 现在是 `200 °/s`（轮速约 12.4 rad/s，没到 15.0 的限幅），小陀螺匀速段云台 yaw 编码器量到 199.8~200.5 °/s，旋转半径 0.27 m、轮子半径 0.076 m 对得上，参数已经在板子上。2026-12-22 `CHASSIS_ROTATE_RADIUS_M` 由 `0.20f` 改为 `0.27f`（按实车中心到轮心距离约 27 cm 修正，轮子半径保持 `0.076f`）；`CHASSIS_SPIN_DPS = 250 °/s` 时目标轮速约 `15.50 rad/s`，超过 `CHASSIS_WHEEL_MAX_RAD_S = 15.0f` 会被限幅到约 `241.9 °/s`；ARM Debug 编译 0 警告（FLASH 61880 B / RAM 10688 B），待重烧上车核对。2026-12-21 晚间 放开落地底盘参数（[chassis_config.h](App/chassis_config.h)：`CHASSIS_CURRENT_LIMIT_A 1.0 -> 4.0 A`、`CHASSIS_SPEED_I_LIMIT_A 0.42 -> 1.5 A`、`CHASSIS_SPEED_KP 0.39 -> 0.55`、`CHASSIS_FOLLOW_KP 3.0 -> 4.5`、`CHASSIS_ACCEL_MPS2 3.0 -> 5.0 m/s²`，保留 `CHASSIS_SPIN_DPS = 250 °/s`），ARM Debug 0 警告，待烧录上车复测。此前实测底盘无力静止时 `CAN1` 持续 `TEC 0 REC 124 LEC 填充错误`（`CAN2` 为 `0/0`），断电量 CAN1 `CANH–CANL = 24 Ω`（F405 的 R10 + 4 块 JM 的 R20 共 5 颗 120 Ω 并联），拆掉中间 3 颗 R20、只留总线两端后底盘已恢复正常。同日 `Shared/Devices/JM/jm.c` / `jm.h` 增加 1.8 指令超时故障（`0x0080`）自动清除：不出力且已关桥（`enable == 0 && driving == 0`）且仅报 `0x0080` 时，借 100 ms 问状态周期发一次 `CLEAR_FAULT`（`0x04`），下一轮立刻发 `GET_STATUS` 刷新状态（其余硬件故障仍保持闩锁；`JM_Motor_t` 保持 32 B 布局不变，各 watch 脚本兼容）；`Chassis_JM`（FLASH 61948 B / RAM 10688 B）与 `Gimbal_test_JM`（FLASH 75276 B / RAM 12072 B）均 0 警告编译通过，已烧录 `Chassis_JM.elf` 到 F405。此前用 `JM_test_F405` 实测读出底盘 4 轮固件信息：仅 `FR(#1)` 为固件 `1.8`（带 50 ms 租约，`Kt 0.105`，`415 Hz / Kp 0.418 / Ki 363`），`BR(#2) / BL(#3) / FL(#4)` 均为固件 `1.6`（无租约，`Kt 1.200`，带宽 `425 / 180 / 425 Hz`），四台电流上限均为 `20 A`、减速比 `7.75`；读取 `FL(#4)` 时抓到一次 `CAN1 REC 121`（总线有间歇性错误/接触不良，触发 1.8 租约 `0x0080`）；已 `clear` 清故障并烧回 `Chassis_JM.elf`，4 轮全部 `0x0000` 在线。`chassis_config.h` 小陀螺转速 `CHASSIS_SPIN_DPS` 改为 `180.0f` °/s（2 s 一圈，轮速约 8.27 rad/s），ARM Debug 0 警告。对接 JM 云台并补底盘脚本：① `CMakeLists.txt` 将 `GIMBAL_CONFIG_DIR` 切到 `../../Gimbal/Gimbal_test_JM/App/gimbal` 并去掉未用的 `rs05.c`；② `App/robot.c` 将 CAN2 云台 yaw 监听由 `RS05_Manager_t / RS05_Motor_t` 换为 `JM_Manager_t / JM_Motor_t`（只收不发，CAN2 组 17 收 `0x300~0x3FF`，与组 16 `0x110` 不冲突；用 `JM_IsOnline` 判 20 ms 超时与故障/多圈状态），ARM Debug 全量编译 0 警告（FLASH 61764 B、RAM 10688 B），待烧录上车架空核对轮向后测小陀螺；③ 新增 `tools/chassis_watch.py`（自动识别 `yaw_kind = jm`，离线核对 10 符号通过），并在 `Gimbal_test_JM/tools/gimbal_watch.py` 补上 `set vx / set vy`。2026-12-20 节点号顺序改为俯视从左上（前左）到左下（后左）顺时针 4、1、2、3（4 前左、1 前右、2 后右、3 后左，与 3508 版电调 ID 一致），ARM Debug 编译 0 警告（FLASH 62688 B、RAM 10680 B），未上板。2026-12-14 目录整理：本工程从 `F405_Project/Chassis_test/Chassis_JM` 挪到 `Chassis/Chassis_JM`，CMake 的 `SHARED_DIR` 改成 `../../Shared`、`GIMBAL_CONFIG_DIR` 改成 `../../Gimbal/Gimbal_test_RS05/App/gimbal`；代码没改，`.bin` 和挪之前逐字节相同，不用重烧。文中还在用的路径改了，旧记录里的路径按根目录 notes「2026-12-14 仓库目录重新分类」那节的对照表找。2026-12-13 最后 节点号定成 1 前右、2 前左、3 后左、4 后右（俯视逆时针），`chassis_config.h` 跟着改。之前 第 1~3 步的代码按定好的写法一次写完：去掉大疆驱动；轮子结构体 `ChassisWheel_t`（`JM_Motor_t` + 方向 + 速度环 PID）；`Chassis_Update` 每 2 ms；INS 不加热。ARM 0 警告，主机仿真对过，没上板；上板还是按第 1、2、3 步分开验收。见「当前状态」。同日早些时候 从 Chassis_3508 复制出来，代码还是 3508 的（`.bin` 和 Chassis_3508 逐字节相同）；分析了改成 JM 要动哪些地方，拆成第 0 步（硬件，不写代码）+ 4 步，见「改成 JM 的步骤」；另一条路（烧 c620 兼容镜像、代码基本不改）为什么这次不走，见最后。

## 当前状态

- **2026-12-27 底盘自转角速度发给云台板（代码写完，没上板）**：
  - `robot.c` 每 1 ms 经 CAN2 发一帧 `0x0A0`（`ChassisLink_SendGyro`，DLC 2，int16，0.1 °/s，俯视逆时针为正），`ins_feedback.valid` 为 0 时不发。云台板还没写接收，现在发出去没人用：JM 电机和 C 板的过滤器都不收这个 ID。
  - `App/ins` 重写：只出 `valid`、`yaw_rate_dps`。去掉恒温（PID、TIM3 PWM、温度门槛）和姿态解算，`INS_Init` 只传 SPI；CMake 不再编 `Attitude.c`、`IST8310.c`。`.ioc` 没动，TIM3_CH3 还配着、代码不启动它（第二版板加热 MOS 管栅极有 10 k 下拉）。
  - 零偏标定和云台板一样要求静止：每个样本的角速度、加速度和已累加样本的均值比（3 °/s、0.03 g），超了从头来，没有超时。整车绕竖直轴匀速慢转看不出来。
  - `ins_config.h` 的 `INS_UP_AXIS` 是底盘 z 轴在板子坐标系里的方向（安装矩阵的第三行），现在填 `{0, 0, 1}`，没标定。
  - 验证：ARM Debug 0 警告；电脑上用假 BMI088、假 CAN 跑过：静止时第 5000 个样本标完，中途转动或只有加速度变化都从头来，一直晃就一直不 valid，发出的 ID、长度、字节序、限幅对。
  - 上板要看（上电后车静止约 5 s）：`ins_init_status` 是 0；`ins_calibrate_count` 到 5000、`ins_feedback.valid` 变 1；手推车身俯视逆时针转，`ins_feedback.yaw_rate_dps` 为正（反了改 `INS_UP_AXIS` 的符号，读数几乎不动说明轴不对）。
  - 当前构建（`build/Debug/Chassis_JM.elf`，2026-12-27 21:25）VOFA 读地址：`ins_feedback.yaw_rate_dps`（float）`0x20002184`、`chassis_wz_dps`（float）`0x20000310`；排查用：`ins_feedback.valid`（uint8）`0x20002180`、`ins_calibrate_count`（uint32）`0x20002154`、`ins_init_status`（uint8）`0x200000fc`、`ins_gyro_offset[0..2]`（float）`0x20002174`/`0x20002178`/`0x2000217c`。重编后地址可能变化，需按最新 `.elf`/`.map` 重查。
- 2026-12-13 第 1~3 步的代码一次写完（通信、轮子 rad/s、速度环），没上板。和 Chassis_3508 比，App 里只有这 5 个文件不同（`diff -rq`）：
  - `Infantry_Chassis.c`：轮子结构体 `ChassisWheel_t` 照云台的 `GimbalAxis_t`，只有 `JM_Motor_t motor`、`int8_t direction`、`PID_t speed_pid` 三个字段。目标、实际、输出在 `speed_pid` 的 `target` / `actual` / `out`，反馈在 `motor.velocity_rad_s`，发出去的电流在 `motor.current_a`，不另存。`Chassis_WheelInit` = `PID_Init` + `JM_Register`；离线用 `JM_IsOnline`（100 ms）；从 RELAX 进运动模式时 `PID_Reset`；`Chassis_WheelRpm` 改名 `Chassis_WheelSpeed`，出轮子 rad/s，`PID_SetTarget` 存进各轮；第 5 步速度环：`方向 × velocity_rad_s` → `PID_Calculate(…, CHASSIS_DT_S)` → `JM_SetCurrent(m, 1, 方向 × 输出)`，RELAX（包括掉线锁住）时 `JM_SetCurrent(m, 0, 0)`、不算 PID。`Chassis_SetCmd`、模式和锁定、斜坡、坐标变换、逆运动学的式子都没动。
  - `Infantry_Chassis.h`：include `jm.h`，`Infantry_Chassis_Init(JM_Manager_t *)`；加 `CHASSIS_UPDATE_PERIOD_MS`（2），`Infantry_Chassis.c` 的 `CHASSIS_DT_S` 由它算（0.002 s，斜坡和速度环都用），robot.c 也按它调，周期只存这一份。
  - `robot.c`：`JM_Manager_t robot_can1`，Init / Start / SendAll / 接收回调换成 JM 的；`Chassis_Update` 按 tick 差每 2 ms 调一次（`robot_chassis_tick`）；INS、`Chassis_SetCmd`、`JM_Manager_SendAll` 还是每 1 ms。总线负载由 SendAll 定（每次 2 帧，加应答 4 帧/ms，约 44%~54%），和 dt 无关；SendAll 降到 2 ms 的话每个电机成了 4 ms 一帧，一次发 4 个也不行（F4 只有 3 个发送邮箱）。
  - `chassis_config.h`：节点号 4 / 1 / 2 / 3（前左、前右、后右、后左；俯视从左上到左下顺时针，与 3508 版电调 ID 排法一致，2026-12-20 从 2 / 1 / 4 / 3 改来）；方向先都填 −1；限流 `CHASSIS_CURRENT_LIMIT_A` 1 A；速度环 Kp 0.39、Ki 1.56、Kd 0，积分限幅 `CHASSIS_SPEED_I_LIMIT_A` 0.42 A（换算见第 3 步）；`CHASSIS_WHEEL_MAX_RAD_S` 15。
  - `ins/`：底盘不恒温。12-27 又改过，现在的样子见本节第一条。
  - CMake：不编 `DJI_Driver` 的四个文件、不加它的头文件目录，换成 `Devices/JM/jm.c` 和 `Devices/JM`。
- 方向先都填 −1 是推的：JM 的正方向是从输出轴那面看逆时针，输出轴朝车外装的话，正转推车体俯视顺时针；朝车里就是 +1。车上怎么装的没核对，第 1 步手转定。
- 验证（12-13）：
  - ARM Debug 全量编译 0 警告，FLASH 63888 B、RAM 10736 B。
  - 主机仿真（MinGW，`Infantry_Chassis.c` + `PID.c` + `user_math.c` 原样编，JM 的三个函数换成桩，轮子按“转速变化率 = 50 rad/s² 每 A × 电流”）：前进 1 m/s，逻辑目标 −9.30 / +9.30 / +9.30 / −9.30 rad/s（和第 2 步的数一样），小陀螺 36°/s 四个 +1.65；速度环都收敛到目标，方向 −1 时物理转速正好是目标取反（两边都乘了方向，是负反馈）；运动中离线 → 四个 `enable` 0 并锁住，回来还锁着，给一次 RELAX 再进小陀螺又能转。
  - 没测：真实 CAN 收发和总线负载、`JM_IsOnline` 的故障和多圈条件（桩一直返回在线）、2 ms 节拍下真实电机的响应。

## 工程是怎么建的（2026-12-13）

1. 从原来的 `F405_Project`（git 跟踪的文件）复制到这里；网表、README、notes 没拷，板子的资料只在 Chassis_3508 留一份。
2. `.ioc` 改名 `Chassis_JM.ioc`，只改 `ProjectManager.ProjectFileName`、`ProjectManager.ProjectName` 两行（CRLF 保持；Git Bash 的 `sed -i` 会把 CRLF 改成 LF，要用 `sed -b`）。CMake 工程名 `Chassis_JM`，`SHARED_DIR`、`GIMBAL_CONFIG_DIR` 改成 `../../../`（工程在仓库根目录下三层）。
3. 验证：
   - ARM Debug 全量编译 0 警告，FLASH 65344 B、RAM 11136 B；`.bin` 和改名前的 F405_Project 逐字节相同（SHA256 `efc644b2…5127c4eeb`）。
   - 和 HEAD 里的 F405_Project 比，复制的 153 个文件只有 `.ioc`、`CMakeLists.txt` 不同。
   - CubeMX 6.15 命令行按 `Chassis_JM.ioc` 在临时副本里重新生成（32 个文件），和工程里的完全一样（只多出一个空目录 `Drivers/CMSIS/Device/ST/STM32F4xx/Source`，git 不管空目录）。
4. `.ioc` 不用为 JM 改：CAN1 1 Mbps（分频 2 / BS1 16 / BS2 4 / SJW 4），自动重发、自动离线恢复都开着（`can.c` 里 `AutoRetransmission`、`AutoBusOff` 都是 ENABLE）。JM 那一路必须开自动重发：电机的 `0x300` 比 Iq 指令优先，不重发的话 F405 的帧输掉仲裁就直接丢。
5. CLion 打开 `Chassis/Chassis_JM`，照别的工程建 OpenOCD 下载配置，输出 `build/Debug/Chassis_JM.elf`。

## 和 Chassis_3508 比：哪些不动，哪些要改

不动（框架）：`main.c` 和 CubeMX 生成的代码；`robot.h`，`Robot_Init` / `Robot_Loop` 的顺序（INS → 指令 → 云台相对角 → `Chassis_SetCmd` → `Chassis_Update` → 发送）；CAN2 那一路（0x110、用 yaw RS05 的应答算云台相对角、20 ms 超时）；INS、USB（INS 12-27 起只有本工程改了）；底盘模块的对外函数和内部流程（`Chassis_SetCmd`、模式和掉线锁定、`Chassis_Ramp`、坐标变换、逆运动学的式子）。这些和 Chassis_3508 逐字保持一样，`diff` 两边的 App 就只剩电机那一层，以后改底盘逻辑好同步。

要改（内部）：

| 位置 | 现在（3508） | 改成（JM） |
|---|---|---|
| `CMakeLists.txt` | 编 `dji_motor.c`、`dji_motor_manager.c`、`dji_m3508.c`、`motor_control.c`，头文件目录 `Devices/DJI_Driver` | 换成 `Shared/Devices/JM/jm.c` 和 `Devices/JM`；`PID.c` 本来就在编 |
| `robot.c` | `DJI_MotorManager_t robot_can1`，`DJI_MotorManager_Init / Start / SendAll / ProcessRxFrame` | `JM_Manager_t`，`JM_Manager_Init / Start / SendAll / ProcessRxFrame`。Start 配 CAN1 组 3（收 0x300~0x3FF）；SendAll 每次发 2 帧、轮流，每个电机 2 ms 一帧，每 100 ms 拿一帧问状态；总线约 44%~54% |
| `Infantry_Chassis.h` | include `dji_motor_manager.h`；`Infantry_Chassis_Init(DJI_MotorManager_t *)` | include `jm.h`；参数换成 `JM_Manager_t *`。这是唯一要变的对外函数签名 |
| `Chassis_MotorInit` | `DJI_M3508_Register` + `MotorControl_Init`（速度环、方向、限流都在大疆的电机层里） | `JM_Register(manager, motor, 节点号)` + 每个轮子一个 `PID_Init`。JM 驱动只管通信：不管方向、没有速度环，电流只钳到固件上限 ±20 A |
| `Chassis_ModeUpdate` | `DJI_Motor_IsOnline(m, now_tick, CHASSIS_OFFLINE_TIMEOUT_MS)`；`MotorControl_SetMode(DISABLE / SPEED)` | `JM_IsOnline(m, now_tick, CHASSIS_OFFLINE_TIMEOUT_MS)`：反馈没超时 + 没故障 + 多圈已建立，超时由调用者给，`Infantry_Chassis.c` 里的 100 ms 照用（比问状态那一轮的 4 ms 长得多）。进 RELAX 时不出力（`JM_SetCurrent(m, 0, 0)`，驱动自己先发一次 DISABLE 关桥）；进运动模式时 `PID_Reset`（原来 `MotorControl_SetMode` 里做的就是这个） |
| `Chassis_WheelRpm` | 目标是转子 rpm：`Infantry_Chassis.c` 的 `CHASSIS_MPS_TO_RPM` 里乘了 `DJI_M3508_REDUCTION_RATIO`（19.2） | JM 反馈的是输出轴（就是轮子）的 rad/s：m/s 换 rad/s 只除以轮子半径，不乘减速比；上限换成 rad/s |
| `Chassis_Update` 第 4、5 步 | `MotorControl_SetTargetSpeed(int16 rpm)`、`MotorControl_Update` | 目标保持 float；速度环自己算：方向 × 反馈 → `PID_Calculate` → 方向 × 输出 → `JM_SetCurrent(m, 1, A)` |
| `chassis_config.h` | 电调 ID；限流 3000（C620 单位）；转子 rpm 的 PID；`CHASSIS_WHEEL_MAX_RPM` | JM 节点号；限流（A）；A/(rad/s) 的 PID 和积分限幅（原来写死在 motor_control 里的 1000）；轮子 rad/s 上限 |

## 改成 JM 的步骤

第 0 步是硬件，不写代码；代码分 4 步，每步单独上板验收。第 1~3 步都架空做。第 1~3 步的代码 12-13 一次写完了（见「当前状态」），下面每步的「改」留着当说明，验收还是一步一步做。

### 第 0 步：四台 JM 能一起挂到 F405 的 CAN1 上（不写代码）

- 节点号：四台现在各是多少没记，一样的话挂到一起会打架。逐台接 C 板用 JM_test 查：`scan` 找节点号；`info`（GET_DEVICE_INFO）有应答就是原生镜像，还能看固件版本、有没有第二编码器。再用 yfoc-host（PCAN）或板上按键改成互不相同的；JM_test 的 `set id` 只是换成和哪个节点说话，不改电机。位置（2026-12-20 改为与 3508 版一致）：4 前左、1 前右、2 后右、3 后左（俯视从左上到左下顺时针 4、1、2、3），`chassis_config.h` 已经按这个填（别用 16，见 jm.h）。每台贴上位置标签。
- 固件：四台都得是原生镜像（c620 / rs05 兼容镜像的硬件过滤器只收兼容协议的帧）。双编码器固件上电后多圈没建立时 `JM_IsOnline` 是 0，不出力时会自己补上；底盘用不到绝对位置，单、双编码器都行。
- 终端电阻：JM 板原理图里 R20（120 Ω）直接跨在 CANH、CANL 上、没有开关，BOM 里是焊上的（断电量一台约 120 Ω 就是焊了）。都焊着的话 4 块加 F405 的 R10 并联约 24 Ω。只留总线两头的（F405 的 R10 + 线最远那台 JM），其余拆掉；接好后断电量 CANH–CANL 约 60 Ω。
- 线序：F405 第二版 CAN1 的 2-pin 是 1 CANH、2 CANL，和第一版、C 板相反（`../Chassis_3508/notes.md`「2026-11-17 第二版板子」）；JM_test 用的线是按 C 板接的，接 F405 前先核对车上是哪一版。 2026-12-14：第二版的线序已经改对。
- 方向：JM_test 测过，四台一样：正电流、正速度、角度变大同号，从输出轴那面看逆时针为正。装到车上以后每个轮子的方向宏在第 1 步手转时定。
- 安全：原生固件没有指令超时，F405 停住（断点、暂停、烧录、复位、死机）或 CAN 断了，电机一直保持最后那条电流。第 1~3 步架空做，停 F405 之前先让底盘 RELAX；落地（第 4 步）之前要给 JM 固件加指令超时（多久没有实时指令就关桥）。

### 第 1 步：只换通信，不出力（RELAX 下读反馈）

- 改：CMake 换源文件；`robot.c` 换成 JM 的 manager（定义、Init、Start、SendAll、接收回调五处）；`Infantry_Chassis.h` 的参数类型；`Chassis_MotorInit` 换成 `JM_Register`；`Chassis_ModeUpdate` 的在线判断换成 `JM_IsOnline`；`chassis_config.h` 的电调 ID 换成节点号。速度环第 3 步再写，这一步电机一律不出力：`JM_Register` 会清空电机结构体，`enable` 本来就是 0，`MotorControl_*` 的调用先删掉（或者显式 `JM_SetCurrent(m, 0, 0)`）。
- 为什么先这样：改动最少就能编过、上板；模式、斜坡、运动学照常跑，只是不出力，接错了也不会转。
- 验收（四台接 F405 CAN1，车架空；不接云台板也行，没有 0x110 就是 RELAX）：
  - 四个都在线，也就是 `JM_IsOnline` 的三个条件：`feedback_tick` 每 2 ms 左右跳一次（问状态那一轮隔 4 ms）；`fault` 是 0；`warning` 的 bit4 是 0（还没收到过 `0x380` 时按置位算：注册后第一帧就问状态，几 ms 就清；双编码器上电补定圈的话要等下一次问状态，约 100 ms）。
  - 手转每个轮子，`velocity_rad_s`、`position_rad` 跟着变；对一遍下标 ↔ 节点号 ↔ 轮子位置（下标 0~3 是前左、前右、后右、后左）。
  - 方向：手转轮子往“推车体俯视逆时针转”的方向滚，`velocity_rad_s` 是正就填 1、负就填 −1（和 `chassis_config.h` 里方向那段说明一样）。
  - CAN1 没有错误：ESR 的 TEC、REC、LEC 都是 0。
  - 拔掉一台的 CAN，它的 `feedback_tick` 停住，100 ms 后算离线（RELAX 下只看，不锁）。这一步电机没出力，拔 CAN 没事。

### 第 2 步：运动学换成轮子 rad/s（只算目标，不出力）

- 改：`CHASSIS_MPS_TO_RPM` 换成 1 / 轮子半径（rad/s 每 m/s），不乘减速比；`CHASSIS_WHEEL_MAX_RPM` 换成轮子 rad/s 上限（JM_test 直接给 Iq 空载实测能到约 20 rad/s；速度环要余量，先给 15）；`Chassis_WheelRpm` 算出 rad/s（名字要不要改自己定）。四个目标用 `PID_SetTarget` 存进各自的 PID（目标只存这一份），不转 int16。`PID_Init` 可以这一步就做，`PID_Calculate` 和出力留到第 3 步。
- 验收（电机不出力，调试器看 4 个 PID 的 `target`；指令要是运动模式，见「容易错的」第 5 条）。代码已经带速度环，这一步临时把 `CHASSIS_CURRENT_LIMIT_A` 写 0：PID 输出钳到 0，电机收到 0 A（桥是开着的），看完改回：
  - 不跟随、沿枪口 1 m/s（云台相对角 0）：−9.30 / +9.30 / +9.30 / −9.30 rad/s（前左、前右、后右、后左，= ±cos45° / 0.076）。3508 版同一指令是 ∓1706 转子 rpm，÷ 183.4（1 rad/s 轮速 = 183.4 转子 rpm）正好对上。
  - 小陀螺 36°/s：四个都是 +1.65 rad/s（0.20 × 0.628 / 0.076）。
  - 平移加小陀螺超过上限时四个等比例缩小，最大的那个正好是上限。
- 这一步很小，也可以并进第 3 步；分开是为了先把数对了再通电。

### 第 3 步：速度环、方向、限流，架空出力

- 改：`Chassis_Update` 第 5 步：运动模式下每个轮子 `逻辑速度 = 方向 × velocity_rad_s` → `PID_Calculate(…, CHASSIS_DT_S)` → `JM_SetCurrent(m, 1, 方向 × 输出)`；RELAX（包括掉线锁住）时 `JM_SetCurrent(m, 0, 0)`；进运动模式时 `PID_Reset`。轮子结构体见「当前状态」。`chassis_config.h` 加限流（A）、Kp、Ki、积分限幅。
- 初值：照“同样的轮速误差给出同样的轮上力矩”从 3508 版换算（1 rad/s 轮速 = 183.4 转子 rpm；C620 的 16384 = 20 A；M3508 输出轴 0.3 N·m/A，RS02 输出轴约 0.86 N·m/A）：
  - Kp、Ki 乘 0.0778：Kp 5 → 0.39 A/(rad/s)，Ki 20 → 1.56。
  - 输出单位的量乘 0.000424：积分限幅 1000 → 0.42 A（PID.c 的积分限幅限的是 I 项的输出），限流 3000 → 1.27 A（约 1.1 N·m/轮）。
  - 第一次架空先把限流放到 1 A 以内（现在填的就是 1 A）。
- 注意：
  - 方向要同时乘在反馈和输出上（像 motor_control 的 `motor_direction` 那样）。两边都乘，方向宏填错只是这个轮子反着转；只乘一边就成了正反馈，会一直加速到限流。
  - 每个电机 2 ms 才收到一条电流，反馈也是 2 ms 一帧（问状态那一轮 4 ms），所以 `Chassis_Update` 每 2 ms 算一次。Kd 保持 0。上面的 Kp、Ki 初值不用跟着 dt 改（PID.c 的积分乘了 dt，Ki 按秒算）。
  - 速度分辨率 0.1 rad/s（轮缘约 7.6 mm/s），够底盘用。
  - 静摩擦：JM_test 空载 0.1 A 不转、0.3 A 起转，落地更大，起步靠积分。
- 验收（架空，限流 ≤ 1 A）：
  - 小陀螺 36°/s：四个轮子都往“推车体逆时针”那边转，`方向 × velocity_rad_s` 稳在 1.65 附近、不振。
  - 不跟随前进、左移：每个轮子的转向和 3508 版一样（前进时前左、后左的目标为负）。
  - RELAX：驱动发一次 DISABLE，轮子没力、能手转。
  - 运动中把一台断电（电源和 CAN 一起串在 XT30(2+2) 上的话，拔那一节就行，后面串着的也一起断）：100 ms 内其余几台无力并锁住，给一次 RELAX 才解除。别只断 CAN：原生固件没有超时，只断了 CAN 的那台会一直保持最后那条电流，架空时一直加速。
  - 调速度环想看波形的话，可以经 USB 虚拟串口用 VOFA 发 4 个轮子的目标和实际（调试工具，另外接；现在 USB 只发陀螺仪 Z 轴）。

### 第 4 步：落地联调、调参（前提：JM 固件已经加了指令超时）

- 先补测只拔一台的 CAN：那台过了固件的超时关桥，其余几台照第 3 步无力并锁住。
- 和云台板一起跑不跟随、跟随、小陀螺；调 PID、限流、`CHASSIS_ACCEL_MPS2`、`CHASSIS_WZ_ACCEL_DPS2`。
- 量轮子半径和旋转半径：3508 版落地时实际 25.9°/s、指令 36°/s，R 或轮子半径不准（`Chassis/Chassis_test/notes.md`「标定记录」）。
- 最高速：24 V 下约 20 rad/s，轮缘约 1.5 m/s，45° 全向轮直走约 2.1 m/s（3508 版按 8000 转子 rpm 设计，轮缘 3.3 m/s），够不够和队里定。
- 上坡、急加速时看电流是不是一直顶在限流或积分限幅上。

### 以后（这次不写）

- 功率控制：在速度环输出和 `JM_SetCurrent` 之间按比例缩 4 个电流（`Chassis/Chassis_test/notes.md`「版本规划」）。直接给电流正好能做；不用 JM 的速度模式（电机自己跑速度环），主要就是因为那样电流在电机里、F405 管不着。
  - 做法（2026-12-26 定）：4 个速度环都算完，用功率模型估总功率，超了就 4 个电流乘同一个系数 s，合力方向不变。
  - 现状（2026-12-26）：代码写好了（`Infantry_Chassis.c`、`chassis_config.h`），没上板。上限 1000 W 等于不限，电脑上 2500 拍电流和加之前逐点相同，不用专门为它重烧；随机 20 万组里没超的都不缩、超了的缩完正好等于上限；ARM Debug 0 警告（FLASH 61076 B / RAM 10664 B）。设真实上限之前先拟合四个系数。
  - 系数 s：解 `a·s² + b·s + c = 0`，a = K2·ΣI²，b = KT·ΣIω，c = K1·Σ|ω| + P0 − 上限；a + b + c ≤ 0 返回 1，c ≥ 0 返回 0，否则 s = (−b + √(b² − 4ac)) / 2a。第一版踩过两个坑：
    - 机械功率取了 `fabsf`，刹车被当成耗电缩掉（仿真，整车按 15 kg 假设：上限 40 W，从 1.5 m/s 刹停 0.31 → 0.42 m）。转速用的又是 `motor.velocity_rad_s`（电机自己的方向），4 个轮子方向都是 −1，只去掉 `fabsf` 符号正好反，驱动时完全不限；要一起换成 `speed_pid.actual`。
    - 系数直接用 `上限 / 总功率`：发热按 s² 变，K1、P0 不随 s 变。K1 = P0 = 0 时缩多了（4 A、12.4 rad/s、上限 80 W 只用到 73.5 W），按 K1 0.1、P0 6 试又会超（上限 40 W 时 44.7 W）。
  - 模型：`P = P0 + Σ(KT·I·ω + K2·I² + K1·|ω|)`，P 是底盘总输入功率（W），I 是 Iq（A），ω 是输出轴 rad/s。克服摩擦的电流已经在 I 里，不另加摩擦项。
  - 接口：`Infantry_Chassis.c` 里一个静态函数 `static float Chassis_PowerScale(float power_max_w)`，返回 0~1；电流、转速直接读各轮 `speed_pid.out`、`speed_pid.actual`（都是逻辑方向），不另存。`Chassis_Update` 第 5 步的循环拆成两个：先 4 个 `PID_Calculate`，求一次 s，再 4 个 `JM_SetCurrent`（方向 × s × out）；`speed_pid.out` 不改，RELAX 照旧。
  - 宏（`chassis_config.h`）：`CHASSIS_POWER_KT` 0.86、`CHASSIS_POWER_K2` 0.42（1.5 × 相电阻 0.28 Ω）、`CHASSIS_POWER_K1` 0、`CHASSIS_POWER_P0_W` 0、`CHASSIS_POWER_MAX_W` 1000（等于不限）。前两个是按手册和相电阻估的，四个系数都待拟合；换电机要重测。
  - 对照数（宏按上面的值，4 个轮子一样）：4 A、12.4 rad/s、上限 80 W → 原来 197.5 W，s 0.439；−4 A、12.4 rad/s（刹车）→ −143.7 W，s 1；4 A、0 rad/s、上限 20 W → 26.9 W，s 0.863；上限 0 → s 0。在电脑上拿现在的 `Infantry_Chassis.c` 试过：上限 1000 时 1500 拍电流和原代码逐点相同。
  - 拟合的数据怎么录（2026-12-26 定的方案，代码都没写）：四个轮子的 Iq 指令（`0x4C0+ID`）和转速（`0x300+ID`）本来就在底盘 CAN1 上，INA228 功率计（`Device_Test/Power`）挂上去旁听，和自己测的功率按同一个窗口取平均，发一帧 `0x0F0` → F405 原样从 CAN2 转发 → 滑环 → 云台那路 CAN → 树莓派用 PCAN 只听、存文件。不拖线，小陀螺也能录。滑环里只有板间那路 CAN，功率计又只有一路 CAN，所以要 F405 转一手。
    - `0x0F0`：标准帧，高字节在前。字节 0~1 功率 int16、0.1 W（往回送电为负；INA228 的功率寄存器没有符号，方向看电流），2~3 ΣI·ω int16、0.05 A·rad/s，4~5 ΣI² uint16、0.05 A²，6~7 Σ|ω| uint16、0.01 rad/s。四个轮子没都在出力（RELAX）时只发前 2 字节，拟合只用 8 字节的帧。
    - 选这个 ID：JM 除了 `0x080`，ID 都从 `0x100` 起，不会撞，电机的过滤器也不收它（1.6、1.8 两版源码都看过）；比电机的帧优先，功率计 `.ioc` 里自动重发是关的也不会输掉仲裁，不用改。
    - 窗口：INA228 改成每次转换 540 µs、平均 16 次（`ADC_CONFIG` `0xB6D9` → `0xB922`），电压电流各一遍共 17.28 ms，转完就发，约 58 帧/s，每路 CAN 多占不到 1%。按转换完成标志（`DIAG_ALRT` bit1）分窗，写之前先查手册它读了清不清零。仿真（假设参数、2 W 噪声、30 s 直线加减速）：功率和电流错开 1 ms 以内，K2 误差 2% 以内；错开 4 ms 偏小约 9%，拟合时把延时也扫一遍。
    - 要改的：功率计换旁听固件；F405 `robot.c` 在 CAN1 加一组过滤器（组 4）、接收回调里转发一次；C 板不改（它的 CAN1 只收 `0x300`~`0x3FF`）。
    - 功率计只串四个轮子那一路，F405 和云台从它前面取电，不然云台电机的功率会混进来。以后接裁判系统，底盘口上还接了别的，就把它的静态功耗加进 P0。
    - 功率计和 PCAN 都不加终端。功率计板上有没有 120 Ω 没查，接好断电量底盘那路 CANH–CANL 还应该约 60 Ω。树莓派上有没有 PCAN 的驱动也没查，用之前 `modinfo peak_usb` 看一下。
    - 功率计现在的固件控 M3508，每 1 ms 发 `0x200`，底盘、云台两路都别接：第 1 字节是 `0x02`、第 3~8 字节全 0 时就是 JM 的广播关桥，它的电流指令落在 512~767 时正好满足。
    - 录两趟：① 不跟随，停 5 s，再直线来回急加减速 25 s（0.6、1.0、1.5 m/s 换着来），拿来拟合；② 小陀螺加平移 30 s，看预测和实测差多少。系数填进去后上限先设 40 W，急加速看实测超不超。
  - 拟合：电脑上线性最小二乘（`numpy.linalg.lstsq`）。数据里一定要有加减速：按假设参数加 3 W 噪声算，K2 真值 0.42，只有匀速时拟合出 0.30 ± 1.77，有加减速时 0.420 ± 0.004。`0x300` 帧里的力矩是指令值，不能当实测用。
  - 功率计板上车前先换输入电容：网表上是 25 V，JM 实测母线 24.8 V，减速回灌还会抬高；带负载的精度也还没校过。
  - 接裁判系统以后只改传进去的数：`power_max_w = 功率上限 + K × (缓冲能量 − 30 J)`，K 从 2 W/J 试（仿真：上限 80 W、模型少算 15% 时缓冲稳在约 25 J；不加这一项会用光，K = 8 会振到接近 0）。2026 版协议 V1.2.0：`0x0201` 偏移 10 是功率上限（uint16，W），`0x0202` 偏移 8 是缓冲能量（uint16，J），都是 10 Hz，不发实测功率；2027 版的字段和数值没查到，以正式手册为准。
- 变速小陀螺（等换了快电机再做；下面是按代码和尺寸算的，没上车量）：
  - 现在边平移边转，四个轮子按 `CHASSIS_WHEEL_MAX_RAD_S` 一起缩：200 °/s 加平移 0.96 m/s（上位机默认 1600 mm/s × 60%）时实际自转 120~141 °/s、平移 0.58~0.68 m/s；加 1.6 m/s 时自转 90~110 °/s。纯自转最高约 242 °/s。
  - 起步参数：`ω = 360 + A·sin(2πt/T)` °/s，A 50~90、T 0.8~1.4 s，每个周期过零时随机换 A、T（固定周期的正弦能被对方拟合）；峰值建议 450 °/s，最多 540。`2πA/T` 不超过 `CHASSIS_WZ_ACCEL_DPS2`，不然被斜坡削成三角波；最低转速避开 130~150 °/s（`Gimbal_test_JM/notes.md` 里的 pitch 振动点）。改的地方只有 `Chassis_Update` 第 1 步给 `wz_target_dps` 那处。
  - 选电机：轮轴转速要够 `(0.27·ω + v) / 0.076`（ω 用 rad/s），450 °/s 加 1.5 m/s 要约 48 rad/s；M3508 级（按 44 rad/s 算）带 1.5 m/s 时峰值只有约 390 °/s。
  - 云台侧：模式 2 的底盘自转低通 10 ms，偏差约 `角加速度 × 0.01 / 15`，565 °/s² 时约 0.4°（推算）。换电机后把转速从低到高扫一遍，看有没有别的共振点。
- 主机仿真：CarSim 的底盘模型是 C620 / M3508；要在电脑上测 JM 版得换成 JM 的模型（桌面 `jm_test\tools\native_sim` 里有资料包原样的原生 `comm.c` 当电机，测驱动时 4 个节点都跑过）。
- 换成资料包那款官方本体（WK4310H 无框 + 8:1 行星，额定 3 N·m、峰值 6 N·m，2026-12-14 分析，没实测）：`.c` 都不用改，协议一样，驱动给的本来就是输出轴的 rad/s 和 A。只改 `chassis_config.h` 的数：
  - 每安培输出轴力矩约 1.84 N·m（固件常数 Kt 0.23 × 8），是 RS02（0.86）的 2.1 倍。Kp、Ki、积分限幅、限流这几个按 A 算的量，要和现在效果一样就大约除以 2.1；限流别超过峰值约 3.3 A（额定约 1.6 A）。
  - 轮速上限要降：README 没写转速，按固件常数推（电压上限 0.45 × 母线；同样的算法在 RS02 上推出 19 rad/s，和实测 20 对得上），24 V 空载输出轴约 8.8 rad/s（84 rpm），到 SVPWM 极限约 11 rad/s。轮缘约 0.67 m/s、全向轮直走约 0.95 m/s，不到 RS02 的一半；`CHASSIS_WHEEL_MAX_RAD_S` 要填到实测能到的以下，不然缩放以后的目标轮子也跟不上。
  - 方向宏、节点号重新定。
  - 固件：资料包镜像本来就是按它编的（减速比 8、Kt 0.23、游标 30/31），`board_config.h` 不用改；指令超时照样要自己加。每台的编码器校准、R/L、电流环、标零在 yfoc-host 里做。
  - 根目录 notes 原来的打算是这款给云台、RS02 留给底盘。

## 另一条路：c620 兼容镜像（这次不走）

根目录 notes 12-10 评估时，底盘打算烧 c620 兼容镜像（桌面 `jm_test\fw_c620_single.bin`，12-12 编好，没烧过）：JM 装成 C620，Chassis_3508 的代码基本不动，只改三个数——`CHASSIS_MPS_TO_RPM` 的减速比 19.2 → 7.75、`CHASSIS_WHEEL_MAX_RPM` 约 1500、`CHASSIS_CURRENT_LIMIT` ≤ 819（镜像限流 1 A）。兼容镜像下节点号就是电调 ID，节点号按现在这套排的话，还要把 `CHASSIS_FL_ESC_ID`、`CHASSIS_BR_ESC_ID` 改成 2、4。

- 比原生好的：兼容层自带 100 ms 指令超时，JM 侧 CAN 丢帧也关桥；反馈的转子 rpm 一格合轮子 0.0135 rad/s（原生 0.1）；每个电机每 1 ms 一帧反馈。
- 比原生差的：镜像限流 1 A（约 0.86 N·m/轮，3508 版现在约 1.1），要大得改 `config.h` 重编；C620 的反馈帧没有故障位，F405 看不到电机故障；兼容镜像下 yfoc-host 连不上、板上按键也不跑，节点号、校准都要先在原生下做；四台都要烧，还没上过板。
- 这个工程按原生写：电机层（速度环、方向、限流）放在底盘模块里自己写，框架函数不变、只改内部；代价是 JM 固件要加指令超时（第 0 步「安全」）。要换回 c620 镜像，就是 Chassis_3508 改那三个数，不用这个工程。

## 容易错的

1. 这一路 CAN 只能接 JM，不能和大疆电调混接：C620 的反馈 `0x201`~`0x204` 正好是 JM 节点 1~4 的管理帧 ID（Byte0 当命令，0x03 SET_ZERO、0x07 SET_NODE_ID、0x08 SAVE 会改电机），大疆的控制帧 `0x200` 是 JM 的广播 DISABLE。
2. 原生固件没有指令超时（第 0 步「安全」）。出力时只断 CAN 不断电，那台会一直出力。
3. 方向要同时乘在反馈和输出上，只乘一边是正反馈。
4. 目标速度别转 int16：3508 版 `MotorControl_SetTargetSpeed` 的参数是 int16 转子 rpm，换成 rad/s 再取整，一格就是 0.076 m/s。
5. 单独测底盘（不接云台板）时，指令本来就是 RELAX（没有 0x110），robot.c 里 yaw RS05 20 ms 没应答也会把模式改成 RELAX。临时用调试变量给运动模式的话，要覆盖在 yaw 那段判断之后，测完删掉。
6. `JM_IsOnline` 为 0 不一定是没反馈：有故障、多圈没建立也算离线，看 `fault`、`warning`。其中 1.8 固件的指令超时故障 `0x0080` 在 `enable == 0` 且已发 `DISABLE` 后会由驱动借 100 ms 问状态周期自动发 `CLEAR_FAULT`（`0x04`）清除；其余硬件故障仍闩锁，只能断电或外部清。
