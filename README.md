# RM_Infantry

RoboMaster 步兵机器人 STM32 固件开发工程。当前整车采用 C 板控制 YHorizon-JM 云台、F405 板控制四轮全向底盘。云台与 F405 底盘工程均已接入 BMI088 和 IMU 加热。云台 C 板的 USB 虚拟串口接树莓派，是上位机链路之一；底盘 F405 的 USB 输出波形。比赛发射机构卡弹时用位置环反转退弹，连续卡弹会锁定。另有一块 F103 功率计，挂在底盘 CAN 上旁听，用来拟合底盘功率模型（固件写好，还没上板）。

仓库只保留 YHorizon-JM 版的工程。非 JM 的云台、底盘、单电机工程和对应的电脑仿真不在最新版本里，下文提到它们的地方看历史提交 [`abef0c8`](https://github.com/jiaochenrui9-blip/RM_Infantry/tree/abef0c8)。

## 实测数据

云台和小陀螺是在整车上测的：云台 C 板跑 `Gimbal_test_JM`（YHorizon-JM 驱动板 + RS02 + 7.75:1 行星），底盘 F405 跑 `Chassis_JM`。角度偏差按板载 IMU 和编码器的读数算，没有用外部量具校过。云台原始录波在 [logs/rm_tuner](Gimbal/Gimbal_test_JM/logs/rm_tuner)，测法和分析见 [云台笔记](Gimbal/Gimbal_test_JM/notes.md)、[Pi_Bridge 笔记](Wireless/Pi_Bridge/notes.md)、[ESP-NOW 笔记](Wireless/ESP-NOW/notes.md)。

### 小陀螺

2026-12-25，云台上装着树莓派 5 和充电宝（yaw 转动惯量约 0.034 kg·m²，不装时约 0.021）。底盘按 720 °/s² 加速到 200 °/s 原地转，云台 yaw 的目标对地不动。底盘转速用云台 yaw 编码器量到 199.8~200.5 °/s。

yaw 速度环的反馈是电机转速加上低通过的底盘自转，低通的时间常数从 32 ms 改到 10 ms 前后：

| | 32 ms（4 次） | 10 ms，现在用的（3 次） |
|---|---|---|
| 速度环 Kp / Ki，角度环 Kp | 0.04 / 0.30，14 | 0.03 / 0.30，15 |
| 底盘起转时最大偏差 | 1.90~1.99° | 0.83~1.08° |
| 偏差超过 0.5° 的时间 | 332~360 ms | 152~236 ms |
| 底盘停转时最大偏差 | 0.81~1.09° | 0.29、0.41°（录到 2 次） |
| 匀速转时偏差 RMS | 0.11~0.12° | 0.08° |
| 匀速转时电流抖动 RMS（55~120 Hz） | 1.15~1.44 A | 0.15~0.17 A |

### 云台

| 项目 | 实测 | 日期 |
|---|---|---|
| yaw 走 50°、100° 方波 | 超调 0.02~0.18° | 12-25 |
| yaw 停住 | 误差 ±0.02° 以内，电流抖动 RMS 0.01~0.02 A（8~120 Hz） | 12-25 |
| 手推 yaw 3 次，反算力矩 0.8~1.5 N·m | 最多偏 0.33~1.58°，松手往回甩 0.19~0.46° | 12-25 |
| yaw 跟 ±50°、0.25 Hz 正弦 | 换向时最多偏 0.64° | 12-25 |
| pitch 走 ±2° 方波（还没装树莓派和充电宝） | 超调 0~0.06° | 12-23 |
| IMU yaw 静止漂移（没用磁力计） | 0.3 °/分 | 12-24 |
| 小陀螺 33 s，IMU pitch 减编码器 pitch | 转之前 +0.41°，转的时候 +0.21°，停下后 +0.01° | 12-24 |

### 上位机到 C 板的链路

C 板 100 ms 收不到控制帧就让整车无力，所以看往返的最大值比看中位数有用。

| 链路 | 心跳 发 / 回 | 往返 中位 / 最大 | 波形 |
|---|---|---|---|
| 树莓派 ⇄ C 板，只量 USB 这一段 | 596 / 596 | 最大 4 ms | 60 s 收 2998 帧，没丢、没坏 |
| 电脑 ⇄ 树莓派自己开的 5 GHz 热点 ⇄ C 板 | 3000 / 3000 | 2.4 / 9.7 ms | 20 s 收 999 帧，没丢 |
| 电脑 ⇄ 小主机开的 2.4 GHz 热点 ⇄ 树莓派 ⇄ C 板 | 3000 / 2998 | 3.8 / 208 ms | 20 s 收 999 帧，没丢 |
| 电脑 ⇄ 两块 ESP32（ESP-NOW，RSSI 中位 −69 dBm）⇄ C 板 | 没单独数 | 15.0 / 698 ms | 180 s 平均丢 2.1% |

前三条是 12-25 测的，波形每秒 50 帧。ESP-NOW 那条是 12-23 测的，当时波形每秒 100 帧，后来减到 50 帧。

## 目录

- `Shared/BSP/`：CAN 等硬件抽象与通信封装。
- `Shared/Devices/`：DJI 电机、BMI088 和 IST8310 驱动。
- `Shared/Algorithm/`：PID、数学工具与姿态解算。
- `Gimbal/`：云台固件。
  - `Gimbal_test_JM/`：整车使用的 C 板云台固件（YHorizon-JM 电机）。
  - `Gimbal_F405_JM/`：F405 板跑云台（从 `Gimbal_test_JM` 复制，只换板子这一层），还没上板。
- `Chassis/`：底盘固件。
  - `Chassis_JM/`：F405 底盘，四个轮子换成 YHorizon-JM 驱动板（原生协议）。
  - `JM_C_ELRS/`：C 板经 ELRS 接收机遥控四台 YHorizon-JM 的全向轮底盘，还没上板。
- `Device_Test/`：单个器件的上板测试。
  - `JM_test/`、`JM_test_F405/`：C 板 / F405 板上只接一台 YHorizon-JM，经 OpenOCD 读写。
  - `Power/`：STM32F103 + INA228 功率计，挂在底盘 CAN1 上旁听，发母线功率和四个轮子的电流、转速量，接线和帧格式见 [Power 说明](Device_Test/Power/README.md)。
- `Wireless/`：车与电脑之间的无线桥。
  - `ESP-NOW/`：一对经典 ESP32 的无线串口固件（ESP-IDF 6.0.1，一个工程两种角色：桥端插电脑、车端接云台 C 板），说明见 [ESP-NOW 笔记](Wireless/ESP-NOW/notes.md)。
  - `Pi_Bridge/`：树莓派 5 当无线桥（UDP ⇄ USB 虚拟串口 ⇄ C 板），说明见 [Pi_Bridge 笔记](Wireless/Pi_Bridge/notes.md)。
- `PC/`：上位机。
  - `Upper_Computer/`：控制上位机 RM-Link（Electron），帧格式见 [PROTOCOL.md](PC/Upper_Computer/docs/PROTOCOL.md)。
  - `Tuner_Computer/`：调参上位机 RM-Tuner（Python 本地服务 + 网页），用法见 [RM-Tuner 说明](PC/Tuner_Computer/README.md)。
- `docs/`：整车电源树、通讯图；`docs/硬件资料/` 是开发板、电机、传感器等参考资料。
- `notes.md`：项目约定和开发记录。

## 整车接线

下面有几条是 RS05 云台 + M3508 底盘那套的，还没按 JM 版改写。

- 云台 C 板 CAN1 接两个 RS05，并通过板间 CAN 接底盘 F405 的 CAN2。云台 C 板 CAN2 接比赛发射机构的两台 M3508（ID 1、2）和一台 M2006（ID 3）。
- 云台发往底盘的 `0x110` 指令为 100 Hz（约每 10 ms 一帧），底盘控制仍以 1 kHz 运行；超过 50 ms 未收到新帧时进入无力模式。
- 底盘用的云台相对角不取 `0x110` 里的值：yaw RS05 和 F405 的 CAN2 在同一路上，F405 直接接收 yaw 每 1 ms 一帧的应答自行计算，20 ms 收不到即进入无力模式。yaw 的 ID、方向、中值只在 `Gimbal_test_RS05` 的 `gimbal_config.h` 里保存一份，修改后两块板都要重新编译、烧录。
- 云台 C 板的 4-pin 串口（外壳丝印 UART2，即 USART1：PA9 TX、PB7 RX）以 921600 8N1 接车端 ESP32（GPIO16 RX、GPIO17 TX），经 ESP-NOW 与插在电脑上的桥端 ESP32 按帧透传上位机的帧。另一条路是用能传数据的 micro USB 线把 C 板接到树莓派 5，树莓派上跑 `pi_bridge`，电脑经 Wi-Fi 连它；两条路 C 板同时收，不要同时从两边控车。C 板 100 ms 收不到控制帧即整车无力。
- RS05 云台使用板载 BMI088 的 INT3 → PC5 数据就绪信号启动 DMA 采样，TIM2 以 1 MHz 计时；每个新样本触发一次控制，超过 1.5 ms 没有新样本时按系统 tick 兜底运行。
- 底盘 F405 的 CAN1 接四台 C620 + M3508。底盘插座和调试口脚位见 [F405 底盘说明](https://github.com/jiaochenrui9-blip/RM_Infantry/blob/abef0c8/Chassis/Chassis_3508/README.md)，整车供电见 [电源树](docs/整车电源树.svg)。
- F405 第二版网表中 CAN1 的 2-pin 插座为 1 CANH、2 CANL，与第一版相反，这个问题已经改对；第二版的 IMU 加热电路已实测正常。差异见 [第二版板子笔记](https://github.com/jiaochenrui9-blip/RM_Infantry/blob/abef0c8/Chassis/Chassis_3508/notes.md#2026-11-17-第二版板子网表-405板子的网表_v2enet)。

## 编译与烧录

需要 ARM GNU Toolchain、CMake 和 Ninja。保持仓库目录结构，各工程从 `Shared/` 引用公共代码。以云台为例：

```powershell
cd Gimbal/Gimbal_test_JM
cmake --preset Debug
cmake --build --preset Debug --clean-first
```

输出为 `build/Debug/Gimbal_test_JM.elf`。底盘在 `Chassis/Chassis_JM` 下用同一套命令构建，输出 `build/Debug/Chassis_JM.elf`。将 DAPLink 接到对应板子的 SWD 口，再在 CLion 的 OpenOCD 下载配置中选中对应 ELF，运行下载。

Power 工程也使用 Debug 预设，输出 `Device_Test/Power/build/Debug/Power.elf`，下载配置选择 STM32F1 目标。功率计不控制电机；上车前要改的硬件和下载命令见 [Power 说明](Device_Test/Power/README.md)。

## 当前验证进度

- RS05 云台、F405 底盘、GM6020 云台和 C 板底盘测试工程的 ARM Debug 全量编译通过。复跑了 22 个发射机构主机模型场景，复核了位置反转、掉速退出和连续卡弹锁定。
- 发射机构新增 [`shoot_watch.py`](https://github.com/jiaochenrui9-blip/RM_Infantry/blob/abef0c8/Gimbal/Gimbal_test_RS05/tools/shoot_watch.py) 调试脚本，使用说明见 [RS05 云台笔记](https://github.com/jiaochenrui9-blip/RM_Infantry/blob/abef0c8/Gimbal/Gimbal_test_RS05/notes.md)。本版未烧录，发射机构和调试脚本均未在真板上验证。
- RS05 云台 CAN2 的自动重发与离线恢复已通过 CubeMX 生成，当前 `can.c` 两项均为 `ENABLE`。以后修改 `.ioc` 后仍须重新生成并编译。
- 2026-11-19 提交前，六个 ARM 工程均全量编译通过且无编译警告，CarSim、HostTest、HostTest_RS05、Power 九组主机测试通过，九个 Python 脚本语法检查通过。本轮未烧录、未上板验证；Power 笔记中的实板功率计结果仅对应此前版本。
- 2026-11-21 提交前，五个受共用 BMI088 / DJI 驱动改动影响的 ARM 工程全量编译通过，CarSim、HostTest、Power 九组主机测试及 DRDY 时序模拟通过，改动的 Python 脚本语法检查通过，CPU 分析脚本用合成样本复跑正常。RS05 云台已记录部分实板验收，USB 连续运行及带电机验收仍待完成，详见该工程 notes.md；本次提交操作未烧录或操作硬件。
- 同日板间指令降至 100 Hz 后，两版云台、F405 底盘及 C 板底盘测试工程全量编译通过，CarSim、HostTest、HostTest_RS05 通过；降频版本尚未烧录、上板验证。
- 2026-11-22：RS05 云台新增梯形目标斜坡及加速度前馈，yaw 惯量初值为 0.02 kg·m²，pitch 为 0。ARM Debug 全量编译和两版云台主机测试通过，调试脚本与新 ELF 的轴结构体布局已核对；本版未烧录、未上车，更新后的脚本须配套新固件使用。通讯图已同步板间 100 Hz 标注。
- 2026-11-29：ESP-NOW 两块 ESP32 已烧录，RM-Link ⇄ 桥端 ⇄ 车端 ⇄ C 板两个方向只读核对通过；带电机的使能控制尚未测试。两个上位机的 exe 属于构建输出，不纳入版本管理，按各自 README 打包。
- 2026-12-04：F405 底盘改为在 CAN2 上直接接收 yaw RS05 的应答计算云台相对角。F405 底盘、两版云台及 C 板底盘测试工程全量编译无警告，两版云台和 C 板底盘测试工程的 `.bin` 与改动前逐字节相同；接收、换算和超时逻辑已用临时主机测试程序验证（未入库）。本版未烧录、未上板，F405 须重新烧录，云台 C 板无须重烧。

- 2026-12-04：修正公共 CAN 过滤器注释中的标准 ID 移位说明，固件逻辑未变。六个 ARM Debug 工程全量编译通过，均为 0 警告。RS05 云台的 `.clangd` 从 `build/Debug/compile_commands.json` 读取编译选项，`App/robot.c` 的 clangd 检查为 0 错误。未烧录、未上板。
- 2026-12-13：F405 底盘工程从 `F405_Project/` 挪到 `F405_Project/Chassis_test/Chassis_3508`（`.ioc`、CMake 工程名跟着改），并复制出 `Chassis_JM`。两个工程 ARM Debug 全量编译 0 警告，`.bin` 都和挪动前逐字节相同，CubeMX 按新 `.ioc` 重新生成的代码也没变；车上的固件不用重烧。
- 2026-12-14：新增 `Test_Module/Gimbal/Gimbal_test_JM`，从 `Gimbal_test_RS05` 复制，云台电机换成 YHorizon-JM（原生协议），按电流算的参数按力矩常数换算。ARM Debug 全量编译 0 警告；未上板。上板前 JM 固件须加指令超时，整车使用前 F405 须改为接收 JM 的 yaw 反馈。
- 2026-12-14：新增 `Gimbal/Gimbal_F405_JM`，从 `Gimbal_test_JM` 复制，换成 F405 板：`.ioc` 以 `Chassis_3508.ioc` 为底，加上 USART1、TIM2 和 PC4 的陀螺仪 DRDY 中断；应用代码只把 IMU 加热改到 TIM3_CH3。ARM Debug 全量编译 0 警告；未上板。
- 2026-12-14：仓库目录按用途重新整理：云台固件放 `Gimbal/`，底盘固件放 `Chassis/`，单器件测试放 `Device_Test/`，主机仿真放 `Sim/`，无线桥放 `Wireless/`，上位机放 `PC/`，硬件资料并入 `docs/`；F405 版云台改名 `Gimbal_F405_JM`。固件只改了注释中的路径，构建脚本、主机测试脚本和 RM-Tuner 中的路径相应更新。11 个 ARM 工程整理前后全量编译均为 0 警告，`.bin` 逐字节相同，无须重烧；主机测试全部通过。新旧路径对照见 [notes.md](notes.md) 的「2026-12-14 仓库目录重新分类」一节。
- 2026-12-25：`Gimbal_test_JM`、`Chassis_JM` 已在整车上跑通云台闭环和小陀螺，C 板 USB 直连树莓派 5 的上位机链路也通了，数据见上面「实测数据」。提交前 `Gimbal_test_JM`、`Gimbal_F405_JM`、`Chassis_JM`、`JM_C_ELRS` ARM Debug 全量编译均为 0 警告，RM-Tuner、RM-Link 的测试全部通过。`Gimbal_F405_JM`、`JM_C_ELRS` 仍未上板。

构建输出、IDE 本地状态和历史备份不纳入版本管理；第三方驱动及硬件资料的权利属于各自权利人。
