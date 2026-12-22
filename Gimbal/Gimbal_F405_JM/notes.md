# Gimbal_F405_JM 笔记（F405 板跑云台，电机 YHorizon-JM）

> `Gimbal/Gimbal_test_JM`（C 板版）的 F405 版：只换了板子这一层，控制代码、Shared、参数照 C 板版（2026-12-21 C 板版在车上调好的那些还没跟过来，见「当前状态」）。电机层（JM 原生协议、参数换算、方向、中值）和上板前要做的事看 `Gimbal_test_JM/notes.md`，模式、控制、IMU、发射的进度看 `Gimbal_test_RS05/notes.md`，这里只记和 C 板不一样的地方。
> 板子是队友打的 F405 板第二版（带 IMU 加热），引脚表见 `../../Chassis/Chassis_3508/notes.md`「这块板的硬件」「2026-11-17 第二版板子」。跨模块约定见 `RM_Infantry/notes.md`。
> 最后更新：2026-12-21 只改本文件：C 板版 Gimbal_test_JM 在车上调好了（模式 2 yaw 用 IMU、pitch 用编码器，pitch 加了摩擦前馈，参数全部重调），这里的 `gimbal.c`、`gimbal.h`、`gimbal_config.h`、`robot_cmd.c` 还没跟过来，见「当前状态」。2026-12-20 最后 查清烧完停在 `halted` 的原因并修好：擦写完 Flash 立刻软复位时 `SYSCFG_MEMRMP` 会锁成 `0x3`（从 SRAM 启动，把 0x20000000 烧录算法当向量表导致 Double Fault Lockup），在 `D:\OpenOCD_Config\DAPLink\stm32f4.cfg` 的 `reset-start` 加 `sleep 100; adapter speed 1000` 后，按 CLion 完整烧录命令连测 4 次均直接正常运行（已烧入 14:32 含新中值与 pitch 限位的 ELF）。同日稍早 标了中值（yaw −0.3801、pitch −0.3398 rad）和 pitch 软限位（−10.8 / +5.8，机械 −13.88 / +8.81），安装矩阵核过是单位阵（只改注释），ARM 0 警告，见「标定记录」。2026-12-20 后来 `.ioc` 里 SPI1_TX 的 DMA 中断（DMA2_Stream3）抢占优先级 5 → 4，比 RX（Stream0，5）高，CubeMX 命令行重新生成只变了 `dma.c` 一行；BMI088.c / .h / README 的注释写明这条要求。ARM Debug 0 警告（FLASH 75956 B、RAM 12160 B），.bin 和 10:34 那版只差 `MX_DMA_Init` 里这一个字节。14:14 CLion 编译烧录后复读：接着两台 JM 跑到上电 72 s 采样一直没停，40.00 ℃，38 s 前标定完、valid 1，IMU 好了；烧完核是停着的，OpenOCD `reset run` 后才跑。2026-12-20 整车装好、烧 10:34 编的 ELF 后经 OpenOCD 读：两台 JM 在线、无故障、多圈已建立，CAN1 无错误；IMU 上电约 158 ms（56 个样本）后采样就停了，SPI 句柄卡在 BUSY_TX_RX，和 C 板 RS05 那次是同一个现场（加速度计段读完在回调里起陀螺仪段时 TX DMA 句柄还没收尾），改法待定，见「上板记录」。2026-12-20 方向改成 yaw -1、pitch 1（手转实测：pitch 逆时针抬头、yaw 逆时针云台顺时针；`gimbal_config.h`，C 板版 Gimbal_test_JM 一起改），ARM Debug 0 警告，需重新烧录并在 RELAX 下用 `gimbal_watch.py` 核读数。2026-12-19 节点号改成 yaw 2、pitch 1（`gimbal_config.h`，C 板版 Gimbal_test_JM 一起改），ARM 0 警告，板子要重新烧；新增只读的读数脚本 `tools/gimbal_watch.py`（IMU、两个 JM、云台模式、CAN1），假 OpenOCD 上跑过，还没上板，见「读数脚本」。2026-12-17 第一次上板，只看了 IMU（BMI088 驱动精简后的版本，Ki 0.015）：初始化、1 kHz 采样、隔 100 个样本读温度、40 ℃ 恒温、标定都对，见「上板记录」。2026-12-14 后来 目录整理：从 `F405_Project/Gimbal_test/Gimbal_JM` 挪到 `Gimbal/Gimbal_F405_JM`，改名 Gimbal_F405_JM（`.ioc` 文件名和里面的工程名、CMake 工程名跟着改，ELF 是 `build/Debug/Gimbal_F405_JM.elf`），`SHARED_DIR` 改成 `../../Shared`；代码没改，`.bin` 和改名前逐字节相同。2026-12-14 建：从 Gimbal_test_JM 复制，换成 F405 板；ARM 0 警告，没上板。

## 当前状态

- 2026-12-21：C 板版在车上调好了，这里还没同步。`gimbal.c`、`gimbal.h` 是 12-14 从 C 板版复制的那版（Kt 1.84、模式 2 下 pitch 用 IMU、没有 pitch 摩擦前馈）；`gimbal_config.h` 的增益、前馈、限幅还是按 WK4310H 换算的数；`robot_cmd.c` 回的 `gimbal_pitch` 还是 IMU 角。云台板换成 F405 时照 `Gimbal_test_JM/notes.md`「当前状态」还没做的第 2 条跟过来。
- 2026-12-14 建。ARM Debug 全量编译 0 警告，FLASH 77164 B、RAM 12216 B（C 板版 76180 B / 12136 B，多的是 I2C3 和 STB 两个脚的初始化）。2026-12-17 第一次上板，只看了 IMU，见「上板记录」。
- 板子：第二版的加热电路实测没问题；CAN1 的 2-pin 线序（第二版网表是 1 CANH、2 CANL，和 C 板相反）已经改对。
- 上板前要做的（C 板版那几条照样要做，见 `Gimbal_test_JM/notes.md`「当前状态」）：
  1. 先只接 24 V 和 DAPLink、不接电机，单独验 IMU：`ins_init_status` 为 0；温度升到 40 ℃ 稳住；`Robot_Loop` 跟着陀螺仪 DRDY 跑，约 1 kHz。2026-12-17 IMU 这三项都验过了（见「上板记录」）；USB 还没看过。2026-12-20 接上电机以后 IMU 上电不到 0.2 s 就停了（SPI DMA 接段的竞争），`.ioc` 里 SPI1_TX 的 DMA 中断提到 4 以后好了（接着电机跑到上电 72 s 没停、标定完 valid 1），见「上板记录」12-20。
  2. 安装矩阵 `INS_INSTALL_MATRIX`：2026-12-20 核过，板子 x 朝枪口、z 朝上，单位阵就对，见「标定记录」。中值、pitch 限位同日标了。
  3. 串口 CN10 网表线序 1 RX、2 TX、3 GND、4 5V，和 C 板 4-pin 口一样；接 ESP32 前对一下实物。
- 节点号（2026-12-19 改）：yaw 2、pitch 1，反馈 0x302 / 0x301。之前是 yaw 1、pitch 2；12-19 在 JM_test_F405 里实测 pitch 轴上那台是节点 1（见其 notes）。改完 ARM Debug 全量编译 0 警告，FLASH 75956 B（text 75620 + data 336，和 12-17 烧的 .bin 一样大）、RAM 12160 B。板子要重新编译、烧录；`gimbal_watch.py` 开头会打出板子里程序的两个节点号，和 `gimbal_config.h` 不一样时提示。
- `tools/gimbal_watch.py`：只读的读数脚本，见「读数脚本」。`Gimbal_test_RS05/tools` 别的脚本（pid_step、yaw_friction 等）读写 `gimbal_test`，这个固件没编，没拷。以后要拷 `cpu_profile.py` 的话：用到的寄存器地址（CAN1 0x40006400、CAN2 0x40006800、TIM2 0x40000000）两颗芯片一样；中断名 `EXTI9_5_IRQHandler` 要换成 `EXTI4_IRQHandler`。

## 和 C 板版的差别

| 项 | C 板版（Gimbal_test_JM） | 这里 |
|---|---|---|
| 芯片、晶振 | STM32F407IGH6，HSE 12 MHz、PLLM 6 | STM32F405RGT6（LQFP64），HSE 8 MHz、PLLM 4；168 / 42 / 84 MHz 和 PLLQ 7 一样 |
| CAN1（两个 JM + 0x110，2-pin） | PD0 / PD1 | PB8 / PB9；收发器 STB 接 PC1，GPIO 初始化时拉低 |
| CAN2（发射，4-pin） | PB5 / PB6 | PB12 / PB13；STB 接 PC2，同上 |
| BMI088（SPI1） | PB3 SCK / PA7 MOSI / PB4 MISO，片选 PA4 / PB0 | PA5 / PA7 / PA6，片选 PA4 / PC3（main.h 的标签覆盖 `BMI088.h` 的默认值） |
| 陀螺仪 DRDY（BMI088 的 INT3） | PC5，EXTI9_5 | PC4，EXTI4；标签还叫 `BMI088_GYRO_DRDY`，回调不用改 |
| IMU 加热 | TIM10_CH1（PF6），APB2，预分频 7 | TIM3_CH3（PB0 → Q1），APB1，预分频 3；都是周期 999、21 kHz |
| 上位机串口 USART1 | PA9 TX / PB7 RX | PA9 TX / PA10 RX（网表接 CN10） |
| HAL 库 | 全拷（`LibraryCopy=0`） | 只拷用到的（`LibraryCopy=1`），所以开着 I2C3（PA8 / PC9，板上没接东西）：`Attitude.h` 经 `IST8310.h` 要 HAL 的 I2C 头文件，做法同 Chassis_3508 |

不变的：DMA 流（SPI1 收 / 发 DMA2 Stream0 / 3，USART1 收 / 发 Stream2 / 7）、中断优先级（CAN 接收 0；SPI1、DMA、USART1、EXTI 5；OTG_FS 6）、CAN 两路的位时序（分频 3、BS1 9、BS2 4，采样点约 71%；Chassis_3508 的 CAN1 是 81%）和自动重发、自动离线恢复、TIM2 1 MHz 时间戳、USART1 921600。生成的 usart.c、can.c、dma.c、spi.c、TIM2 初始化和 C 板版逐行比过，只差引脚。

App 只改了 3 行：`robot.c` 的 `INS_Init(&hspi1, &htim3)`，`ins.c` 两处 `TIM_CHANNEL_3`。其余是注释（引脚、「C 板坐标系」改成板子坐标系）。`ins.c` 用的是云台的 DRDY 版，不是 Chassis_3508 里那份（11-17 拷的，还是轮询版）。

## 怎么建的

- `.ioc` 以 `Chassis_3508.ioc` 为底手改：工程名；CAN1 位时序改成和云台一样；加 USART1 + 两路 DMA、TIM2、PC4 的 EXTI4、CAN1_RX1 中断（C 板版开着，照抄）。CubeMX 6.15 命令行在工程目录里生成，存回的 `.ioc` 是 CRLF。
- `App/`、`.clangd`、顶层 `CMakeLists.txt` 从 Gimbal_test_JM 拷；CMake 只改工程名，工程也在仓库下三层，`SHARED_DIR` 还是 `../../../Shared`。main.c 的 USER CODE 段和 C 板版一样（`Robot_Init`、`Robot_Loop`、`Usb_SendGyro`）。
- CLion 打开 `Gimbal/Gimbal_F405_JM`，OpenOCD 下载配置照 Chassis_3508（`stm32f4x.cfg`），ELF 选 `build/Debug/Gimbal_F405_JM.elf`。SWD 口是 CN5（1 SWDIO、2 SWCLK、3 GND、4 3.3 V）。
- 只能接 24 V 供电：USB 的 VBUS 没接，只插 USB 板子不上电；只接 DAPLink 时 CAN 收发器没有 5 V，CAN 不通。CAN2 4-pin 的 1 脚是这块板的 5 V，和别的板子连时别接。

## 读数脚本（`tools/gimbal_watch.py`）

2026-12-19 写的，按 `Gimbal_test_RS05/tools/gimbal_watch.py` 改成 JM 版。只读：这个固件的指令源是 `robot_cmd`（上位机经 ESP32 / Pi 的串口帧），没编 `gimbal_test`，RS05 版的 `set` / `add` 没有对象可写，切模式、给目标用 RM-Link。

```
python C:/Project/RM_Infantry/Gimbal/Gimbal_F405_JM/tools/gimbal_watch.py           一直读，每 0.2 s 一行，Ctrl+C 退出；窗口里输入 once 回车打全部字段
python C:/Project/RM_Infantry/Gimbal/Gimbal_F405_JM/tools/gimbal_watch.py --once    读一次，打全部字段和提示
```

- 一直读那一行（约 140 字宽）：温度、加热占空比、标定计数、valid、IMU 的 yaw / pitch；`cm` robot_cmd 给的模式、`md` 实际模式、`lk` 锁住、`on` 两个电机都在线；每个轴（表头 `yaw#2`、`pitch#1` 是板子里程序的节点号）的编码器角、斜坡后的目标、发给电机的电流（按云台正方向，`--` 是关桥）、反馈几毫秒前、故障位、警告位；CAN1 的 TEC、LEC。
- `--once` 多出来的：BMI088 原始加速度（板子系，读 9 次取中位数）和乘 `INS_INSTALL_MATRIX` 后的云台头系，定安装矩阵用；陀螺仪原始值和零偏；上位机控制帧（最后一帧多久前、模式、flags、急停锁存）；两个轴的 PID；电机的故障、警告逐位解开；`position_rad`，标中值用。最后按状态给提示（节点号和源码对不上、等温度 / 标定、电机不回话按 LEC / TEC 分原因、故障闩锁、多圈未建立、云台锁住、robot_cmd 为什么给无力）。
- 实现：一轮 18 个变量和 3 个寄存器（CAN1 ESR、TIM3 ARR / CCR3）的 `read_memory` 拼成一条 TCL 命令（`concat`，各段之间用 `|` 隔开），一来一回读完。加热占空比读的是 TIM3 CCR3 / (ARR + 1)，不是 PID 的输出。安装矩阵编进去以后是常量，ELF 里没有 `ins_install` 这个符号，脚本读的是 `ins_config.h` 源码。开头核对变量大小和几个一定成立的数（方向 ±1、节点号 1~63 且不同、PID 限幅等）；自己起的 OpenOCD 读失败时关掉重起再读，连着 3 次不行就退出；OpenOCD 日志在 `%TEMP%\gimbal_f405_watch_openocd.log`。
- 验证（2026-12-19）：临时目录里起一个假 OpenOCD，用 Python 自带的 Tcl 解释器执行脚本发来的 TCL，内存按新编出来的 ELF 的地址造。跑了四种情况：正常；旧固件（节点号 1 / 2）+ 指令超时故障 + 多圈未建立 + 上位机超时；程序卡住（方向读成 0、uwTick 不涨）；找不到 OpenOCD。输出和提示都对。CLion 的 `build/Debug/Gimbal_F405_JM.elf`（12-17 编的）能过符号核对。还没上板；自己起的 OpenOCD 掉线后重起那一段要真 DAPLink，没测过。

## 上板记录

### 2026-12-17 第一次上板，只看了 IMU（经 OpenOCD 读，固件没改）

- 烧的是 CLion 编的 `build/Debug/Gimbal_F405_JM.elf`：BMI088 驱动精简后的版本（温度隔 100 个样本读一次），`ins_config.h` 的 Ki 是工作区里还没提交的 0.015。板上 flash 和这个 ELF 导出的 .bin 逐字节相同。
- 开始读时已经上电约 5 min，升温和标定都做完了，那一段没看到。
- 结果（60 s，上电后 425 ~ 485 s）：
  - `ins_init_status` 0；`ins_feedback.valid` 一直是 1；零偏 (0.147, −0.136, 0.115) °/s。
  - 陀螺仪 DRDY 每 1001.7 µs 一个（998.3 Hz），每个都出了样本、被取走，一个没丢。
  - 温度 40 ℃ ±0.125（1 LSB），占空比 0.66 ~ 0.71，还在慢慢往下走（上电 5 min 时 0.71 ~ 0.74）。能加热到温，说明 24 V 接着（加热电阻接的 5 V 只能由 24 V 降压来）。
  - acc 模 1.007 g（平放）；yaw 60 s 漂了 −0.095°。
- 细节和读法见根目录 notes「2026-12-17 BMI088 驱动精简」下面「F405 板上读过」。
- 没看的：上电那一段（第一个样本就读温度、升温曲线、到温后标定）；USB VOFA；CAN 和电机。

### 2026-12-18 新打 F405 板 BMI088 测试（未通过，待硬件排查）

- 烧入当前 `build/Debug/Gimbal_F405_JM.elf` 后通过 OpenOCD 读取状态：
  - `ins_init_status` = `1`（`BMI088_ERR_ACC_ID`），固件在 `BMI088_Init()` 校验加速度计 Chip ID 时即失败。
  - 随后在 `Robot_Init()` 第 71 行 `JM_Manager_Start`（`CAN_Bus_StartRxFifo0` → `HAL_CAN_Start`）进入 `Error_Handler` 死循环（`uwTick = 64 ms`）；TJA1044 的 RXD 由 VIO (3.3 V) 驱动，焊接正常时只接 3.3 V 也能输出高电平，进此处通常说明 CAN1 收发器 U3 存在焊接/供电异常导致 `PB8 (CAN1_RX)` 读不到高电平。
- 暂停 CPU 后直接操作 SPI1 寄存器做独立硬件诊断（排除固件干扰）：
  - `PA4 (ACC_CS)`、`PC3 (GYRO_CS)` 电平翻转回读正常；
  - 降速至 ~328 kHz、分别测 SPI Mode 0 / Mode 3、补做 ACC 切 SPI 上升沿脉冲并连续多次读取 `0x00`（Chip ID），**加速度计（应为 `0x1E`）与陀螺仪（应为 `0x0F`）均完全无响应**；
  - 切 `PA6 (MISO)` 内部上下拉实测：NOPULL=1、PULLUP=1、PULLDOWN=0，下拉状态下分别拉低 `PA4` / `PC3` 仍为 `0`，放电前后 SPI 分别读回全 `0xFF` / 全 `0x00`，确认 **MISO 引脚处于完全悬空/高阻态**。
- 定位方向：ACC 与 GYRO 两颗内部裸片同时失联且 MISO 悬空，优先排查 BMI088 的 3.3 V / GND 供电、LGA-16 封装方向与整体虚焊、PS 引脚电平（SPI 模式需接高电平）、以及 PA5/PA6/PA7 公共总线通断。
- **二次复测（同日稍后）**：
  - **BMI088 陀螺仪（GYRO，`PC3`）已正常**：5.25 MHz 与降速+MISO 下拉下均稳定读出 Chip ID `0x0F`；配置 ±2000 dps / 1000 Hz 后连续 5 组静置读数在 `(-0.55 ~ +0.49) °/s`，说明 BMI088 供电、方向、SCK/MOSI/MISO(SDO2)、PS 脚均正常。
  - **BMI088 加速度计（ACC，`PA4`）仍无响应**：降速、补做切 SPI 边沿与软复位后仍读回 `0x00`（MISO 下拉）/ `0xFF`（浮空），故障范围收敛到 ACC 专属的 **Pin 14 (`CSB1` → `PA4`)** 与 **Pin 15 (`SDO1` → `PA6`)** 两个相邻焊盘（虚焊或断路）。
  - **U3（CAN1）与 U4（CAN2）电气全悬空**：`PC1/PB9/PB8` 与 `PC2/PB13/PB12` 共 6 个脚放低转浮空均无上拉、`RXD` 在下拉下均为 0（疑似两颗 TJA1044 未贴片或整体未焊通），这直接导致 `PB8 (CAN1_RX) = 0`、`HAL_CAN_Start(&hcan1)` 超时进 `Error_Handler`。

### 2026-12-20 整车装好后第一次读（经 OpenOCD，固件没改）

- 烧的是 12-20 10:34:52 编的 `build/Debug/Gimbal_F405_JM.elf`（比 `gimbal_config.h` 最后一次改晚 16 s，方向 yaw −1、pitch 1），板子里读出来的节点号 yaw 2、pitch 1，和源码一样。两台 JM 接 CAN1；上位机没接，robot_cmd 一帧没收到，云台无力。
- 电机正常（上电约 188 s 时 `gimbal_watch.py --once`）：两台都在线，反馈 0 ms 前，故障 0、警告 0（多圈已建立），上次问状态 93 ms 前；CAN1 TEC 0、REC 0、LEC 无错误。无力时 yaw `position_rad` −1.5301，pitch +11.9852（折到 ±180° 是 −33.30°）。
- **IMU 采样上电约 158 ms 就停了**：`ins_init_status` 0（加速度计、陀螺仪 ID 都对）；`ins_temp_tick` 103、`BMI088_TEMP_SKIP` 44，即一共出了 56 个样本（103 ~ 158 ms 每毫秒一个；第一次更新加热在 103 ms，说明这之前没有样本），`ins_last_tick` 停在 158。之后温度停在 26.5 ℃，10 ms 没样本关了加热（TIM3 CCR3 0，PID 算的是 100%），标定 0 / 5000，valid 0。主循环按 tick 兜底照跑，电机不受影响。
- 现场（上电约 323 s 再读一次，没变）：
  - `BMI088_STATE` 1（IDLE）；`hspi1` 的 State 5（BUSY_TX_RX）、ErrorCode 0x10（HAL_SPI_ERROR_DMA）、pRxBuffPtr 指 `BMI088_GYRO_RX`、Tx / RxXferCount 7。
  - SPI1 CR2 0x01：只有 RXDMAEN，TXDMAEN、ERRIE 都没置；SR 0x02（不忙、没 OVR）。
  - RX DMA（DMA2 Stream0）EN 1、NDTR 7、M0AR 是 GYRO_RX，句柄 Lock 1、State BUSY；TX DMA（Stream3）EN 0、NDTR 0，句柄 READY；DMA2 LISR 只剩 HTIF3。
  - PC4 下拉输入、EXTI4 上升沿、EXTICR2 选 PC、NVIC 使能都对。
- 解释：和 `Gimbal_test_RS05/notes.md` 开头 C 板接 USB 后卡住的现场一模一样。加速度计那段的 RX DMA 读完（Stream0 中断），回调里接着起陀螺仪那段；HAL F4 1.8.5 的 `HAL_SPI_TransmitReceive_DMA` 先起 RX DMA（成功），再起 TX DMA，这时 TX DMA 句柄还是 BUSY（加速度计那段 TX 的完成中断 Stream3 还没处理），`HAL_DMA_Start_IT` 返回 HAL_BUSY。这个分支只置 ErrorCode、解锁、返回 HAL_ERROR，不撤销已经起来的 RX DMA，State 留在 BUSY_TX_RX。驱动回 IDLE，但之后每个 DRDY 的 StartSample 都因为 State 不是 READY 被 HAL 拒绝，复位前不会再有样本。旧驱动（12-17 精简前）也是在回调里接着起下一段、失败后同样不恢复，不是精简引进来的。
- TX 完成中断为什么会排到 RX 后面（推断，没抓到出错的那一瞬间）：TX DMA 写完最后一个字节时 SPI 还有约 2 个字节没移完（5.25 MHz 时约 3 µs），平时 Stream3 先处理。要是这时 CPU 在更高优先级的中断里（CAN 接收是 0，两台 JM 每毫秒各回一帧）超过这段时间，出来时两个 DMA 中断都挂着，优先级都是 5，NVIC 先处理中断号小的 Stream0（56），Stream3（59）在后。12-17 那次只看 IMU，到上电 485 s 都还在出样本；这次接着两台电机，56 个样本就停了。C 板那次抢占的是 USB（当时优先级 0），降到 6 以后 CAN 这条还在。
- 用这个驱动的 6 个工程（Gimbal_test、Gimbal_test_RS05、Gimbal_test_JM、Gimbal_F405_JM、Chassis_3508、Chassis_JM）SPI1 都是 RX Stream0、TX Stream3，两路 DMA 中断都是 5、CAN1_RX0 都是 0，都会这样。
- 改法：`.ioc` 里 DMA2_Stream3（SPI1_TX）的抢占优先级 5 → 4，比 RX 的 Stream0 高，两个都挂着时 TX 先收尾，RX 回调里接段时 TX 句柄已经 READY。CubeMX 6.15 命令行在临时副本里生成，只有 `.ioc` 和 `Core/Src/dma.c` 各变一行（`.mxproject` 段落重排、内容一样，没拷）。驱动代码没动：`BMI088.c` 启动失败那段和接段回调、`BMI088.h` 的 StartSample、README「驱动接口」的注释改成写明这条优先级要求和卡住的后果，README 加了「接段的中断优先级」一段；失败时调 `HAL_SPI_DMAStop` 的兜底没加。ARM Debug 全量编译 0 警告，FLASH 75956 B、RAM 12160 B，.bin 和 10:34 编的那版只差 0x0800B660 一个字节（`MX_DMA_Init` 里 `movs r1, #5` → `#4`）。另外 5 个工程还没改。
- 复读（14:14 CLion 编译烧录，.bin 和上面编的相同）：
  - 烧完核是停着的（14:52 实测复现并根治）：用与 CLion 相同的 `-c "program \"<elf>\"" -c "reset" -c "shutdown"` 复现，OpenOCD 在 `** Programming Finished **` 后报 `Error: [stm32f4x.cpu] clearing lockup after double fault`，`pc: 0xd0f74546, msp: 0x8000f8b0`。开 SYSCFG 时钟读 `SYSCFG_MEMRMP (0x40013800)` 证实：烧录结束瞬间 `MEMRMP` 仍是 `0x0`（Flash），但紧接着执行 `reset` 时 `MEMRMP` 变成了 `0x3`（0x00000000 映射到 Embedded SRAM），CPU 把 `0x20000000` 残留的烧录算法（`0x8000f8d0 / 0x0f00f1b8 / 0x6847d01b / 0xd0f74547`）当向量表启动，立刻 Double Fault Lockup，被 OpenOCD 清 lockup 并停在 halted。不擦写 Flash（`preverify`）或擦写完等 100 ms 再复位则 `MEMRMP` 为 `0x0`、正常从 Flash 启动。网表核对 F405 的 `PB2 (BOOT1)` 悬空、`NRST` 无 100 nF 滤波电容。修法：在 `D:\OpenOCD_Config\DAPLink\stm32f4.cfg` 加 `$_TARGETNAME configure -event reset-start { sleep 100; adapter speed 1000 }`，按 CLion 完整烧录命令连测 4 次均直接进入 `running`、无 Lockup，并顺带把 14:32 编的带新中值/限位的 ELF 烧录运行。
  - NVIC IPR：DMA2_Stream0 5、DMA2_Stream3 4；两路 DMA 句柄 READY、Lock 0；`hspi1` READY、ErrorCode 0。
  - 上电 12.5 s、13.5 s、38 s、72 s 读，离上个样本都是 0 ms。72 s 时 `gimbal_watch.py --once`：温度 40.00 ℃、加热 30%、标定 5000 / 5000、valid 1，零偏 (+0.181, −0.127, +0.110) °/s；两台 JM 在线、无故障，CAN1 TEC / REC 0。
  - 升温：上一版卡住后加热一直关着（上电 158 ms 起，读到 323 s 还是关的），这次复位后 12.5 s 已经 39.75 ℃，之后在 40 ℃ 附近摆（13.5 s 39.12 ℃，标定计数到过 852 又清零），38 s 前标完。`INS_HEAT_TIMEOUT_MS` 120 s 比到温时间长得多。
  - 无力时 pitch 停在编码器 −33.38°（JM 自己的零点），这时板子系加速度 (−0.293, −0.010, +0.968) g：板子 z 轴大致朝上，x 轴相对水平倾了 16.9°；x 朝枪口还是朝后，要抬一下炮口看（标安装矩阵那一步）。

## 标定记录

- 2026-12-20 方向初定（手转机械核对，待上电读数复核）：pitch 电机逆时针对应抬头（`GIMBAL_PITCH_DIRECTION = 1`），yaw 电机逆时针对应云台俯视顺时针（`GIMBAL_YAW_DIRECTION = -1`）。中值与 `INS_INSTALL_MATRIX` 待标定。
- 2026-12-20 中值、pitch 限位、安装矩阵（IMU 修好以后，无力时用 `gimbal_watch.py` 读；读的是中值还是 0 时的编码器角，已经乘了方向）：
  - yaw：云台正对底盘正前方时编码器角 +21.78°（方向 −1，position 折到 ±180° 是 −21.78°）→ `GIMBAL_YAW_ZERO_RAD` −0.3801。
  - pitch：车放平，扶到 IMU pitch 为 0 时编码器角 −19.47° → `GIMBAL_PITCH_ZERO_RAD` −0.3398。手推到最低 −33.35°、最高约 −10.66°，相对新中值是 −13.88° / +8.81°；软限位各往里留 3°，−10.8 / +5.8（原来的 −31 / 28 是 RS05 版的）。pitch 电机整个行程只有约 22.7°。
  - 四连杆：最低位置电机相对水平 −13.88° 时 IMU pitch −16.9°，这一段炮管比电机多转约 1.2 倍（只有这一个点，上半段没量）。
  - 安装矩阵：单位阵不改（板子 x 朝枪口、y 朝左、z 朝上）。依据：炮管停在最低时板子系加速度 (−0.293, −0.010, +0.968) g，x 为负（枪口朝下时 x 朝下）、y 约 0，只绕 y 轴倾斜。`ins_config.h` 只改了注释。
  - ARM Debug 0 警告，FLASH 75972 B、RAM 12160 B。待烧录后复核：云台转回正前方时 yaw 编码器角约 0，pitch 停在最低时约 −13.9°。
  - C 板版 Gimbal_test_JM 的中值、限位没跟着改（在这台车上用 C 板时照抄；安装矩阵跟板子装法有关，不能照抄）。
