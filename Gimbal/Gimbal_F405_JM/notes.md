# Gimbal_F405_JM 笔记（F405 板跑云台，电机 YHorizon-JM）

> `Gimbal/Gimbal_test_JM`（C 板版）的 F405 版：只换了板子这一层，控制代码、Shared、参数照 C 板版（2026-12-21 C 板版在车上调好的那些还没跟过来，见「当前状态」）。电机层（JM 原生协议、参数换算、方向、中值）和上板前要做的事看 `Gimbal_test_JM/notes.md`，模式、控制、IMU、发射的进度看 `Gimbal_test_RS05/notes.md`，这里只记和 C 板不一样的地方。
> 板子是队友打的 F405 板第二版（带 IMU 加热），引脚表见 `../../Chassis/Chassis_3508/notes.md`「这块板的硬件」「2026-11-17 第二版板子」。跨模块约定见 `RM_Infantry/notes.md`。
> 最后更新：2026-12-21 只改本文件：C 板版 Gimbal_test_JM 在车上调好了（模式 2 yaw 用 IMU、pitch 用编码器，pitch 加了摩擦前馈，参数全部重调），这里的 `gimbal.c`、`gimbal.h`、`gimbal_config.h`、`robot_cmd.c` 还没跟过来，见「当前状态」。2026-12-14 后来 目录整理：从 `F405_Project/Gimbal_test/Gimbal_JM` 挪到 `Gimbal/Gimbal_F405_JM`，改名 Gimbal_F405_JM（`.ioc` 文件名和里面的工程名、CMake 工程名跟着改，ELF 是 `build/Debug/Gimbal_F405_JM.elf`），`SHARED_DIR` 改成 `../../Shared`；代码没改，`.bin` 和改名前逐字节相同。2026-12-14 建：从 Gimbal_test_JM 复制，换成 F405 板；ARM 0 警告，没上板。

## 当前状态

- 2026-12-21：C 板版在车上调好了，这里还没同步。`gimbal.c`、`gimbal.h` 是 12-14 从 C 板版复制的那版（Kt 1.84、模式 2 下 pitch 用 IMU、没有 pitch 摩擦前馈）；`gimbal_config.h` 的增益、前馈、限幅还是按 WK4310H 换算的数；`robot_cmd.c` 回的 `gimbal_pitch` 还是 IMU 角。云台板换成 F405 时照 `Gimbal_test_JM/notes.md`「当前状态」还没做的第 2 条跟过来。
- 2026-12-14 建。ARM Debug 全量编译 0 警告，FLASH 77164 B、RAM 12216 B（C 板版 76180 B / 12136 B，多的是 I2C3 和 STB 两个脚的初始化）。没上板。
- 板子：第二版的加热电路实测没问题；CAN1 的 2-pin 线序（第二版网表是 1 CANH、2 CANL，和 C 板相反）已经改对。
- 上板前要做的（C 板版那几条照样要做，见 `Gimbal_test_JM/notes.md`「当前状态」）：
  1. 先只接 24 V 和 DAPLink、不接电机，单独验 IMU：`ins_init_status` 为 0；温度升到 40 ℃ 稳住；`Robot_Loop` 跟着陀螺仪 DRDY 跑，约 1 kHz。这块板的 BMI088、USB 以前只编译过，没上过板。
  2. 安装矩阵 `INS_INSTALL_MATRIX` 还是单位阵。板子装到炮管上以后（IMU 模式要板子跟着 pitch 转），炮管水平静止时 `acc_g` 应是 (0, 0, +1)，抬炮口 `acc_g[0]` 变正，按这个定。
  3. 串口 CN10 网表线序 1 RX、2 TX、3 GND、4 5V，和 C 板 4-pin 口一样；接 ESP32 前对一下实物。
- `tools/` 没有（C 板 JM 版也没有）。以后拿 `Gimbal_test_RS05/tools` 改的时候：用到的寄存器地址（CAN1 0x40006400、CAN2 0x40006800、TIM2 0x40000000）两颗芯片一样；`cpu_profile.py` 里的中断名 `EXTI9_5_IRQHandler` 要换成 `EXTI4_IRQHandler`。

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

## 标定记录

（还没有）
