# JM_C_ELRS 笔记（C 板 + ELRS 接收机 + 4×JM 全向轮底盘）

> 本工程基于 RoboMaster 开发板 C 型（STM32F407IGH6），通过 USART1 接入 ELRS CRSF 接收机，控制 CAN1 上的 4 台 YHorizon-JM 驱动板（RS02 本体，原生协议）实现基础全向轮底盘运动。
> 公共驱动复用 `RM_Infantry/Shared`（`Devices/JM`、`BSP/can_bus`、`Algorithm/PID`、`Algorithm/user_math`）；ELRS 解析参考 `Fruit-picking robot/Fruit_Picking`；底盘控制与 JM 电机层参考 `Chassis/Chassis_JM`。
> 最后更新：2026-12-22 `CHASSIS_ROTATE_RADIUS_M` 由 `0.20f` 改为 `0.27f`（实车中心到轮心距离约 27 cm，轮子半径保持 `0.076f`）；ARM Debug 编译 0 警告（FLASH 28588 B / RAM 3032 B），主机仿真 89 项全过，待重烧。2026-12-20 节点号顺序改为俯视从左上（前左）到左下（后左）顺时针 4、1、2、3（4 前左、1 前右、2 后右、3 后左）；同步更新主机仿真断言，ARM Debug 编译 0 警告（FLASH 28464 B、RAM 3032 B），主机仿真 89 项全过，未上板。2026-12-14 目录整理：本工程从 `Test_Module/JM_C_ELRS` 挪到 `Chassis/JM_C_ELRS`，CMake 不用改（本来就在根目录下两层），主机测试命令里 `Set-Location` 的路径改了；代码没改，`.bin` 和挪之前逐字节相同，不用重烧。文中还在用的路径改了，旧记录里的路径按根目录 notes「2026-12-14 仓库目录重新分类」那节的对照表找。2026-12-13

## 当前进度

- 2026-12-13 完成外设重配、基础全向轮控制代码与主机全链路仿真，均编译通过（0 警告），暂未上板测试：
  - 修正 `.ioc` 并通过 STM32CubeMX 6.15.0 重新生成外设初始化代码（时钟、CAN1 引脚与参数、USART1 + DMA）。
  - 新增 `App/elrs/`（CRSF 协议解析 + 循环 DMA/空闲中断接收）、`App/elrs_remote.c/.h`（通道映射 + 死区 + 物理速度换算）、`App/chassis.c/.h`（基础全向轮模式、斜坡、逆运动学、速度环）、`App/chassis_config.h`、`App/robot.c/.h`。
  - ARM 编译产物：`build/Debug/JM_C_ELRS.elf`，FLASH 28464 B，RAM 3032 B；`App/` 下 5 个源文件经 `-O2 -Wall -Wextra -Wconversion -Wshadow` 检查 0 警告。
  - 主机全链路仿真（`tests/`）：直接编译真实 `App/` + `Shared/Devices/JM/jm.c` + `PID.c` + `user_math.c`，9 大场景 89 项断言全部通过（0 警告、0 失败）。

## 硬件配置（JM_C_ELRS.ioc）

| 外设 | 引脚 | 配置 | 备注 |
|---|---|---|---|
| RCC | PH0 / PH1 | HSE 12 MHz → PLL（M=6, N=168, P=2, Q=7）→ SYSCLK 168 MHz | APB1 42 MHz，APB2 84 MHz |
| CAN1 | PD0 (RX) / PD1 (TX) | 1 Mbps（Prescaler=3, BS1=9TQ, BS2=4TQ），ABOM=ON，NART=ON | C 板 2-pin CAN1 口（1 CANL、2 CANH）；开启 RX0 中断（优先级 5） |
| USART1 | PA9 (TX) / PB7 (RX) | 420000 8N1，不反相，RX 使用 DMA2_Stream2 Ch4 循环模式 | C 板 4-pin 串口（外壳丝印 UART2，带 5V）；开启 USART1 与 DMA 中断（优先级 5） |

- CAN1 必须开启自动重发（`AutoRetransmission = ENABLE`）：JM 反馈帧 `0x300` 优先级高于电流帧 `0x4C0`，关掉自动重发会在仲裁失败时丢控制帧。
- CAN1 总线终端电阻：C 板自带 120 Ω，4 台 JM 仅保留离 C 板最远的一台 120 Ω（R20），其余拆掉，断电测 CANH-CANL 约 60 Ω。

## 文件结构

| 文件 | 职责 |
|---|---|
| `App/chassis_config.h` | 节点号、电机方向、PID/限流、几何尺寸、斜坡加速度、ELRS 通道号、死区与最大速度配置 |
| `App/elrs/elrs_crsf.c/.h` | CRSF 帧（0xC8 / 0x16）解析、CRC8 校验、16 通道 11-bit 解包、超时离线判定与归一化 |
| `App/elrs/elrs_dma.c/.h` | USART1 循环 DMA + 空闲中断增量读取与串口出错自动重启 |
| `App/elrs_remote.c/.h` | 通道快照读取、SA 使能判定、死区重映射，输出车体速度 `ChassisCmd_t` |
| `App/chassis.c/.h` | 无力/正常模式切换、电机离线故障锁存、速度向量斜坡、全向轮逆运动学、4 轮速度环 |
| `App/robot.c/.h` | 装配层：初始化、主循环调度（ELRS 实时解析 + 1 ms 遥控与 CAN 发送 + 2 ms 底盘控制）、HAL 中断回调转发 |
| `Core/Src/main.c` | 仅在 USER CODE 段调用 `Robot_Init()` 与 `Robot_Loop()` |
| `tests/stub/` | 主机仿真用极简 HAL 桩、虚拟 USART1 循环 DMA 注入器、虚拟 CAN1 与 4 台 JM 电机/全向轮刚体物理模型 |
| `tests/test_elrs_chassis.c` | 9 个全链路闭环仿真场景（89 项断言），直接编入真实 `App/` 与 `Shared` 代码 |

## 通道映射与坐标系约定

### ELRS 通道（沿用 Fruit_Picking）

- CRSF 原始通道范围：`172 ~ 1811`，中位 `992`，归一化到 `[-1.0, 1.0]`，死区 `0.08`（死区外线性重映射到满量程）。
- 超时判定：`ELRS_CRSF_ONLINE_TIMEOUT_MS = 200 ms`，超过 200 ms 未收到有效通道帧判离线并进入无力模式。

| 通道（1-based） | 摇杆 / 拨杆 | 映射结果（底盘坐标系） |
|---|---|---|
| CH2 | 左摇杆左右（右推为正） | `wz_dps = -norm * CHASSIS_WZ_MAX_DPS`（右推顺时针、左推逆时针） |
| CH3 | 右摇杆上下（上推为正） | `vx_mps = +norm * CHASSIS_VX_MAX_MPS`（上推前进、下推后退） |
| CH4 | 右摇杆左右（右推为正） | `vy_mps = -norm * CHASSIS_VY_MAX_MPS`（左推左移、右推右移） |
| CH5 | SA 两档拨杆 | 拨上（`< -0.5`）使能，拨下或离线锁定为 `CHASSIS_MODE_RELAX` |

### 电机 ID 与坐标系

- 车体坐标系：`+x` 向前，`+y` 向左，`+wz` 俯视逆时针。
- 电机节点号（俯视从左上角到左下角顺时针 4、1、2、3，2026-12-20 从 1 FR / 2 FL / 3 BL / 4 BR 改来）：
  - ID 4：前左（FL，驱动方向角 135°）
  - ID 1：前右（FR，驱动方向角 45°）
  - ID 2：后右（BR，驱动方向角 315°）
  - ID 3：后左（BL，驱动方向角 225°）
- 默认参数（待上板按实车微调）：
  - 方向宏：4 个暂均设为 `-1`（按 JM 输出轴朝外安装推导）
  - 电流限幅：`1.0 A`，速度环 `Kp = 0.39`、`Ki = 1.56`、`Kd = 0`、积分限幅 `0.42 A`
  - 轮子半径 `0.076 m`（待复测）、旋转半径 `0.27 m`、单轮限速 `15.0 rad/s`
  - 最大指令速度：`vx/vy = 1.0 m/s`、`wz = 180 deg/s`
  - 斜坡限制：平移 `3.0 m/s²`（按速度向量模长等比例限制），旋转 `720 deg/s²`

## 上板验收与注意事项

1. **安全提醒（JM 原生固件无指令超时）**：首次上板务必架空底盘。MCU 断点暂停、复位或烧录前必须先将 SA 拨至锁定使电机关桥，否则 JM 会维持最后一条电流指令持续出力。
2. **先核对遥控通道（SA 保持锁定）**：打开调试器观察 `elrs_crsf.c` 的 `elrs_channels[]`、`crsf_valid_frame_count`、`crsf_crc_error_count` 及 `elrs_remote.c` 的 `remote_cmd_preview`，确认 4 个通道数值和正负号正确。
3. **再核对电机节点号与方向（SA 保持锁定）**：
   - 确认 4 台 JM 的 `feedback_tick` 持续更新、`fault == 0`、`warning` bit4 为 0（双编码器已定圈）。
   - 手动转动每个轮子沿“推车体俯视逆时针转”的方向，若该轮 `velocity_rad_s` 为正，对应方向宏改 `1`，为负则保持 `-1`。
4. **最后架空使能测试（限流 1.0 A）**：拨上 SA，轻推前后、左右、旋转摇杆，核对 4 轮转向与速度跟踪是否平稳；确认无误后再根据实车负载调整 `CHASSIS_CURRENT_LIMIT_A`、PID、速度上限与斜坡加速度。
5. **故障锁存机制**：运动中若任一电机 100 ms 无反馈、报错或未定圈，`chassis_fault` 置 1 并强制 4 轮关桥；需将 SA 拨回锁定位置清故障锁存后才可重新使能。

## 主机全链路仿真（tests/）

使用 MinGW GCC 编译真实应用层与驱动代码（`App/elrs/*`、`App/elrs_remote.c`、`App/chassis.c`、`App/robot.c`、`Shared/Devices/JM/jm.c`、`Shared/Algorithm/PID.c`、`Shared/Algorithm/user_math.c`），对接虚拟 USART1 DMA、虚拟 CAN1 过滤器与 4 台 JM 电机物理模型运行闭环仿真。

- **编译与运行（PowerShell）**：
  ```powershell
  $env:PATH = "C:\Program Files\JetBrains\CLion 2026.1\bin\mingw\bin;$env:PATH"
  Set-Location "C:\Project\RM_Infantry\Chassis\JM_C_ELRS"
  New-Item -ItemType Directory -Force -Path "build\host-tests" | Out-Null
  gcc -std=c11 -O2 -Wall -Wextra -Wconversion -Wshadow -Itests/stub -IApp -IApp/elrs -I../../Shared/Devices/JM -I../../Shared/BSP -I../../Shared/Algorithm tests/test_elrs_chassis.c tests/stub/sim_hal.c App/elrs/elrs_crsf.c App/elrs/elrs_dma.c App/elrs_remote.c App/chassis.c App/robot.c ../../Shared/Devices/JM/jm.c ../../Shared/Algorithm/PID.c ../../Shared/Algorithm/user_math.c -lm -o build/host-tests/test_elrs_chassis.exe
  .\build\host-tests\test_elrs_chassis.exe
  ```
- **覆盖场景（9 组，共 89 项断言全过）**：
  1. 上电初始化、CAN1 过滤器（组 3，`0x300/0x700`）与 JM 握手序列（`GET_STATUS` / `DISABLE` / `GET_FEEDBACK`）。
  2. CRSF 16 通道打包解包、CRC8 坏帧丢弃与 256 B DMA 环形缓冲区绕回读取。
  3. SA 拨杆锁定保护与摇杆死区（`0.08` 内车速保持 0）。
  4. 前进（CH3 上推）斜坡加速限制、稳态车体速度（`+1.0 m/s`）、ID 1~4 逻辑轮速与 `direction=-1` 负反馈符号校验。
  5. 右移（CH4 右推）坐标系转换（`vy = -1.0 m/s`）与四轮转向校验。
  6. 原地顺时针/逆时针旋转（CH2 右推/左推，`±180 deg/s`）与四轮转速校验。
  7. 平移+旋转复合超速时的等比例限幅（保持 45° 方向与旋转分量、轮速不超 `15 rad/s`）。
  8. ELRS 200 ms 断链关桥、重连恢复与 USART1 错误回调自动重启 DMA。
  9. 单台 JM 掉线/故障（`0x380`）触发全车关桥锁存、SA 锁定复位解除，以及全程电流不超 `1.0 A` 限幅。
- **仿真中复现的硬件边界**：若某台 JM 仅断 CAN 不断电，断线期间主机发出的 `DISABLE` 不会被该电机收到，且原生固件无指令超时；实车掉线测试需断电或等 JM 固件补齐超时后再测纯断 CAN。
