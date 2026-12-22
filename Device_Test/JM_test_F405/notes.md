# JM_test_F405 笔记（JM 单电机测试，F405 板）

> `Device_Test/JM_test`（C 板版）的 F405 板并列工程：测试逻辑（`App/robot.c`）、驱动（`Shared/Devices/JM`）、读数脚本（`tools/jm_watch.py`）和上板测试步骤与 C 板版一致，只把底层芯片与外设引脚切到 F405 板。完整协议细节、故障位与测试步骤见 `../JM_test/notes.md` 和根目录 `notes.md`。
> 最后更新：2026-12-19 新增平顺性 / 顿挫诊断脚本 `tools/jm_smoothness.py`（不改固件，默认节点 4，经 OpenOCD 批量读写完成正转、反转、双倍 Ki 三段低速恒速采样，存 CSV 并输出阶次频谱与 4 合 1 PNG 诊断图），合成数据离线自测通过，待上板实测。2026-12-18 首次上板通过：F405 CAN1 零错误、节点 4 状态正常（RUNNING、故障/警告 0、24.90 V、25.8 ℃、DISABLE ACK 正常），随后底盘电机均通过本工程测完。同日新建独立工程 `Device_Test/JM_test_F405`，ARM Debug 编译 0 警告（FLASH 12592 B，RAM 1920 B）。

## 当前状态

- 2026-12-18 建：从 `Device_Test/JM_test` 独立复制，底层按 F405 第二版板子重新用 `.ioc` + CubeMX 生成，保留 `Device_Test/JM_test` 供 C 板使用。
- ARM Debug 编译 0 警告：FLASH 12592 B（text 12580 + data 12）、RAM 1920 B（data 12 + bss 1908）。输出 `build/Debug/JM_test_F405.elf`。
- `tools/jm_watch.py` 默认 ELF 已指向 `build/Debug/JM_test_F405.elf`，全部 11 个监控变量的大小和布局经 `find_symbols` 核对通过；位置显示已改为回绕到 `[-180°, +180°)` 的角度 `pos_deg`（`--once` 同时保留原始多圈 `position_rad`）。
- 上电默认测节点 4（`JM_TEST_NODE_ID = 4U`），无需重烧即可经 `set id <1..63>` 切换节点号。

## 和 C 板版（JM_test）的差别

| 项 | C 板版（`Device_Test/JM_test`） | 这里（`Device_Test/JM_test_F405`） |
|---|---|---|
| 芯片、晶振 | STM32F407IGH6，HSE 12 MHz，PLLM 6 | STM32F405RGT6（LQFP64），HSE 8 MHz，PLLM 4、PLLN 168、PLLP /2、PLLQ 7（SYSCLK 168 MHz / APB1 42 MHz / APB2 84 MHz） |
| CAN1 引脚 | PD0 (RX) / PD1 (TX) | PB8 (RX) / PB9 (TX)，1 Mbps（分频 3、BS1 9TQ、BS2 4TQ，ABOM / NART 开启，RX0 优先级 0） |
| CAN1 收发器 STB | 无 | `PC1`（标签 `CAN1_STB`），在 `MX_GPIO_Init()` 中配置为推挽输出并拉低（`GPIO_PIN_RESET`），使 TJA1044 进入正常模式；初始化顺序在 `MX_CAN1_Init()` 之前 |
| 供电 | 24 V 或 USB（供 CAN 收发器 5 V） | 只能接 24 V（USB VBUS 未接，只接 DAPLink 时 CAN 收发器无 5 V） |
| 其余 | `App/robot.c`、`Shared/Devices/JM`、`CAN1->ESR`（`0x40006418`） | 完全一致 |

## 工程是怎么建的（2026-12-18）

1. 编写 `JM_test_F405.ioc`（参照 `Gimbal/Gimbal_F405_JM/Gimbal_F405_JM.ioc` 与 `Device_Test/JM_test/JM_test.ioc`）：
   - 开启 `RCC`（HSE 外部晶振 8 MHz，注意需设置 `RCC.PLLSourceVirtual=RCC_PLLSOURCE_HSE`，未开 USB 时缺这项会被 CubeMX 回落到 HSI）、`SYS`（SWD + SysTick）、`CAN1`（PB8/PB9，1 Mbps，ABOM + NART，RX0 中断优先级 0）、`PC1` 输出拉低（`CAN1_STB`）。
   - `LibraryCopy=1`（只拷用到的 HAL 驱动），工具链 `CMake`，固件包 `STM32Cube FW_F4 V1.28.3`。
2. STM32CubeMX 6.15.0 命令行无界面模式生成 `Core/`、`Drivers/`、`cmake/`、启动文件与链接脚本。
3. `Core/Src/main.c` 仅在 USER CODE 段加入 `#include "robot.h"`、`Robot_Init()`、`Robot_Loop()`；`CMakeLists.txt` 接入 `App/robot.c` 与 `../../Shared` 下的 `jm.c`、`can_bus.c`、`user_math.c`。
4. OpenOCD 配置沿用 `D:\OpenOCD_Config\DAPLink\stm32f4.cfg`（内部引用 `target/stm32f4x.cfg`，覆盖了 `reset-init`）。

## 怎么读写

烧录 `build/Debug/JM_test_F405.elf` 后（CLion 烧录或 OpenOCD 烧录），在任意目录下运行绝对路径命令：

```powershell
# 单次读取全部状态（确认节点 4 在线、状态帧、模式、母线电压、CAN 错误计数）
python C:/Project/RM_Infantry/Device_Test/JM_test_F405/tools/jm_watch.py --once

# 持续监视与交互（支持直接输入 info、config、set current 0.1、set enable 1、iq、clear、stop 等）
python C:/Project/RM_Infantry/Device_Test/JM_test_F405/tools/jm_watch.py

# 平顺性 / 顿挫自动诊断（默认节点 4，不改固件；自动跑正转、反转、2×Ki 三段，保存 CSV 与 4 合 1 诊断图到 logs/）
python C:/Project/RM_Infantry/Device_Test/JM_test_F405/tools/jm_smoothness.py

# 离线复查已有 CSV 并重新出图
python C:/Project/RM_Infantry/Device_Test/JM_test_F405/tools/jm_smoothness.py --analyze <CSV绝对路径>
```

## 上板注意

- F405 板只能由 24 V 供电；仅接 DAPLink 时 CAN 收发器没有 5 V，`HAL_CAN_Start` 可能因 RXD 电平异常超时进 `Error_Handler`（或 CAN 报显性位错误 / BUS-OFF）。
- 如果这块新打 F405 板的 CAN1 收发器（U3）未焊通，也会在 `JM_Manager_Start` 的 `HAL_CAN_Start` 超时进 `Error_Handler`（见 `Gimbal/Gimbal_F405_JM/notes.md` 2026-12-18 记录）。
- 1.8 固件有 50 ms 指令租约，断发超过 50 ms 会闩锁 bit7 故障，用 `clear` 清除；1.6 固件无指令超时，停板子前先 `set enable 0`。

## 上板记录

### 2026-12-18 首次上板（节点 4）：CAN1 通信与状态帧正常

- 烧录 `build/Debug/JM_test_F405.elf` 后运行 `jm_watch.py --once`：
  - `HAL tick` 43389 ms；`CAN1 TEC 0、REC 0、LEC 无错误`（F405 CAN1、1 Mbps 时序、`PC1` `CAN1_STB` 拉低均正常）。
  - 节点 4 在线（反馈 4 ms 前，状态帧 53 ms 前），`RUNNING(2)`，故障 `0x0000`，警告 `0x00`。
  - 运控外环 + 电流内环（直接 Iq 可用），母线 `24.90 V`，板温 `25.8 ℃`（NTC 有效），`position_rad -0.3717 (-21.30°)`。
  - 收帧记录 1 帧：`0x284`（节点 4 `DISABLE` ACK，Sequence 1，OK）。
- 后续底盘各电机已用本工程全部测完，表现正常（单台起转电流、固件版本等细项未另行记录）。

### 2026-12-19 节点 4（带轮架空）平顺性 / 顿挫实测（`jm_smoothness.py`）

- 数据文件：`logs/jm_smooth_id4_20261219_114139.csv` / `.png`（三段共 12057 点，实测采样率 313 Hz，CAN 反馈间隔中位数 3.0 ms、最大 6.0 ms，零丢帧）。
- 稳态指标（目标 `±1.00 rad/s`，稳态 1.70 圈）：
  - 起转估算 `0.415 A`（首次）/ `0.239 ~ 0.284 A`（转开后）；稳态动摩擦正向 `+0.221 A`、反向 `-0.220 A`（差 `0.001 A`，高度对称）。
  - 电流波动 `std = 0.007 A`（`fwd_base` / `rev_base`）、`0.009 A`（`fwd_2ki`），峰峰值约 `0.039 ~ 0.044 A`；差分速度 `std = 0.043 ~ 0.045 rad/s`（约 4.3% ~ 4.5%）。
  - 变 `Ki` 对比：主峰 `2.47 Hz → 2.48 Hz`（频率比 `1.00`），无静摩擦粘滑振荡。
- 阶次特征：
  - 输出轴 `1x / 2x` 仅 `0.001 ~ 0.003 A`，行星减速器输出级与轮子无明显偏心或卡滞。
  - 残余微弱波动精准集中在电机轴整倍谐波 `1x (7.78x) ~ 6x (46.41x)`，最大幅值仅 `0.003 ~ 0.007 A`（对应表观速度波动 `0.017 ~ 0.038 rad/s`，折合主 MT6701 非线性误差约 `0.3° ~ 0.5°` 电机轴）；正反转在电机轴 `0~360°` 存在近似反相成分，符合主 MT6701 轻微偏心/气隙非线性的表现，但幅值很小，底盘使用完全正常。

### 2026-12-19 pitch 电机（双编码器）手扳行程与传动比检查

- 经 `jm_watch.py`（`pos_deg` 回绕 `[-180°, +180°)`）手扳 pitch 两端机械限位：最低约 `-34°`、最高约 `-6.8°`（总行程约 `27.2°`），多轮来回端位偏差约 `0.几度`（属行星齿隙、四连杆间隙及限位弹性形变，无跳圈）。
- 临时编译并烧录不恒温版 `Gimbal_F405_JM.elf`（`TIM3_CCR3 = 0`，原仓库 `ins_config.h` 未改），配合 `tools/pitch_ratio_watch.py` 核对传动比：
  - 实测接在 pitch 轴上的电机节点号为 `1`（在线，CAN1 零错误，当前 `pos_deg = -33.76°` 对应最低端）。
  - 板载 `ATTITUDE_DATA.pitch_deg`（绕 +y 向下为正，`ins.c` 对外取负为抬头正）从 `-8.75°`（抬头 `ins_feedback.pitch_deg ≈ +8.8°`）变到 `+16.10°`（低头 `-16.1°`），炮管实测总摆角 `24.8°`，对照电机端 `27.0°`，**传动比约 `0.92:1`**（接近 1:1，与旧四连杆 `0.85~0.95` 一致）。
  - 抬头方向（`-33.8° → -6.8°`）电机 `position_rad` 变大；当前抬头仅 `~8.8°`、低头 `~16.1°`，总行程偏小，待查机械限位或连杆结构。
- 同日稍后在 `JM_test_F405` 下查询节点 `2`：`GET_DEVICE_INFO` 返回固件 `1.8`、能力 `0xFB`（`bit0 = 1`，**已开启第二编码器**），状态 `RUNNING`、故障 `0x0000`、警告 `0x00`（多圈已建立，在线），母线 `24.97 V`、板温 `26.2 ℃`；`config` 减速比 `7.75`、`Kt 0.105`、电流上限 `20 A`、带宽 `456 Hz`、支持直接 Iq。
