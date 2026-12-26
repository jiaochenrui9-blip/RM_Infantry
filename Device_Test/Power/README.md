# 功率计（STM32F103C8T6 + INA228）

挂在底盘 CAN1 上旁听：量母线功率，同时收四个轮子（YHorizon-JM，节点 1~4）的 Iq 指令和转速，按 INA228 的同一个时间窗平均后发一帧 `0x0F0`，给电脑拟合底盘功率模型。它不控制任何电机。

## 硬件

网表和原理图在 `原理图及接线网表/`（只在本机，不进 git）。

| 功能 | 引脚 / 网络 | 说明 |
|---|---|---|
| INA228 I2C | PB6 SCL / PB7 SDA | 400 kHz，板载 2.2 kΩ 上拉；地址 0x40（A0、A1 接地） |
| INA228 ALERT | PA3 | 开漏，板载 10 kΩ 上拉；下降沿 = 一个窗口转完 |
| LED1 | PA4 | 低电平亮 |
| CAN | PB8 RX / PB9 TX | 1 Mbps，SN65HVD230，接口 CN4（1 脚 CANL、2 脚 CANH） |
| SWD | PA13 / PA14 | CN5：1 SWDIO、2 SWCLK、3 GND、4 3.3 V |
| 时钟 | PD0 / PD1 | 8 MHz 陶瓷谐振器，SYSCLK 72 MHz |
| 功率回路 | VIN → R5 → VOUT | R5 = **2 mΩ** 5 W（原理图标的 1 mΩ 不对）；INA228 的 VBUS 接 VIN |

量程 ±81.92 A；R5 额定 5 W，持续电流约 50 A。

## 上车前要改的硬件

- **拆掉 R6**：板上直接焊着 120 Ω 终端。底盘 CAN1 本来是 60 Ω，挂上去会变成 40 Ω。
- **换 DCC2**：VIN 上的 4.7 µF 只有 25 V，24 V 电池加减速回灌会超，换 50 V 以上的。
- 功率回路只串四个轮子那一路，F405 和云台从它前面取电。

## 发出的帧

标准帧 `0x0F0`，高字节在前，约 58 帧/s。定义在 `App/meter_config.h`。

| 字节 | 内容 | 类型 | 分辨率 |
|---|---|---|---|
| 0~1 | 母线功率，往回送电为负 | int16 | 0.1 W |
| 2~3 | Σ I·ω | int16 | 0.05 A·rad/s |
| 4~5 | Σ I² | uint16 | 0.05 A² |
| 6~7 | Σ \|ω\| | uint16 | 0.01 rad/s |

I 是 F405 下给轮子的 Iq 指令，ω 是轮子回帧里的转速，Σ 是四个轮子各自在窗口里取平均后相加。四个轮子没有全程出力时只发前 2 字节。

## 代码

- `App/robot.c`：收 CAN、按 ALERT 分窗、发帧、LED。
- `App/ina228.c`：INA228 配置和读数。
- `App/meter_config.h`：分流电阻、ADC 时间、帧 ID 和分辨率。

INA228 每个窗口 17.28 ms（母线电压和分流压差各 540 µs、平均 16 次）。功率在单片机里用这个窗口的平均电压 × 平均电流算，带方向。超过 100 ms 没有 ALERT 就重新配置 INA228。

## LED

- 约 1 Hz 闪：INA228 在出数，帧在发。
- 不闪：没出数（INA228 没应答，或 ALERT 不来）。

## 编译、烧录

CLion 打开本目录，用 `CMakePresets.json` 的 Debug 预设。烧录：

```powershell
openocd -f interface/cmsis-dap.cfg -c "transport select swd" -f target/stm32f1x.cfg -c "program C:/Project/RM_Infantry/Device_Test/Power/build/Debug/Power.elf verify reset exit"
```

改了引脚或时钟要在 `Power.ioc` 里改，用 CubeMX 重新生成。

## 上板检查

调试器里看 `robot.c` 的静态变量：

| 变量 | 应该是 |
|---|---|
| `meter_window_count` | 每秒涨约 58 |
| `meter_voltage_v` | 和万用表量的 VIN 一致 |
| `meter_current_a` | 空载接近 0；接负载和串联电流表一致，正值是 VIN 流向 VOUT |
| `meter_wheels[n].replies` | 挂上底盘总线、轮子出力时在 0~9 之间跳；一直是 0 说明没收到指令和回帧 |

## 手册

- [INA228](https://www.ti.com/lit/ds/symlink/ina228.pdf)：7.3 节测量与转换，7.6 节寄存器。
