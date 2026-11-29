# Tuner_Computer 无线调参上位机笔记

> 用法、界面、STM32 端约定都在 README.md，这里记进度和注意事项。

## 当前进度（2026-11-26，v2.0.0）

- 上位机推翻重写：Python 本地服务（只依赖 pyserial）+ 网页界面，用 Edge 的应用模式开成独立窗口，关窗口程序退出。第一版的 Tkinter 界面（app.py、oscilloscope.py、transport.py、params_def.py）删了。
- 只改了上位机：两块 ESP32 的固件、`firmware/common/rm_tuner_protocol.h`、STM32 工程都没动，收发的帧和第一版逐字节一样。
- 模块：`protocol.py` 帧和 CRC（查表），拆帧出错后从下一个字节重新找帧头（第一版会把紧跟在假 SOF 后面的真帧吞掉）；`params.py` 参数表、波形组、激励对象，config 头的值运行时从工程源码读，不再在 Python 里抄一份；`link.py` 串口收发、心跳 RTT、写参数等车端回应（200 ms 重发，最多 3 次）、急停 60 ms 连发直到应答、按车端时间戳算丢帧；`sim.py` 离线仿真车；`server.py` HTTP + WebSocket、波形 60 Hz 打包成二进制推给界面、振荡保护；`web/` 界面（示波器 `scope.js`、响应分析 `metrics.js`）。
- `dist/RM-Tuner.exe` 重新打包（9.8 MB），界面文件和 4 个 config 头的快照打在里面。

## 2026-11-28 急停改成 ESTOP 0x0002

- 命令码和 RM-Link 合成一张表（见 ESP-NOW/notes.md），急停从 `SYS_CTRL` action 4 换成 `ESTOP 0x0002`（`u8 active, u8 reason`，和 RM-Link 同一布局）：头文件三份同步加 `RMT_CMD_ESTOP`、`rmt_estop_t`，删 `RMT_SYS_EMERGENCY_STOP`；`protocol.py`、`link.py` 的 `estop()`、`sim.py` 跟着改；README「车端约定」改了。
- 测试加了一项：心跳、急停、链路状态的命令码和长度和 `Upper_Computer/firmware/common/rm_link_protocol.h` 对照；端到端测试加了解除急停。`python tests/test_tuner.py` 13 项过；头文件 gcc -Wall -Wextra 0 警告。
- `dist/RM-Tuner.exe` 没重新打包，里面还是发 SYS_CTRL 4 的旧版，要跑 `build_exe.bat` 重打。车载 ESP32 演示固件本来就不处理急停，没动。

## 2026-11-29 更换上位机图标并重新打包

- 新增多分辨率透明圆角图标 `tuner/web/favicon.ico`（256/128/64/48/32/16），`build_exe.bat` 增加 `--icon "tuner\web\favicon.ico"`，`tuner/web/index.html` 的 `<link rel="icon">` 同步指向 `favicon.ico`。
- 重新打包 `dist/RM-Tuner.exe`（同时包含 2026-11-28 的 `ESTOP 0x0002` 改动）。

## 已验证（都在电脑上，没接 ESP32 和车）

- `python tests/test_tuner.py` 12 项过，`node --test tests/test_metrics.mjs` 5 项过。
- 浏览器里连离线仿真：500 Hz 波形；yaw 10° 阶跃斜坡用时 198 ms（100°/s、1000°/s² 的梯形算出来是 200 ms），超调 0.87°；pitch 5° 阶跃；3 Hz、10° 正弦增益 0.733、相位 −113°（这个幅值超过斜坡限速，测到的主要是斜坡，界面会提示）；yaw 速度环 Kp 改成 0.03 后一次阶跃触发振荡保护（800 ms 换向 5 次），横幅给出最近的修改并能撤回；解除急停要确认；和 config.h 对比生成的 `#define` 列位置、后缀和原行一致；深浅色；1366×768。
- 性能：示波器每帧绘制约 1 ms（8 通道、每通道 5000 点，min/max 抽点）；后台进程跑仿真（1 kHz）加 500 Hz 波形约占一个核的 11%，内存 33 MB。
- exe：放在 `dist/` 里运行能读到工程源码的 config 头；双击后开 Edge 应用窗口，最后一个页面断开约 4 s 后程序退出。

## 没验证 / 下一步

- 接真的发射端 ESP32：打开串口时 DTR / RTS 设成无效能不能避免 DevKit 复位；链路状态、RSSI 显示。
- STM32 端（C 板云台 + 发射、F405 底盘）的协议处理还没写，按 README「车端要照着实现的约定」做。
- ESP-NOW 默认 1 Mbps 速率下一秒能发多少帧要实测。波形一帧一个采样，频率上不去就得在协议里加一帧多个采样（要改固件，这一版没做）。
- 车载 ESP32 透传模式下会替 STM32 回心跳（state 0）；默认 `PEER_MAC` 是广播，没有 MAC 层应答和重传。上位机已经绕开（「主控」状态看数据帧、应用层重发），固件要不要改以后再定。

## 这一版定下的约定（STM32 端照做）

- 波形组 0~4 各 8 个通道的顺序（README 表格），通道 0 指令、1 实际值。
- 改 Ki 时误差积分乘 Ki旧 / Ki新，Ki旧为 0 时清零（`PID.c` 存的是误差积分，输出时才乘 Ki）。
- 激励在当前指令上叠加，阶跃保持 `duration_ms` 后回原值；急停中拒绝激励（`READONLY`）。
- 急停：2026-11-28 从 `SYS_CTRL` action 4 改成独立的 `ESTOP 0x0002`（和 RM-Link 共用），active 1 进入急停（无力并锁住），0 解除（目标从当前位置开始）。
- 心跳 state：0 正常、2 无力。

## 注意事项

- 仿真车只用来看界面和趋势：控制律照搬固件，被控对象是凑的——yaw 两惯量（电机 0.004、炮头 0.018 kg·m²，共振 7 Hz，ζ 0.3），pitch 两惯量加 0.6° 间隙和 0.40 A 重力（10 Hz，ζ 0.2）。IMU 隔着软连接反馈，ζ ≤ 0.25 时 yaw 不管 Kp 多小都振、ζ ≥ 0.3 又很难振，这组数是为了让 config 里的增益稳、yaw 0.02 / pitch 0.013 振凑出来的，数值不代表真车。
- 正弦测云台时，峰值速度 2πfA 或峰值加速度 (2πf)²A 超过斜坡上限，指令会被削成三角波。
- 页面断线后每秒自动重连同一个端口：只要还有页面开着（包括调试用的浏览器标签），程序就不会退出。
- 根目录 notes.md 里 2026-11-26 关于 Tuner_Computer 的那条还是第一版的描述（写的 59 项），这次没动根目录。
