# Gimbal_test_JM 笔记（云台测试工程，JM 版）

> 和 `Gimbal_test_RS05` 并列：同一套云台代码，两个云台电机换成 YHorizon-JM 驱动板（原生协议、直接给 Iq，驱动 `Shared/Devices/JM`），本体是 RS02 + 7.75:1 行星。不一样的地方记在这里（参数全部在这台车上重调过，模式 2 下 pitch 用编码器，pitch 多了摩擦前馈），IMU、发射、上位机指令的进度和已知问题看 `Gimbal_test_RS05/notes.md`。
> JM 的协议、固件、实测见根目录 notes 最后 JM 那节；单电机测试用 `Device_Test/JM_test`。跨模块约定见 `RM_Infantry/notes.md`。
> 最后更新：2026-12-22 加在线调参 `App/tuner`，用上位机 RM-Tuner 经两块 ESP32 改云台参数、看波形、发激励；ARM Debug 0 警告，电脑上和 RM-Tuner 的收发代码对打过；已烧，当晚在车上使能调了约十分钟没发现问题，保护和 2° 阶跃（上板步骤第 3、4 步）还没有记录，见「在线调参」。2026-12-21 晚间 放开云台斜坡限速与修正发射方向并编译：`gimbal_config.h` 调整 `GIMBAL_RAMP_DEG_PER_MS 0.1 -> 0.35`（`350 °/s`）、`GIMBAL_SPEED_LIMIT_DPS 200 -> 450`、`GIMBAL_RAMP_ACCEL_DPS2 1000 -> 1800`、`GIMBAL_CURRENT_LIMIT 1.2 -> 2.0 A`；`shoot_config.h` 按 `DJI_Motor_Driver` 实测改方向为摩擦轮 ID1 `-1` / ID2 `1`、拨弹盘 ID3 `-1`；RM-Link `app.js` 同步 `PITCH_MIN/MAX = -13.9 / +2.7` 并加 `YAW_LEAD_MAX = 60°` 超前限幅。此前二次调参收尾并切回 `robot_cmd`（接 ESP32 / RM-Link）：① pitch 零点修正 `+3.1°`（`GIMBAL_PITCH_ZERO_RAD` `-0.3398 -> -0.2857 rad`，实测 `imu_p = -0.11°` 时编码器 `0.00°`），软限位同步平移为 `-13.9° ~ +2.7°`；② 解决 pitch 上限附近 4 秒周期 `1.7°` 粘滑跳动，固化双轴参数：yaw `ANGLE_KP 10 / SPEED_KP 0.015 / SPEED_KI 0.14 / J 0.014`（此前 `12 / 0.022 / 0.18` 在上车 RM-Link 实测出现 yaw 停稳持续高频抖动，回调后保留裕度），pitch `ANGLE_KP 14 / SPEED_KP 0.020 / SPEED_KI 0.25 / J 0`、`FRICTION_FF 0.12 A / BAND 50 °/s`（`-2° / +2° / -6° / +6°` 超调 `0.00° ~ 0.01°`、稳态误差 `≤ ±0.009°`、零顶限幅；`±2° / 0.5 Hz` 正弦 RMS `0.294°`；上限 `+2.5°` 连停 8 秒波动仅 `0.017°`）；③ `Shared/Devices/JM/jm.c` 已补 1.8 指令超时故障（`0x0080`）在关桥不出力时自动发 `CLEAR_FAULT`（`0x04`）清除；④ `CMakeLists.txt` 与 `robot.c` 切回 `robot_cmd`，ARM Debug 0 警告，待烧录上车测 RM-Link。2026-12-21 后来 指令源从调参用的 `test_cmd` 切回 `robot_cmd`（`CMakeLists.txt`、`robot.c`），接 RM-Link；RM-Link 同时按本工程改成 v1.1（见 `PC/Upper_Computer/notes.md`）。连同下一条删特判，ARM Debug 0 警告，FLASH 75092 B、RAM 12072 B，没烧；`tools/` 的脚本要 `gimbal_test`，现在用不了（「当前状态」）。2026-12-21 去掉 `gimbal.c` 中顶软限位清 `ramp_dps` 分支（pitch 现两个模式均走编码器、`offset` 恒为 0，yaw 不限位，该分支已无用），ARM Debug 0 警告。2026-12-21 最后 调参收尾：现在 `gimbal_config.h` 里的就是调好、要用的参数，模式 2 定为 yaw 用 IMU、pitch 用编码器（3v3 场地平、没有坡），小陀螺等都测过（「当前状态」）。CLion 13:50 编的 ELF 比所有源文件都新，`%TEMP%` 里重编的 .bin 和它逐字节相同（DAPLink 没插，没读板子）。`gimbal_config.h`、`gimbal.c`、`gimbal.h` 里还按“模式 2 下 pitch 用 IMU”“起手初值、上车重调”写的注释改了，重编 .bin 不变，不用重烧；本文件「当前状态」「和 RS05 版的差别」重写，「要知道的」「标定记录」按现状补了几句。2026-12-21 模式 2 下 pitch 改用编码器闭环后实测收尾并固化参数：`gimbal_config.h` 已 `save` 为 yaw `10 / 0.015 / 0.12`（J `0.02`）、pitch `10 / 0.018 / 0.25`（J `0`，重力 `0.43 A`，摩擦 `0.22 A / band 30 °/s`，限幅 `1.2 A`），`20261221_132929_pitch_2_6.csv` 实测 `-2° / -6°` 91 / 142 ms 稳定、稳态误差 `< 0.004°`、零卡顿，`+6°` 137 ms 到位、超调 `0.059°`（峰值 `1.19 A` 擦 1.2 A 限幅 7 ms）；ARM Debug 0 警告。2026-12-21 模式 2 改为「yaw 用 IMU + pitch 用编码器」：`gimbal.c` 中 `GIMBAL_MODE_IMU` 的 pitch 反馈与模式切换目标同步改用 `gimbal_pitch.angle_deg / rate_dps`（避开传动主路 15 Hz 非同位弹性，3v3 平地无坡适用），`gimbal_test_cmd.c` 与 `robot_cmd.c` 同步改用 `pitch_rel_deg` 防止切模式与上位机目标跳变；ARM Debug 0 警告，待烧录后直接在模式 2 重调 pitch 编码器增益并 `save`。2026-12-21 优化 pitch 摩擦前馈过渡带并修顶软限位假斜坡速度：`gimbal_config.h` 将 `GIMBAL_PITCH_FRICTION_BAND_DPS` 从 `5.0` 放宽到 `30.0 °/s`（减速最后 30 ms 平滑退完前馈，避免临停断崖撤力敲响 15 Hz 模态）；`gimbal.c` 在指令超出软限位且目标已停在限位边界时直接贴边并置 `ramp_dps = 0`，消除 IMU 噪声在顶限位时被 `/ dt` 放大触发摩擦前馈锯齿的问题；ARM Debug 0 警告，待重烧上板复测。2026-12-21 新增 pitch 纯开环摩擦前馈：`gimbal_config.h` 增加 `GIMBAL_PITCH_FRICTION_FF`（`0.22 A`，取实测动摩擦 `0.33 A` 约 67%）与 `GIMBAL_PITCH_FRICTION_BAND_DPS`（`5.0 °/s`），`gimbal.c` 按斜坡速度 `ramp_dps` 叠加到 pitch 电流（不引入反馈、不激发 15 Hz 弹性模态；填 0 即关），`tools/gimbal_watch.py` 的 `params` 同步列出该项；ARM Debug 0 警告，待烧录上板测模式 2。2026-12-20 上板测 pitch（改了 `tools/`、本文件和 `gimbal_config.h` 的 pitch 重力前馈 0.33 → 0.43，没编、没烧）：重力前馈实测 0.43 A（已写进 `gimbal_config.h`），动摩擦约 0.33 A，静摩擦比重力还大；源码里的 pitch 增益推不动静摩擦，一卡一窜，模式 1 下临时试速度环 0.015 / 0.15、角度环 8 好很多；估出 J 约 0.009，但没有摩擦前馈时加 J 会让往下的阶跃提前停住，先不加；模式 2 下同一组增益约 14 Hz 振荡；模式 1 下同时读编码器和 IMU 测到电机编码器到 C 板之间有约 15 Hz、阻尼很小的弹性模态（电机停住后 C 板还晃，陀螺仪积分峰峰 0.12~0.14°，没测到间隙；按加速段的滞后算，弹性不在 C 板的扎带，在传动主路上），增益已改回源码的值（「要知道的」）。`pid_step.py` 测 pitch 时每个采样都读 IMU，csv 加了 `imu_yaw_rate`、`imu_pitch_rate`。`pid_step.py`、`pitch_gravity.py` 动之前倒计时，动完停稳才打“可以动手”；`pitch_gravity.py` 加临时增益参数，只统计在动的采样。2026-12-20 补调参脚本（只改 `tools/`，固件没改）：`gimbal_watch.py` 加 `params` / `save`，`pid_step.py` 加多幅度汇总表、估 J、`--sine`、`--plot` / `plot`、`history`，三个测量脚本的数据挪到工程下的 `logs/`，`pitch_gravity.py` 加 `--plot`、测的时候 J 临时置 0；临时目录里的假 OpenOCD + 云台模型上测过，没上板。仿真里看到加速度前馈遇到一步一步变的目标会来回跳（见「要知道的」）。2026-12-20 按实装 RS02 本体（输出轴 `Kt ≈ 0.81 N·m/A`）修正参数并放开电流限幅：`gimbal.c` 的 `GIMBAL_KT_NM_PER_A` `1.84 -> 0.81`，`gimbal_config.h` 的 `GIMBAL_CURRENT_LIMIT` `0.36 -> 2.0 A`，速度环初值（yaw `0.011 / 0.10`、pitch `0.0042 / 0.042`）与 pitch 重力前馈（`0.33 A`）同步按 `0.67 / 0.81` 换算（先前 0.36 A 实测两轴全部顶死限幅推不动云台）；ARM Debug 0 警告，待重烧上板。2026-12-20 切到 DAPLink 调参模式：`CMakeLists.txt` 与 `App/robot.c` 暂时从 `robot_cmd` 切回 `test_cmd`（`gimbal_test_cmd` + `shoot_test_cmd`），并从 `Gimbal_test_RS05/tools/` 移植适配 JM（32 B `JM_Motor_t`、TIM10_CH1）的 4 个调参脚本：`gimbal_watch.py`（支持 `set/add` 读写）、`pid_step.py`、`pitch_gravity.py`、`yaw_friction.py`；ARM Debug 0 警告（FLASH 71948 B、RAM 11568 B），脚本符号与偏移离线核对通过，待烧录调参。2026-12-20 从 Gimbal_F405_JM 同步两项并补监控脚本：① `.ioc` 里 `DMA2_Stream3_IRQn`（SPI1_TX DMA）抢占优先级 5 → 4 并经 CubeMX 重生成 `Core/Src/dma.c`（避免 CAN 中断拖住后 SPI1 RX 先于 TX 回调导致 HAL_SPI 卡死在 BUSY_TX_RX）；② `gimbal_config.h` 同步实测中值（yaw `-0.3801 rad`、pitch `-0.3398 rad`）与 pitch 电机角软限位（`-10.8° ~ +5.8°`）；③ 从 F405 适配移植 `tools/gimbal_watch.py`（改默认 ELF 为 `Gimbal_test_JM.elf`、加热寄存器改为 `TIM10_CH1`）。保留 C 板专属 `ins_config.h`（加热 PID、安装矩阵待按 C 板实际装法核对）与 `ins.c` / `robot.c`（TIM10、PC5、PA9/PB7）。ARM Debug 全量编译 0 警告（FLASH 75032 B、RAM 12072 B），没烧。2026-12-20 方向改成 yaw -1、pitch 1（`gimbal_config.h`，与 Gimbal_F405_JM 同步），ARM Debug 0 警告（FLASH 75016 B、RAM 12072 B），没烧。2026-12-19 节点号改成 yaw 2、pitch 1（`gimbal_config.h`，和 F405 版 Gimbal_F405_JM 一起改），ARM Debug 全量编译 0 警告（FLASH 75016 B、RAM 12072 B；编的是工作区，`robot.c` 里有别的对话还没提交的 `Robot_ShouldRun` 拆分），没烧。2026-12-17 两台云台电机都是 RS02 本体，都换成了 1.8 双编码器，校准过，节点号设好了（yaw 1、pitch 2），上板前第 1、2 条按这个改了；本工程的参数还是照 WK4310H 算的，要按 RS02 改回来（根目录 notes 12-15）。代码没改。2026-12-14 后来 目录整理：本工程从 `Test_Module/Gimbal/Gimbal_test_JM` 挪到 `Gimbal/Gimbal_test_JM`，CMake 的 `SHARED_DIR` 改成 `../../Shared`；代码没改，`.bin` 和挪之前逐字节相同，不用重烧。文中还在用的路径改了，旧记录里的路径按根目录 notes「2026-12-14 仓库目录重新分类」那节的对照表找。2026-12-14 建：从 Gimbal_test_RS05 复制、换成 JM，ARM 0 警告；没上板、没做主机仿真。

## 当前状态

- 2026-12-21 在车上调好了，小陀螺等都测过。现在 `gimbal_config.h` 里的就是要用的参数，CLion 13:50 编的 ELF 就是这份源码（`%TEMP%` 里重编的 .bin 和它逐字节相同；板子上是不是这版没读，DAPLink 没插）；ARM Debug 0 警告，FLASH 72140 B、RAM 11568 B。之后切回了 `robot_cmd`、删了顶软限位的特判，13:50 那个 ELF 已经不是现在的源码：现在 FLASH 75092 B、RAM 12072 B，参数没变，没烧。没做主机仿真（HostTest_RS05 的电机模型是 RS05 的）。
  - 模式 2：yaw 用 IMU 的对地角和角速度；pitch 用编码器角和电机转速，和模式 1 是同一个环。
  - yaw：角度环 Kp 10，速度环 0.015 / 0.14，J 0.014，摩擦前馈 0（关）；`12 / 0.022 / 0.18` 在模式 2 IMU 环出现高频自激，回调至此留出相位裕度。
  - pitch：角度环 Kp 14，速度环 0.020 / 0.25，J 0；重力前馈 0.43 A，摩擦前馈 0.12 A（过渡带 50 °/s）；中值 `-0.2857 rad`，软限位 `-13.9° ~ +2.7°`。`-2° / +2° / -6° / +6°` 超调 `0.00° ~ 0.01°`、末误差 `≤ ±0.009°`、`+2.5°` 连停 8 秒波动 `0.017°`。
  - 电流限幅 2.0 A、角速度限幅 450 °/s、斜坡 350 °/s 和 1800 °/s²（12-21 晚间从 1.2 A、200、100、1000 放开；上面那些阶跃数据是放开以前测的，放开以后没再记）；`GIMBAL_KT_NM_PER_A` 0.81（RS02 + 7.75:1，只用在加速度前馈）。
  - IMU（`ins_config.h`）：加热 PI 0.1 / 0.01；安装矩阵是单位阵，没单独标过。旁证：模式 2 的 yaw 闭环和小陀螺正常（z 轴对）；12-20 模式 1 阶跃时 IMU pitch 和编码器同号、比值 1.00（y 轴对）。
- pitch 为什么用编码器：用 IMU 角速度做速度环反馈，增益一大就在传动里约 15 Hz 的弹性上自激（「要知道的」）；编码器在弹簧的电机这一头，不受它影响。代价是 pitch 稳的是相对底盘的角：中值是车在平地上标的，3v3 场地是平的、没有坡，底盘不倾斜时编码器角就是炮管对地的仰角；上坡或底盘前后倾时会差一个底盘倾角，要对地稳还得回到 IMU 闭环、先处理这段弹性。编码器角是电机角，软限位以内和 IMU 量的炮管角 1:1（12-20 6° 阶跃比值 1.00）。
- 指令源是 `robot_cmd`（12-21 从调参用的 `test_cmd` 切回来）：USART1 921600 收车端 ESP32 转来的 RM-Link 控制帧；100 ms 没收到控制帧、急停、没使能、IMU 无效、云台没进 IMU 模式（电机掉过线被锁住，要先给一次无力）时整车无力。模式 2 下上位机给的 pitch 目标、回给它的 `CAR_STATUS.gimbal_pitch` 都是编码器角。RM-Link 同时改成了 v1.1：只有无力 / 跟随 / 小陀螺 / 不跟随，pitch 目标限在本工程的软限位，车回“已使能”之前目标跟着车的实际角走（见 `PC/Upper_Computer/notes.md`）。
  - 上车先看「要知道的」加速度前馈那条：仿真里上位机这种一步一步变的目标会让 yaw 的加速度前馈来回跳，没上板验证。
  - `tools/` 的脚本都读写 `gimbal_test`（`gimbal_watch.py` 启动时找不到这个符号就退出），`pid_step.py --sine` 也是，现在的固件用不了。再调参先用 RM-Tuner（「在线调参」）；要用这些脚本才切回 `test_cmd`：`CMakeLists.txt` 源文件里 `App/robot_cmd/robot_cmd.c` 换回 `App/test_cmd/gimbal_test_cmd.c`、`App/test_cmd/shoot_test_cmd.c`，去掉 `App/tuner/tuner.c`、`pc_link.c`、`pc_link_dma.c` 三行和 include 目录 `App/tuner`，include 目录 `App/robot_cmd` 换回 `App/test_cmd`；`robot.c` 的 include 换回 `gimbal_test_cmd.h`、`shoot_test_cmd.h`，去掉 `usart.h`、`pc_link_dma.h`、`tuner.h`、`PcLink_DMA_Start` 那段、`Tuner_Update`、`Tuner_SendWave` 和 `shoot_fb`，`Shoot_GetFeedback` + `RobotCmd_Update` 换回 `GimbalTestCmd_Update(now, &gimbal_fb, &gimbal_cmd, &chassis_cmd)` 和 `ShootTestCmd_Update(&shoot_cmd)`。
- 还没做的：
  1. 指令超时：JM 固件 1.8 自带 50 ms 指令租约，超时闩锁 `0x0080`；`Shared/Devices/JM/jm.c` 已补在 `enable == 0 && driving == 0` 且仅报 `0x0080` 时借 100 ms 问状态周期自动发 `CLEAR_FAULT`（`0x04`）清除，其余硬件故障仍闩锁。
  2. F405 版 `Gimbal_F405_JM` 没跟着改：`gimbal.c`、`gimbal.h` 是 12-14 从本工程复制的那版（Kt 1.84、模式 2 下 pitch 用 IMU、没有 pitch 摩擦前馈），`gimbal_config.h` 的增益、前馈、限幅还是按 WK4310H 换算的数；指令源是 `robot_cmd`，`robot_cmd.c` 回的 `gimbal_pitch` 还是 IMU 角。云台板换成 F405 时要跟过去：`gimbal.c`、`gimbal.h` 和板子无关，整个拷；`gimbal_config.h` 照这里改数（节点号、方向、中值、限位 F405 那边 12-19、12-20 已经跟着改了）；`robot_cmd.c` 改那一行。在线调参也没有，要的话 `App/tuner` 整个拷，`robot.c` 加两处调用，`robot_cmd.c` 的心跳 state 改成看 `gimbal_fb->mode`，CMake 加源文件和 include 目录。
  3. pitch 改用编码器以后有几处代码不起作用了，删了要重编、重烧、再测，先没动：`GimbalFeedback_t.pitch_imu_deg` 只写不读；`Gimbal_UpdateMode` 里两个分支给 pitch 的目标一样，切 ENCODER ↔ IMU 时清 pitch 角度环的理由（坐标系变了）也没了（角度环 Ki、Kd 是 0，清不清输出一样）。`Gimbal_AxisControl` 里“指令超出软限位、目标停在限位边界”那段特判 12-21 已经删了（见开头）。
- `tools/`（2026-12-20 从 `Gimbal_test_RS05/tools/` 适配移植，按 32 B `JM_Motor_t` 与 C 板 `TIM10_CH1` 调整偏移和默认限位；同一天补了下面“补”后面的功能）。用法写在每个脚本开头。测出来的数据都在工程下的 `logs/`（还没进 `.gitignore`）：
  - `tools/gimbal_watch.py`：实时读数 + 交互写 `gimbal_test`（`set mode / yaw / pitch / chassis`、`add yaw / pitch`）和在线改 PID / 惯量（`set speed_kp / speed_ki / angle_kp / inertia` 及 `pitch_*`）。补：`params` 列两个轴能在线改的 4 个量（板子上的值对照 `gimbal_config.h`，不一样的标 *），再列只在源码里的前馈、斜坡，以及板子上和源码对不上的限幅 / 方向 / 中值 / 限位 / 节点号（说明板子上不是现在的源码编的）；`save` 把不一样的写回 `gimbal_config.h`（输入 y 才写，只换 `#define` 后面的数，注释的起始列、换行符不动）。两个在一直读的窗口里也能输入。
  - `tools/pid_step.py`：阶跃响应测试与在线改增益（自带饱和/振荡保护：改了增益先改回，还在动再切模式 0）。补：一次几个幅度（`yaw 2 10 --repeat 2`），最后一张汇总表；从加速段、减速段的电流差估 J（按 `GIMBAL_KT_NM_PER_A` 算，就是加速度前馈该填的数；阶跃 4° 以上、窗口里没顶限幅才算），`--inertia` 在线改 J；`--sine 幅值 频率` 跟正弦（电脑写目标，出幅值比、落后几毫秒、跟踪误差 RMS、“前馈那份”的标准差）；`--plot` 和 `plot [csv]` 画角度、角速度、电流三张图（png 和 csv 同名）；`history` 按次列出各组参数的结果。逐采样的 csv 在 `logs/pid_step/`，每段一行的汇总在 `logs/pid_step_log.csv`。再补（和 `pitch_gravity.py` 一样）：动之前打“停，别碰”、倒计时 3 s（这时还没写板子，Ctrl+C 直接退），改增益放在倒计时后面；动完等这个轴停在目标上（斜坡走完、0.5° 以内超过 200 ms，最多等 3 s）才打“可以动手”，没停住就打差多少度、先别碰（静摩擦大时会停在半路，积分攒够了还会自己动）。
  - `tools/pitch_gravity.py`：模式 1 下匀速上下扫测 pitch 重力前馈（默认 `-9.5° ~ +4.5°`，适配当前软限位 `-10.8° ~ +5.8°`）。补：csv 在 `logs/pitch_gravity/`，`--plot` 画电流对角度；测的时候 pitch 的 J 临时改成 0，测完改回（原因见「要知道的」加速度前馈那条：J 0.012 时仿真里电流分成相隔约 0.26 A 的几层，重力拟合差到残差 0.09 A）。再补：`--speed-kp / --speed-ki / --angle-kp` 只在这次测量里用（测完、出事、Ctrl+C 都改回）；只统计在动的采样（最近 50 ms 朝扫描方向走了扫描速度一半以上，csv 的 `moving` 列），每一趟打在动的比例、最多落后指令多少度、最长卡住多久，在动的不到 70% 时提示结果不可信。上板用 `--speed 6 或 10 --speed-kp 0.015 --speed-ki 0.15 --angle-kp 8` 测出来的。
  - `tools/yaw_friction.py`：模式 1 下匀速正反转测 yaw 摩擦前馈与 `fit` 拟合。结果改存 `logs/yaw_friction.csv`。
  - 单电机扫描/清故障仍用 `Device_Test/JM_test/tools/jm_watch.py`。
  - 补完的离线测：临时目录里写了假 OpenOCD + 云台模型（控制律照抄 `gimbal.c`、`PID.c`、`gimbal_test_cmd.c`；对象有 J、库仑 + 静摩擦、粘滞、pitch 重力，电流晚 1 ms 生效，转速按 0.1 rad/s 量化，每次读的延时按 DAPLink 实测），没放进仓库。结果：阶跃估的 J 0.0201（模型 0.02）；pitch 重力 0.399 A、摩擦 0.122 A（模型 0.4、0.1225）；yaw 摩擦 0.283 A（模型 0.28）；保护两条路（改了增益：改回 → 还在动 → 切模式 0；没改：直接切模式 0）都走到了；`save` 只改了数字。没上板。

## 在线调参（`App/tuner`，2026-12-22；在车上用过，第 3、4 步没有记录）

上位机 RM-Tuner 经 `Wireless/ESP-NOW` 那一对板子接 USART1，和 RM-Link 用同一对，ESP32 不用重烧。界面和协议见 `PC/Tuner_Computer/README.md`，命令码见 `Wireless/ESP-NOW/notes.md`。

### 怎么接的

- `pc_link.c` 收到 0x0401、0x0402、0x0405、0x0406 只排队（8 个），`App/tuner` 每周期取完。急停还是 `pc_link` 自己锁，心跳、急停应答还是 `robot_cmd` 回。
- `robot.c`：`Tuner_Update` 放在 `RobotCmd_Update` 和 `Gimbal_SetCmd` 之间，使能着就把云台的指令换成自己的；底盘、发射的指令不碰，调参时没有 RM-Link 的控制帧，它们一直无力。`Tuner_SendWave` 放在最后，CAN 发完以后。
- 使能（`SYS_CTRL` action 5）：停在使能那一刻的角上（炮管垂在软限位外面就停在限位上），激励加在这个角上。下面任何一条成立就退回无力，条件没了也不自己恢复：急停锁着；500 ms 没收到 RM-Tuner 的帧；RM-Link 的控制帧来了；电机不在线；IMU 模式下 IMU 失效。后两条 `Gimbal_UpdateMode` 会锁 `gimbal_fault`，这边一退出就给了无力，正好解开。
- 参数：`gimbal.c` 末尾的 `gimbal_params`，31 个，每个带默认值、范围、能不能在闭环时改。改的就是控制算法在用的那一份；只在内存里，复位就回到 `gimbal_config.h`，调好以后用 RM-Tuner 生成 `#define` 贴回去。
  - 电流、角速度限幅两个轴共用一个参数，表里指的是 yaw 那份 `outMax`，`Gimbal_SyncLimits` 抄到 pitch、`outMin` 和积分限幅。
  - 中值、软限位只许无力时改：中值一改反馈角就跳，软限位一改目标会被直接拉回去，都不经过斜坡。
  - 改 Ki 时误差积分乘 Ki旧 / Ki新，I 项不跳（`PID.c` 存的是误差积分，输出时才乘 Ki）。
  - 在线改 yaw 中值只有 C 板知道。F405 底盘用的是编译进去的 `gimbal_config.h`，要贴回去、两块板都重烧。
- 波形：每 2 个周期采一个点，5 个点一帧（177 B），每秒约 100 帧。通道定义在 `gimbal.h` 的 `Gimbal_GetWave`。空口丢帧多就把 `TUNER_WAVE_PERIOD` 改成 4（250 Hz），上位机不用改。
- 发送缓冲：`pc_link_dma` 从一块 64 B 改成两块 512 B 轮流。一帧波形在串口上要发 1.9 ms，原来“上一次没发完就丢”会把这期间的心跳、应答、参数值丢掉，现在攒着等它发完一起发。
- 读全部参数每 5 个周期才发一个：车端 ESP32 一帧装一个空口包，没有发送队列，一口气给它几十帧发不下。

### 占用和耗时

- FLASH 75208 → 80296 B，RAM 12072 → 13440 B（ARM Debug，0 警告）。
- 每 10 个周期要打包一帧波形，按位算 175 B 的 CRC16，估约 0.17 ms，没量过。在 CAN 发完以后，不推迟控制；RS05 版量过 `Robot_Loop` 一圈约 59 µs、CPU 空转 90% 以上，一个周期里放得下。

### 电脑上验过的

- 新旧 `gimbal.c` 喂同样的随机输入 300 万个周期（约 161 万个在闭环），电流、反馈、CAN 帧逐位相同：宏改成变量没改变控制。
- `PC/Tuner_Computer/tests/test_firmware.py` 16 项：从 `robot.c` 往下的真代码编成 DLL，和 RM-Tuner 的收发代码对打。参数表和上位机一致；使能不跳、几种退出条件、底盘和发射一直无力；一边发波形一边读全部参数不丢不坏；主控复位后上位机自动重新同步。改了 `App/tuner`、`gimbal.c`、`robot_cmd.c`、`pc_link` 以后跑它。
- 也编 `pc_link` 的 Gimbal_F405_JM、Gimbal_test_RS05 ARM 0 警告（没有 `App/tuner`，调参帧排满 8 个以后就丢，行为和原来不认一样）；Pi_Bridge 用到 `pc_link.h` 的几个文件 0 警告。

### 上板步骤（第 3、4 步没有记录）

1. 先不使能。C 板烧好、接上车端 ESP32，桥端插电脑，开 RM-Tuner 连接：
   - 三个状态点都亮，主控写「无力」；
   - 云台 31 个参数都读回来，没有「≠ config」（有就说明板子上的固件不是现在的源码编的）；
   - 波形约 500 Hz，看丢帧率；再点几次「读取全部」，丢帧不该明显变多；
   - 手转 yaw、抬 pitch，曲线跟着走：yaw 俯视逆时针为正，pitch 抬头为正。
   - 看到的：三个状态点都亮，参数读回来了，波形 500 Hz。但车端 ESP32 的信号弱、丢帧多，换过一块板还是这样；桥端拿近以后三分钟一帧没丢，往返约 10 ms。原因没定，数据在 `Wireless/ESP-NOW/notes.md` 最后一节。使能之前先看丢帧率是 0、往返 10 ms 左右，不够就把桥端拿近；使能着开始丢帧或者往返上了 100 ms，先切无力。
2. 手离开云台，点「编码器」：停在原地不跳；点「无力」：松开。再点「IMU」：转底盘，炮口朝向不变。
   - 12-22 晚：桥端放在近处，IMU 模式使能着在线改 yaw 速度环，调了约十分钟没发现问题；RSSI −63 dBm，往返 8 ms，波形 500 Hz，丢帧 0。
3. 保护：使能着拔掉桥端 USB，约 0.5 s 后无力；插回去重新连上，要重新点使能。使能着按 `Esc`：无力并锁住。
4. IMU 模式两个轴各发 2° 阶跃，和「标定记录」12-21 的比超调、末误差。到位时间不能直接比：那时斜坡加速度 1000 °/s²，现在 1800。
5. 记下丢帧率、往返时间，再定波形要不要降到 250 Hz。

## 怎么建的

- 复制 `Gimbal_test_RS05` 里 git 跟踪的文件（`notes.md`、`tools/` 不拷）。`.ioc` 改名 `Gimbal_test_JM.ioc`，只改 `ProjectManager.ProjectFileName`、`ProjectManager.ProjectName` 两行，外设没动：CAN1 的自动重发、自动离线恢复都开着，JM 也要（见 jm.h 开头）。
- CMake 工程名 `Gimbal_test_JM`，`SHARED_DIR` 还是 `../../../Shared`（同一层）。不编 `rs05.c`、不加 `Devices/RS05`，改编 `Devices/JM/jm.c`。
- CLion 打开 `Gimbal/Gimbal_test_JM`，OpenOCD 下载配置选 `build/Debug/Gimbal_test_JM.elf`。

## 和 RS05 版的差别

App 里不同的文件（`diff -rq`，2026-12-22）有 8 个，另外多一个 `tuner/`（「在线调参」）；`Core/` 只差 `Src/dma.c`（SPI1_TX 的 DMA 中断抢占优先级 4，比 SPI1_RX 的 5 高：CAN 接收中断把两个 DMA 中断拖到一起挂着时 TX 先收尾，RX 回调里接下一段才不会让 SPI 句柄卡在 BUSY_TX_RX；RS05 版两个都是 5）：

| 文件 | 改了什么 |
|---|---|
| `robot.c` | `RS05_Manager_t` 换成 `JM_Manager_t`，Init / Start / SendAll / ProcessRxFrame 换成 JM 的。CAN1 的过滤器是组 3（收 0x300~0x3FF：反馈和状态）。指令源和 RS05 版一样是 `robot_cmd`（用 `tools/` 的脚本时换成 `test_cmd`，见「当前状态」），后面多一个 `Tuner_Update`，最后多一个 `Tuner_SendWave` |
| `gimbal/gimbal.h` | include `jm.h`；`Gimbal_Init(JM_Manager_t *, JM_Manager_t *)`；IMU 模式的说明改成 pitch 用编码器；加在线调参的 4 个函数 |
| `gimbal/gimbal.c` | 轴里的电机换成 `JM_Motor_t`；`JM_Register`、`JM_SetCurrent`、`JM_IsOnline` 和 RS05 的一一对应，读的 `position_rad`、`velocity_rad_s` 同名。`GIMBAL_KT_NM_PER_A` 0.67 → 0.81（RS02 + 7.75:1，YH-JM-6012 预设 Kt 0.105 × 7.75，没实测；只用在加速度前馈）。模式 2 下 pitch 的反馈、切模式时的目标用编码器；pitch 加了按斜坡速度方向的摩擦前馈。9 个宏改成运行时变量，文件末尾加参数表和波形 |
| `gimbal/gimbal_config.h` | 见下 |
| `ins/ins_config.h` | 加热 PI 0.1 / 0.01（RS05 版 0.2 / 0.025） |
| `shoot/shoot_config.h` | 三个发射电机的方向 |
| `test_cmd/gimbal_test_cmd.c`、`robot_cmd/robot_cmd.c` | 切到模式 2 时 pitch 目标按编码器角同步；`CAR_STATUS.gimbal_pitch` 回编码器角。`robot_cmd.c` 的心跳 state 看云台实际模式，不看控制帧的 mode |

`gimbal_config.h`：
- 增益、前馈、电流限幅都是在这台车上重新测、调的（「当前状态」「标定记录」），和 RS05 版的数没有换算关系；斜坡、角速度限幅、yaw 的 J 沿用 RS05 版。多了 `GIMBAL_PITCH_FRICTION_FF`、`GIMBAL_PITCH_FRICTION_BAND_DPS`。
- 方向：yaw −1、pitch 1（手转实测：pitch 电机逆时针抬头，yaw 电机逆时针云台俯视顺时针；闭环调参时对上了）。JM 在 RS02 上量的正方向是从输出轴那面看逆时针，正方向由相线接法和校准方向决定，换本体或重接线要重核。
- 中值与 pitch 软限位：yaw `-0.3801 rad`、pitch `-0.2857 rad`；pitch 软限位 `-13.9° ~ +2.7°`（电机编码器角，机械两头约 `-17.0° / +5.7°` 各往里留 3°）。无力时炮管落到底读 −17.27°（12-22，RM-Tuner），对得上。12-20 从 Gimbal_F405_JM 同步过来的是旧中值 `-0.3398`，那一套数是 `-10.8° ~ +5.8°`、机械两头 `-13.88° / +8.81°`，12-21 中值修正 +3.1° 后整体平移。只要电机与机械结构未拆装可直接沿用，上电在无力模式下复核一次即可。
- 节点号 yaw 2、pitch 1（2026-12-19 改，原来是 1、2）。别用 16：节点 16 的运控指令 ID 是 0x110，和板间帧撞。两台电机都是 RS02 本体，烧的 1.8 `YH-JM-6012-dual`，编码器校准、游标零偏都标过（根目录 notes 12-16、12-17）；当时设的是 UID 3435DC3C 节点 1、3435DD60 节点 2，12-19 实测 pitch 轴上那台是节点 1，程序跟着改了，哪个 UID 在哪个轴没再核。

## 要知道的

- 速度反馈粗：原生 `0x300` 的转速一格 0.1 rad/s（5.7°/s），RS05 约 0.0015 rad/s。模式 1 的速度环、两个模式的 pitch 速度环和 yaw 摩擦前馈用它，只有模式 2 的 yaw 速度环用 IMU 角速度。pitch 用它加上摩擦前馈照样调出来了（「标定记录」12-21）。
- 加速度前馈遇到一步一步变的目标会来回跳（看 `gimbal.c` 的代码加仿真得出，没上板测）：目标隔几毫秒变一步时（电脑写的正弦，以后的遥控、视觉指令也是这样），斜坡每一步都先按最大加速度加速、再减速，`J × 斜坡角加速度 / Kt` 就在 ±J·`GIMBAL_RAMP_ACCEL_DPS2`/Kt 之间来回跳，跟着目标更新的频率；yaw J 0.02 时是 ±0.43 A。仿真里 ±10°、0.5 Hz 正弦：90% 的采样前馈那份超过 0.3 A，电流 RMS 0.39 A；J 改成 0 后 0.22 A，跟踪误差差不多（RMS 0.85° 对 0.88°）。单个大阶跃时斜坡是干净的梯形，不受影响，阶跃估 J 照用。上板验证：`pid_step.py yaw --sine 10 0.5` 和加 `--inertia 0` 各跑一次，比“前馈那份”标准差、电流 RMS 和误差。固件要不要改（比如前馈先滤波，或者按指令本身的速度变化算）还没定；Gimbal_test_RS05、Gimbal_F405_JM 的 `gimbal.c` 是同一套写法。
- pitch 摩擦很大（2026-12-20 上板，模式 1，数据在「标定记录」）：匀速时动摩擦约 0.33 A，和重力（0.43 A）差不多大；静摩擦比重力还大，−8.5° 处电流 −0.03 A 也不往下掉，往上要 0.76~0.82 A 才起动。所以：① 增益小的时候（源码里的速度环 0.004 / 0.005、角度环 4）pitch 卡住，积分慢慢攒够电流再窜几度，过头了又卡住；② 往上走要“重力 + 摩擦”约 0.77 A，电流限幅 1.2 A 时 6° 阶跃的峰值已到 1.1 A；③ 停住时差零点几度常常要卡一秒多，积分攒够才动；④ 加速度前馈的 J 填对了也会帮倒忙：往下的阶跃减速段，摩擦本来就在刹车，前馈再刹 J·加速度/Kt（J 0.008 时 0.17 A），pitch 在斜坡走完时离目标还差 0.85° 就停了，之后慢慢蹭。要改善得补摩擦（同 yaw 的摩擦前馈，或按斜坡速度的方向给），或者模式 2 下用 IMU 角速度把速度环调硬。12-21 用的是按斜坡速度方向的摩擦前馈（0.22 A），结果见「标定记录」12-21。
- pitch 电机编码器到炮管之间（传动主路上，不是 C 板的扎带）有一个约 15 Hz 的弹性模态，模式 2 的速度环（看 IMU 角速度）增益一大就在这个频率上自激（2026-12-20 上板）。
  - 怎么测的：模式 1（电机按编码器走，稳），`pid_step.py pitch 6 --repeat 2 --hold 1.5`，速度环 0.015 / 0.15、角度环 8；测 pitch 时每个采样一次读 `gimbal_pitch` 到 `gimbal_fault`，编码器角（`angle_deg`）和云台用的 IMU（`gimbal_imu`）在同一块的后部，前后差约 1 ms。
  - 结果：阶跃停下以后编码器 120~145 ms 一点没动（比如一直是 +2.173°），C 板还在以约 15 Hz 晃（`imu_pitch_rate` 里按正弦拟合 R² 0.8~0.9，是真转动），陀螺仪积分出来刚停时峰峰 0.12~0.14°，阻尼很小（四段里三段这样；另一段电机停在半路、后来蹭上去，那段没算）。加速段 C 板比电机落后 0.48~0.64°（陀螺仪积分，在电机最快约 70°/s、刚要减速的时候），减速时追上、反超。电流过零（往下阶跃的加速段，+0.03 → −0.04 A）时“IMU − 编码器”平滑变化，没跳：没测到间隙，是弹性。IMU 这一路的延时排除了：陀螺仪 ODR 1000 Hz、带宽 116 Hz，`ins.c` 的 `pitch_rate_dps` 直接取陀螺仪 y 轴、没滤波；而且电机不动时 C 板还在晃，延时解释不了。
  - 模式 2 下（速度环 0.015 / 0.15、角度环 8）一打 2° 阶跃就振，约 14 Hz、越来越大、电流打到 ±1.2 A，230 ms 被保护切了模式 0；振荡时电机转速和 IMU 角速度反相（比如 −74.5 对 +96.7°/s），就是这个模态。源码那组 0.004 / 0.005、4 在模式 2 下这次没测过（速度环 Kp 小近 4 倍，推测稳，没验证）。
  - 看振动、做动态对比要用陀螺仪（`imu_pitch_rate` 积分），别用 `imu_pitch`。姿态角（Mahony，`Attitude.c` 的 Kp 2）只能通过加速度计修正那一项偏离陀螺积分；余振时 `imu_pitch` 峰峰 0.16~0.20°，比陀螺积分大 1.3~1.6 倍、晚几毫秒，说明加速度计在 15 Hz 上感受到了线加速度。慢的对得上：整段 6° 阶跃，两个算出来的炮管 / 电机比都是 1.00。
  - 刚度：15 Hz、J 按全部 0.009 kg·m² 算是 1.4 N·m/°；0.009 里有电机转子，真在弹簧另一头的更少，所以实际更低，量级 1 N·m/°。离轴 10 cm 要推几牛到十牛才偏 1°，手摸着是紧的，和机械“摸着不错”不矛盾。
  - 位置：C 板是扎带绑的，手摸着不松；数据也说明弹性不在扎带。要是只有 C 板在扎带上晃，它落后电机多少只看它自己的惯性：α/ω²，和质量无关。电机实测角加速度 910~960°/s²（加速段二次拟合），15 Hz 时 α/ω² ≈ 0.10°，突然加速最多翻倍到 0.21°；实测 0.48~0.64° 是它的 2~3 倍，说明这段弹簧扛着炮管的惯性和摩擦，在传动主路上：RS02 的行星减速箱、曲柄和电机轴的连接、四连杆、炮管本身，具体哪一处这两个传感器分不出来。要再分：临时把 C 板扎到曲柄上，跑同样的阶跃；曲柄上不晃，就在四连杆或炮管，还晃就在减速箱或曲柄的连接。
  - 之前根据“静止时 IMU 角 − 编码器角”（模式 1 停住 −3.86°、模式 2 停住 −4.15°、模式 0 落到最下面 −1.54°）推的“有间隙”不成立：差 0.3° 在姿态估计的精度以内，−1.54° 是刚振完、炮管落到最下面时读的，可能有别的原因（底座、IMU、有没有人动过）。
  - 改的方向（控制结构要改的话按“我写第一版”）：模式 2 的速度环带宽压到 15 Hz 以下；或者 IMU 角速度过陷波 / 低通再进速度环；或者速度环也用电机转速（同位，不受这段弹性影响），IMU 只进角度环。12-21 定的是 pitch 速度环、角度环都用编码器，IMU 不进 pitch 的闭环（3v3 场地没坡，见「当前状态」）。
- 故障闩锁：JM 的过温、过流、欠压、编码器这些故障报了就一直在，驱动不发清故障，只能断电。云台这边给一次 RELAX 能解开 `gimbal_fault`，但电机不在线照样进不了闭环。
- 上电定圈（推的，没测）：WK4310H 8:1、游标 30/31，双编码器定圈的范围是 31 圈电机轴 = 3.875 圈输出轴，不是整圈。yaw 转出这个范围以后断电再上电，读数会差 3.875 圈的整数倍，折到 ±180° 以后朝向差 45° 的整数倍（RS02 是 7.75 = 31/4，正好 4 圈输出轴，没这个问题）。小陀螺转了很多圈以后断电要注意，到时候用 JM_test 实测。pitch 行程只有 66°，不受影响。
- 总线：C 板 CAN1 上两个 JM 加 0x110。SendAll 每 1 ms 给每个电机发一帧，发 0x110 那一周期正好占满 3 个发送邮箱（同 RS05 版）；根目录 notes 估的原生负载约 46%~55%。JM 的管理帧 0x200~0x23F 和大疆电机的 ID 重叠，大疆电机只能在 CAN2（发射机构本来就在 CAN2）。
- F405 底盘：`Chassis_JM` 已经改成 include 本工程的 `gimbal_config.h`（`GIMBAL_CONFIG_DIR`），在 CAN2 上收 yaw JM 的 `0x300+ID`（节点 2，0x302），见其 notes；改 yaw 的节点号、方向、中值以后两块板都要重编、重烧。`Chassis_3508` 还是 include `Gimbal_test_RS05` 的、按 RS05 的扩展帧收 yaw，和本工程配不上（收不到 yaw，20 ms 后底盘进无力）。

## 标定记录

- 2026-12-20（从 Gimbal_F405_JM 同车实测同步）：
  - `GIMBAL_YAW_ZERO_RAD = -0.3801f`，`GIMBAL_PITCH_ZERO_RAD = -0.3398f`
  - `GIMBAL_PITCH_MIN_DEG = -10.8f`，`GIMBAL_PITCH_MAX_DEG = 5.8f`（电机角）
  - `App/ins/ins_config.h`：`INS_INSTALL_MATRIX` 没单独标，还是单位阵（C 板装法和 F405 不同，不能照搬；旁证见「当前状态」）；`INS_TEMP_PID_KP / KI` 后来改成了 `0.1 / 0.01`（怎么定的没记）。
- 2026-12-20 pitch 上板实测（C 板，16:39 编的固件，模式 1，重力前馈 0.33、电流限幅 1.2 A 不变；csv 在 `logs/`）：
  - 重力：`pitch_gravity.py` 编码器角 −9.5° ~ +4.5° 来回扫，测的时候临时用速度环 0.015 / 0.15、角度环 8、J 0。10°/s：A = 0.432 A（残差 0.019 A），摩擦 0.285~0.383 A、平均 0.339 A，在动的采样 88% / 85%；6°/s：A = 0.426 A（残差 0.017 A），摩擦 0.308~0.348 A、平均 0.328 A，在动的 86% / 85%，每格 26~41 个采样。`GIMBAL_PITCH_GRAVITY_FF` 该填 0.43。每格的重力从最下面约 0.40 A 到最上面约 0.45 A，略往上涨（cos 模型是两头小），差得不多。
  - 用源码里的增益（速度环 0.004 / 0.005、角度环 4）5°/s 扫：往上卡在 −9.25°，电流攒到约 0.76 A 窜到 −4.4°，又攒到约 0.82 A 窜到 +1.7°；往下电流从 0.85 A 降到 0.30 A 一直没动，扫完以后滑到 −8.51°，停在电流 −0.03 A。拿这组增益把目标从 −9.25° 改到 −3°：冲到 −1.44° 卡住，积分退到 0.09 A 左右才往下滑。没法拟合。
  - 阶跃（`pid_step.py pitch 2 6 --repeat 2`，速度环 0.015 / 0.15、角度环 8）：J 0 时 ±6° 到 90% 130~139 ms，超调往上 0.16~0.18°、往下 0.21~0.30°，稳定（±0.2°）往上约 140 ms、往下 0.6~1.2 s；±2° 到 90% 97~678 ms，往下两段末误差 −0.27 ~ −0.29°、卡了 1.3 s 以上；峰值电流 1.10 A。J 0.008 时往上 6° 超调降到 0.11°，往下 6° 到 90% 变成 326 ms、稳定 2.4 s（斜坡走完时停在离目标 0.85° 的地方，原因见「要知道的」pitch 摩擦那条）。
  - J：6° 阶跃估出 0.0073~0.0093（J 0 那次）、0.0087~0.0104（J 0.008 那次），往下的段比往上的大一点，约 0.009 kg·m²。现在先填 0。
  - 模式 2，同一组增益（0.015 / 0.15、8，J 0）从 IMU −7° 打 +2°：振荡，230 ms 内转速换向 5 次被保护切模式 0（`logs/pid_step/20261220_174256_pitch_2_6.csv`，32 个采样）。切模式 0 后炮管落到最下面，编码器 −15.30°、IMU −16.84°（之前手推测的最下端是编码器 −13.88°）。
  - 模式 1 下同时读编码器和 IMU（`logs/pid_step/20261220_175647_pitch_6.csv`，速度环 0.015 / 0.15、角度环 8，±6° 两趟）：电机停住后 C 板约 15 Hz 余振，陀螺仪积分峰峰 0.12~0.14°（`imu_pitch` 读出来 0.16~0.20°，偏大）；加速段 C 板比电机落后 0.48~0.64°，按这个判断弹性不在 C 板的扎带（「要知道的」）。这次往上的阶跃停在离目标约 0.8° 的地方卡了约 300 ms（电流攒到约 0.94 A 才又动），到 90% 420~490 ms，比上一次同一组增益慢：静摩擦随位置、时间变。
  - 注意：这之前的 `pid_step.py` csv 里 `imu_yaw`、`imu_pitch` 两列每 4 个采样才读一次（约 30 ms），运动中和编码器角比没意义；现在测 pitch 时每个采样都读。
- 2026-12-21 模式 2 改为「yaw IMU + pitch 编码器」并加入 pitch 开环摩擦前馈（`0.22 A`，`band 30 °/s`）后实测（限幅 `1.2 A`）：
  - `20261221_132804_pitch_2_6.csv`（`0.015 / 0.15 / 8`）：`+2°` 91 ms 到位（超调 `0.048°`），`+6°` 135 ms 到位（超调 `0.000°`、峰值 `1.08 A`）；`-2° / -6°` 末段短暂卡 0.4~0.8 s。
  - `20261221_132929_pitch_2_6.csv`（`0.018 / 0.25 / 10`，已 `save` 进 `gimbal_config.h`）：`-2°` 91 ms 稳定（稳态误差 `0.001°`、零卡顿），`-6°` 142 ms 稳定（超调 `0.037°`、稳态误差 `-0.0035°`、零卡顿），`+6°` 137 ms 到位（超调 `0.059°`、峰值 `1.19 A`，擦限幅 7 ms）。
  - 调参收尾：132929 那组就是最后用的 pitch 参数。yaw 的 10 / 0.015 / 0.12（J 0.02）也是 `save` 写回来的，`logs/pid_step_log.csv` 里没有 yaw 的阶跃。之后小陀螺等都测过。
