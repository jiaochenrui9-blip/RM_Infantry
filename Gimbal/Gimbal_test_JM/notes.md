# Gimbal_test_JM 笔记（云台测试工程，JM 版）

> 和 `Gimbal_test_RS05` 并列：同一套云台代码，只把两个云台电机换成 YHorizon-JM 驱动板（原生协议、直接给 Iq，驱动 `Shared/Devices/JM`），本体按开源那款原电机 WK4310H + 8:1 行星算。模式、控制、IMU、发射、上位机指令都和 RS05 版一样，这些的进度、调参记录、已知问题看 `Gimbal_test_RS05/notes.md`，这里只记不一样的地方。
> JM 的协议、固件、实测见根目录 notes 最后 JM 那节；单电机测试用 `Device_Test/JM_test`。跨模块约定见 `RM_Infantry/notes.md`。
> 最后更新：2026-12-17 两台云台电机都是 RS02 本体，都换成了 1.8 双编码器，校准过，节点号设好了（yaw 1、pitch 2），上板前第 1、2 条按这个改了；本工程的参数还是照 WK4310H 算的，要按 RS02 改回来（根目录 notes 12-15）。代码没改。2026-12-14 后来 目录整理：本工程从 `Test_Module/Gimbal/Gimbal_test_JM` 挪到 `Gimbal/Gimbal_test_JM`，CMake 的 `SHARED_DIR` 改成 `../../Shared`；代码没改，`.bin` 和挪之前逐字节相同，不用重烧。文中还在用的路径改了，旧记录里的路径按根目录 notes「2026-12-14 仓库目录重新分类」那节的对照表找。2026-12-14 建：从 Gimbal_test_RS05 复制、换成 JM，ARM 0 警告；没上板、没做主机仿真。

## 当前状态

- 2026-12-14 建。ARM Debug 全量编译 0 警告，FLASH 76180 B、RAM 12136 B。没上板；没做主机仿真（HostTest_RS05 的电机模型是 RS05 的）。
- 上板前要做的：
  1. 指令超时：JM 固件 1.8 自带 50 ms 指令租约，不用自己加了。但租约到期后电机闩锁 bit7，`Shared/Devices/JM` 还不会发 CLEAR_FAULT，要补（根目录 notes 12-15「实时指令租约」）。补之前，出力时 C 板停在断点或者复位，电机闩锁以后只能断电，或者用 `JM_test` 的 `jm_watch.py clear` 手动清。
  2. 电机这边做完了（2026-12-17）：两台都是 RS02 本体，烧的都是 1.8 的 `YH-JM-6012-dual`（自己开了第二颗编码器），编码器校准、游标零偏都标过，复位测过绝对角。yaw 是 UID 3435DC3C、节点号 1，pitch 是 UID 3435DD60、节点号 2，详见根目录 notes 12-16、12-17。还剩装到云台上以后标零：标零时云台朝正前方、炮管水平，中值就是 0（见「和 RS05 版的差别」）。本工程的参数是照 WK4310H + 8:1 算的（`GIMBAL_KT_NM_PER_A` 1.84，按 A 的量乘了 0.67 / 1.84），要按 RS02 改回来（根目录 notes 12-15）。
  3. 手转核方向，再调 PID、重测前馈（见「和 RS05 版的差别」）。
  4. 整车跑之前 F405 要跟着改（见「要知道的」最后一条）。
- `tools/` 没拷：`Gimbal_test_RS05/tools` 的脚本按 `RS05_Motor_t` 的内存布局写（`csp_hold.py` 还发 RS05 私有协议），读这个工程的 ELF 会读错。上板时再按 `JM_Motor_t` 改 `gimbal_watch.py` 这些；单电机先用 `JM_test/tools/jm_watch.py`。

## 怎么建的

- 复制 `Gimbal_test_RS05` 里 git 跟踪的文件（`notes.md`、`tools/` 不拷）。`.ioc` 改名 `Gimbal_test_JM.ioc`，只改 `ProjectManager.ProjectFileName`、`ProjectManager.ProjectName` 两行，外设没动：CAN1 的自动重发、自动离线恢复都开着，JM 也要（见 jm.h 开头）。
- CMake 工程名 `Gimbal_test_JM`，`SHARED_DIR` 还是 `../../../Shared`（同一层）。不编 `rs05.c`、不加 `Devices/RS05`，改编 `Devices/JM/jm.c`。
- CLion 打开 `Gimbal/Gimbal_test_JM`，OpenOCD 下载配置选 `build/Debug/Gimbal_test_JM.elf`。

## 和 RS05 版的差别

App 里只有这四个文件不同（`diff -rq`），`Core/` 和别的都一样：

| 文件 | 改了什么 |
|---|---|
| `robot.c` | `RS05_Manager_t` 换成 `JM_Manager_t`，Init / Start / SendAll / ProcessRxFrame 换成 JM 的。CAN1 的过滤器是组 3（收 0x300~0x3FF：反馈和状态） |
| `gimbal/gimbal.h` | include `jm.h`；`Gimbal_Init(JM_Manager_t *, JM_Manager_t *)` |
| `gimbal/gimbal.c` | 轴里的电机换成 `JM_Motor_t`；`JM_Register`、`JM_SetCurrent`、`JM_IsOnline` 和 RS05 的一一对应，读的 `position_rad`、`velocity_rad_s` 同名。`GIMBAL_KT_NM_PER_A` 0.67 → 1.84（WK4310H：资料包固件常数 Kt 0.23 × 减速比 8，没实测；只用在加速度前馈） |
| `gimbal/gimbal_config.h` | 见下 |

`gimbal_config.h`：
- 按 A 算的量乘 0.67 / 1.84（约 0.36），出的力矩和 RS05 版一样：电流限幅 1.0 → 0.36 A；速度环 Kp / Ki，yaw 0.013 / 0.12 → 0.0047 / 0.044，pitch 0.005 / 0.05 → 0.0018 / 0.018；pitch 重力前馈 0.40 → 0.15 A。按度算的（角度环、斜坡、限位）和惯量 J 原样。减速箱、转子都不一样，摩擦、惯量、共振要上车重测、重调。
- 方向：yaw −1 → 1，pitch 1 → −1。JM 在 RS02 上量的正方向是从输出轴那面看逆时针，和 RS05 相反，电机装法不变时两个都取反。正方向由相线接法定，WK4310H 要用 JM_test 重核。
- 中值两个都写 0（待标定）：JM 的读数是输出轴连续多圈的，零点就是 yfoc-host 里标零的位置。
- 节点号还是 1、2。别用 16：节点 16 的运控指令 ID 是 0x110，和板间帧撞。

## 要知道的

- 速度反馈粗：原生 `0x300` 的转速一格 0.1 rad/s（5.7°/s），RS05 约 0.0015 rad/s。模式 1（编码器）的速度环和 yaw 摩擦前馈用它；模式 2 的速度环用 IMU 角速度，不受影响。
- 故障闩锁：JM 的过温、过流、欠压、编码器这些故障报了就一直在，驱动不发清故障，只能断电。云台这边给一次 RELAX 能解开 `gimbal_fault`，但电机不在线照样进不了闭环。
- 上电定圈（推的，没测）：WK4310H 8:1、游标 30/31，双编码器定圈的范围是 31 圈电机轴 = 3.875 圈输出轴，不是整圈。yaw 转出这个范围以后断电再上电，读数会差 3.875 圈的整数倍，折到 ±180° 以后朝向差 45° 的整数倍（RS02 是 7.75 = 31/4，正好 4 圈输出轴，没这个问题）。小陀螺转了很多圈以后断电要注意，到时候用 JM_test 实测。pitch 行程只有 66°，不受影响。
- 总线：C 板 CAN1 上两个 JM 加 0x110。SendAll 每 1 ms 给每个电机发一帧，发 0x110 那一周期正好占满 3 个发送邮箱（同 RS05 版）；根目录 notes 估的原生负载约 46%~55%。JM 的管理帧 0x200~0x23F 和大疆电机的 ID 重叠，大疆电机只能在 CAN2（发射机构本来就在 CAN2）。
- F405：两个底盘工程现在 include 的是 `Gimbal_test_RS05/App/gimbal/gimbal_config.h`，按 RS05 的扩展帧（CAN2 组 15）收 yaw 反馈。云台换成本工程以后 F405 收不到 yaw，20 ms 后底盘进无力。要改成收 JM 的 `0x300+ID`（yaw 是 0x301），`GIMBAL_CONFIG_DIR` 指到本工程；两个底盘工程都要改。

## 标定记录

（还没有）
