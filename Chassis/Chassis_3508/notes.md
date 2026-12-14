# Chassis_3508 笔记（F405 底盘主控 + 四个 M3508；原来的 F405_Project）

> **2026-12-14 起这个工程在 `Chassis/Chassis_3508`**（12-13 以前就是 `F405_Project/` 本身，12-13 ~ 12-14 在 `F405_Project/Chassis_test/Chassis_3508`），`.ioc`、CMake 工程名是 Chassis_3508，ELF 是 `build/Debug/Chassis_3508.elf`。同级的 `Chassis_JM` 是从这里复制的，给底盘电机换 YHorizon-JM 驱动板用，见它的 notes.md。板子的硬件（网表、引脚表、STB、上板记录）只记在这里。下面旧记录里写的 `F405_Project/...`、`Test_Module/...` 路径都是挪之前的，对照表见根目录 notes「2026-12-14 仓库目录重新分类」那节。
> 和 `Chassis/Chassis_test`（C 板版）并列：CubeMX 这一层（.ioc、Core、启动文件、链接脚本）按这块板改，App 用 Chassis_test 的底盘代码。**2026-11-11 起跑的是底盘程序**：底盘模块三个文件和 Chassis_test 一样，`robot.c` 按整车接线把两路 CAN 对调了（电机 CAN1、板间 CAN2），见「现在跑的：底盘程序」。中间（11-09~11-11）跑过 M2006、四个 M3508 的上板测试。
> 底盘本身的进度、接口、上板步骤、容易错的地方都以 `Chassis_test/notes.md` 为准，这里只记这块板的硬件和与 C 板版不一样的地方。跨模块约定见 `RM_Infantry/notes.md`。
> 最后更新：2026-12-14 目录整理：从 `F405_Project/Chassis_test/Chassis_3508` 挪到 `Chassis/Chassis_3508`，`SHARED_DIR` 改成 `../../Shared`、`GIMBAL_CONFIG_DIR` 改成 `../../Gimbal/Gimbal_test_RS05/App/gimbal`，`.vscode` 工作区文件里的路径也改了；代码没改，`.bin` 和挪之前逐字节相同，车上不用重烧。见根目录 notes「2026-12-14 仓库目录重新分类」那节。2026-12-13 挪进 `F405_Project/Chassis_test/Chassis_3508`、改名（`.ioc` 只改工程名两行，CMake 改工程名和两个相对路径），旁边复制出 `Chassis_JM`；代码没改，ARM 0 警告，`.bin` 和挪之前逐字节相同，CubeMX 按新 `.ioc` 重新生成也没变，车上不用重烧，见最后一节。2026-12-04 CAN2 加了 yaw RS05 的过滤器（组 15），云台相对角改成用 yaw 每 1 ms 的应答自己算，不再用 0x110 里那个 10 ms 才更新的角；yaw 20 ms 没应答或报故障就 RELAX；CAN2 上那个没有电机的大疆 manager 删了。0x110 格式没变，云台板固件没变。ARM 0 警告（FLASH 65344 B），主机检查 19767 项过；没烧、没上板，见最后一节。2026-11-29 提交了 2026-11-24 改的 CAN1 位时序（还是 1 Mbps，采样点约 71% → 81%），见最后一节。2026-11-12 晚上（这块板烧了底盘程序，用户第一次落地跑了跟随、小陀螺：整体转向对，实际 25.9°/s、指令 36；见「当前状态」最后一条）。2026-11-11 换全向轮（用户说车是全向轮、标了电调 ID 1 前右、2 后右、3 后左、4 前左；底盘模块的逆运动学按用户的写法改成驱动方向角表，config 改 ID、方向、R，和 Chassis_test 一起改、两边一样；robot.c 没动。ARM 0 警告，FLASH 21064 B / RAM 2952 B；主机检查换成新期望值 94 项全过；没上板。见「当前状态」最后一条，底盘本身的改动见 `Chassis_test/notes.md`）。2026-11-11 后来（整车电源改成一块电池在底盘，给云台和 yaw RS05 的电从这块板的 XT30 穿过去，记在「这块板的硬件」电源那一行和 README）。2026-11-11（用户让把底盘逻辑移植过来：App 换回 Chassis_test 的底盘代码，robot.c 对调两路 CAN；ARM 0 警告，FLASH 21108 B / RAM 2952 B；robot.c 主机检查 94 项全过；没上板。移植前工作区里没提交的四个 M3508 测试存进了 git stash，见「当前状态」最后一条）。2026-11-09（同日后来去掉底盘逻辑，改成一个 M2006 的速度环测试。总线先是 CAN2，后改到 CAN1，最后电机经分电板接到 CAN2，又改回 CAN2）

## 当前状态

- 2026-11-09 用户拿来队友打的 F405 板（用作底盘主控）：这个目录原来只有 CubeMX 新建的空工程（只开了 SWD，时钟是 16 MHz HSI）和网表 `405板子的网表.enet`（嘉立创 EDA 导出的 JSON）。用户要求照 C 板工程的格式做成差不多的工程。做法：.ioc 按网表配置，用 CubeMX 命令行生成；`App/` 从 Chassis_test 原样复制，底盘模块也带过来了。
- ARM Debug 清理编译 0 警告：FLASH 21108 B，RAM 2952 B。同一天用同样方法编 Chassis_test，结果是 20876 B / 2952 B。多出的 232 B 来自三处：STB 两个引脚的初始化（`HAL_GPIO_WritePin` +50 B、`MX_GPIO_Init` +52 B）；`HSE_VALUE` 不同，`HAL_RCC_GetSysClockFreq` 编出来多 128 B；F405 没有 ETH/DCMI，少了 3 个默认中断函数（−6 B）。
- 在副本上用 CubeMX 原地重新生成过一次：除 CubeMX 自己的记录文件 `.mxproject`，所有文件都没变，USER CODE 段也保住了。
- 同日后来，用户让先去掉底盘逻辑，改成一个 M2006（ID 1）转到 500 的上板测试，见下一节。先写在 CAN2 上，用户随后让改到 CAN1；后来电机经分电板接到 CAN2，又改回 CAN2。用户自己改了 `DJI_MotorManager_Init` 那一行，Claude 补上了接收回调的 `&hcan2` 和 manager 的改名。ARM Debug 清理编译 0 警告：FLASH 14772 B，RAM 1904 B。
- 2026-11-09 第一次上板：M2006 不转。OpenOCD 读下来软件和配置都对，两路 CAN 收发器既发不出去、也解不出帧。用户确认 24 V 和 TJA1044 的 5 V 都正常。后来用户拿电压表量 U3 的 STB 时电机转了，拿开就停。再用 MCU 逐个测芯片引脚：U3 的 8 脚（STB）没焊上，U4 的 1 脚（TXD）、4 脚（RXD）没焊上，软件不用改。用户重焊以后，CAN1 正常了，M2006 平均稳在 500 rpm（波动约 ±50，PID 还没调）；U4 还不行，像是地（2 脚和底部 EP）没接上，要再焊。U4 再焊后又测了一次：CAN2 测试帧报"没有应答"（LEC 3），U4 也正常了。中间有一次两路都不行，是 24 V 还没接上时测的。之后两路都正常，M2006 在 CAN1 上平均稳在 500 rpm（PID 还没调）。后来用户把 CAN2 接到分电板（上面接了电调），两路又都发不出去了。查下来是分电板那根线把这块板的 5 V 拉低了，拔掉线就恢复，两个收发器都正常；要先对好线序（最好不接 5 V 那根），再接分电板测 CAN2。详细记录见「上板记录」。
- 原来的空工程备份在 `%TEMP%\f405_backup_original`，不在仓库里，临时目录清掉就没了。那只是 CubeMX 的空工程，随时能重新建。
- 2026-11-11 移植底盘之前，工作区里有一版没提交的四个 M3508 测试（这份 notes 之前没记，是谁改的、有没有上板、结果怎样都没有记录）：
  - `robot.c`：CAN1 上四个 M3508（C620 ID 1~4）都转到 500 转子 rpm，限幅 4000（约 4.9 A），PID 3 / 20 / 0；多了一个 `motor_tx_status_can1` 存 SendAll 的返回值。CMake 改编 `dji_m3508.c`。
  - `.ioc` 两路 CAN 都打开了自动重发（`CAN1.NART`、`CAN2.NART` = ENABLE），`can.c` 跟着重新生成，只变了 `AutoRetransmission` 两行。
  - 另加了一个没进 git 的 `README.md`，写的就是这个测试。
- 2026-11-11 用户让把底盘逻辑移植过来：
  - `App/` 的 `Infantry_Chassis.c/.h`、`chassis_config.h` 从 Chassis_test 原样拷来（`diff` 没有差别）；`robot.c` 也从那边拷来，再按整车接线对调两路 CAN（三处，见「和 Chassis_test 的区别」）。`robot.h` 两边本来就一样。
  - `CMakeLists.txt` 用 Chassis_test 那份，改工程名、`SHARED_DIR` 两行。
  - `.ioc` 和生成的代码没动，保留上面打开的自动重发（对底盘程序没坏处，见下一节）。
  - ARM Debug 清理编译 0 警告，FLASH 21108 B、RAM 2952 B，和 11-09 刚复制底盘代码时一样（对调只换了参数）。主机检查 94 项全过（见「底盘版 robot.c 的主机检查」）。**没上板。**
  - 覆盖四个 M3508 测试之前先存了一份：`git stash list` 里那条 "snapshot before F405 chassis port 2026-11-11"（stash commit `1dc61b8`）。它是用 `git stash create` + `git stash store` 存的当时所有没提交改动的快照，工作区没被动过。要取回测试：`git show 1dc61b8:F405_Project/App/robot.c`（CMakeLists.txt 同理）。别 `git stash pop` 它：里面还有别的工程当时没提交的改动，会和现在的文件冲突。
  - `README.md`（没进 git）同日按用户要求改成了底盘程序的说明：CAN 分配、运行起来是什么样、文件、编译下载、调试器里看什么。原来那份测试说明没留底（stash 快照不含没进 git 的文件），要点都在上面"四个 M3508 测试"那条里。以后 CAN 分配、指令来源这类改了，README 也要跟着改。
- 2026-11-11 换全向轮（用户发了整车照片、标了电调 ID；C 板在炮头，这块板装在底盘背面；滑环装好了、yaw 中值还没标）：
  - 改的是底盘模块两个文件（`Infantry_Chassis.c`、`chassis_config.h`），和 Chassis_test 一起改，两边一样（`diff` 只差 robot.c）。改了什么、为什么那样定角度和方向，见 `Chassis_test/notes.md`「当前状态」最后一条。`robot.c`、.ioc、CMake 没动。
  - 这块板上要知道的：电调 ID 1 前右、2 后右、3 后左、4 前左，`chassis_motors[0..3]`（前左、前右、后右、后左）对应 ID 4、1、2、3；方向先填 4 个 −1（推出来的，待核对）。
  - ARM Debug 清理编译 0 警告：FLASH 21064 B、RAM 2952 B（比麦轮版少 44 B）。
  - 主机检查（下面「底盘版 robot.c 的主机检查」那份）：原样跑新代码，94 项里 10 项失败，都是写死了麦轮配置的那几项（ID 和方向、1 m/s 的目标转速、0x200 的内容），过滤器、CAN 分配、超时、锁定都过。复制一份改成新期望值（`%TEMP%\f405_host_check_omni`，没进仓库），94 项全过：沿枪口 1 m/s 时目标 −1706 / 1706 / 1706 / −1706（前左、前右、后右、后左），0x200 四个槽位（ID 1~4）是 −3000 / −3000 / 3000 / 3000。同一份新检查换成 git 里的麦轮版底盘模块，10 项失败。
  - yaw 中值没标之前，云台板发来的 `gimbal_yaw_rel_deg` 不是相对车头的角，平移方向会跟着偏，跟随也不对；先单独调底盘（`gimbal_yaw_rel_deg` 填 0）。**没上板。**
- 2026-11-11 晚上：云台中值标好了（yaw 1:1），用户要试小陀螺。`CHASSIS_SPIN_DPS` 改成 36°/s（每个轮子约 300 转子 rpm，按用户说的 300 RPM），和 Chassis_test 一起改；ARM 0 警告，FLASH 21064 B / RAM 2952 B。这块板要重新烧（DAPLink 接 CN5，烧完再接回 C 板）。指令从云台板 `gimbal_watch.py` 的 `set chassis 3` 发，步骤见 `Chassis_test/notes.md`「上板步骤与验收」第 2 步。底盘方向还没核对，第一次架空。**还没烧、没转过。**
- 2026-11-12 晚上：这块板已经烧了底盘程序，用户落地跑了跟随和小陀螺（Claude 事后看的是云台板那边的记录，这块板的变量没读）。整体转向对；实际 25.9°/s、指令 36（按 config，板子里的值没读过），R 或轮子半径不准，待量。板间 0x110 这一路第一次真的在用：CAN2 收指令是通的。细节见 `Chassis_test/notes.md`「当前状态」最后一条。

## 现在跑的：底盘程序（2026-11-11）

代码就是 Chassis_test 的底盘（接口、模式、计算顺序、参数见 `Chassis_test/notes.md`「接口」），只有两路 CAN 的分配按整车第一版接线（根目录 notes 第 4 节表下第一条）和 C 板版相反：

| | 这块板 | C 板版 Chassis_test |
|---|---|---|
| 四个 M3508（C620 ID 1 前右、2 后右、3 后左、4 前左，2026-11-11 起） | CAN1：CN7 / CN15（2-pin，1 CANL、2 CANH），R10 板载终端 | CAN2 |
| 板间指令 0x110（云台板 → 底盘板） | CAN2：CN8 / CN9（4-pin），R11 板载终端。整车上 CN8 经 CAN2 / RS05 总线分电板、过滑环到 C 板 CAN1，CN8 的 1 脚（5 V）空着 | CAN1 |
| yaw RS05 的应答（只收，用来算云台相对角；2026-12-04 起） | CAN2，和 0x110 同一路 | 没有，用 0x110 里的角 |
| 大疆过滤器 / 0x110 过滤器 / RS05 过滤器 | CAN1 组 0 / CAN2 组 16 / CAN2 组 15（2026-12-04 起；CAN2 的大疆组 14 不再配） | CAN2 组 14 / CAN1 组 2 / 没有 |

- 上电默认 RELAX：CAN1 每 1 ms 发一帧全 0 的 0x200；CAN2 只收不发。2026-12-04 起 CAN2 上是一个 RS05 manager，只注册 yaw（ID 取自云台工程的 `gimbal_config.h`），从不调 `RS05_Manager_SendAll`；组 15 收两个 RS05 的应答（类型 2），驱动按 ID 只认 yaw。原来 CAN2 上那个没有电机的大疆 manager 删了：它只负责启动 CAN2，SendAll 什么也不发，组 14 在这一路上收不到东西；现在由 `RS05_Manager_Start` 启动 CAN2。
- 模式、平移速度只认 CAN2 来的 0x110：50 ms 没收到就 RELAX。云台相对角不用帧里的，用 yaw RS05 的应答自己算；yaw 20 ms 没应答或报故障也 RELAX（2026-12-04 起，见最后一节）。云台板 `Gimbal_test_RS05` 每 10 ms 在它的 CAN1 上发一帧（指令来自它的 test_cmd 调试变量；2026-11-21 从每 1 ms 改的，这块板的固件没变，见根目录 notes 最后一节）。云台主控上电要先发一段 RELAX：底盘电机还没反馈就收到运动模式会锁住，要再收到一次 RELAX 才解除。
- 没有云台板时单独测底盘：`robot.c` 里临时把 `ChassisLink_GetCmd` 换成调试器改的 `volatile ChassisCmd_t`，或者用 USB-CAN 往 CN8 / CN9 发 0x110（格式见 `Shared/Link/chassis_link.h`）。
- 自动重发：CAN1 上 0x200 比四个反馈（0x201~0x204）优先，不会输掉仲裁，只有出错或没人应答（电调没上电）时才重发；电调都没上电时第一帧一直在重发，后面两帧排在另外两个邮箱里，三个邮箱占满以后 SendAll 返回 HAL_BUSY（robot.c 忽略）；电调上电后先补发这三帧，它们是电机掉线时发的，底盘那时是 RELAX，都是 0。CAN2 这块板不发，没影响；以后加底盘 → 云台回传帧正好要它（根目录 notes 第 4 节）。
- 调试器里看：`chassis_mode`、`chassis_fault`、斜坡后的 `chassis_vx_mps` / `chassis_vy_mps` / `chassis_wz_dps`、收到的指令 `chassis_cmd`（这几个在 `Infantry_Chassis.c`）；`chassis_motors[0..3]`（前左、前右、后右、后左，即 ID 4、1、2、3）的 `feedback_count`、`speed_rpm`、`speed.target_rpm`、`output_current`；板间最后一帧的时间 `chassis_link_tick`（`chassis_link.c`）；yaw RS05 的应答 `robot_yaw`（`robot.c`）的 `feedback_tick`、`position_rad`、`fault`。
- 上板按 `Chassis_test/notes.md`「上板步骤与验收」做，那边第 1 步第 1 条的"4 个 C620 接 CAN2"在这块板上是 CAN1，`robot.c` 已经改好。

### 底盘版 robot.c 的主机检查（2026-11-11）

> 下面是麦轮配置时的结果（ID 按下标 1~4、方向 1 / −1 / −1 / 1、1 m/s 目标 2412）。换全向轮以后的结果见「当前状态」最后一条。

测试代码在临时目录（`%TEMP%\f405_host_check`），没进仓库。编的是真代码：这块板的 `robot.c`、`Infantry_Chassis.c`，Shared 的 chassis_link、can_bus、DJI 驱动、motor_control、PID、user_math。假的只有 HAL：过滤器按 bxCAN 的规则判断一帧收不收（组号 < 14 归 CAN1），发出去的帧记下来。CLion 自带的 MinGW gcc，`-Wall -Wextra` 0 警告，94 项全过：

- 初始化：两路 CAN 都启动、都开了 FIFO0 中断；只配了 3 个过滤器组：大疆 CAN1 组 0、CAN2 组 14，0x110 在 CAN2 组 16（16 位列表），CAN1 组 2 没配。四个电机都在 CAN1 的 manager 里（ID 1~4、反馈 0x201~0x204、0x200 槽位 0~3、方向 1 / −1 / −1 / 1、限幅 3000、失能），CAN2 的 manager 没有电机。
- 上电没指令：RELAX，CAN1 每 1 ms 一帧全 0 的 0x200，CAN2 不发。
- CAN1 上的电机反馈进底盘电机；同样的 0x201~0x204 出现在 CAN2 上，CAN2 的大疆过滤器收进来，但不算到底盘电机头上。扩展帧（RS05 的应答、指令）两路都不收。
- CAN2 来 0x110（不跟随、沿枪口 1 m/s）：解出 vx 1.000，400 ms 后斜坡到 1 m/s，四个目标都是 2412 转子 rpm；假电机不转，速度环顶到限幅，0x200 里是 3000 / −3000 / −3000 / 3000（逻辑电流 × 方向）。CAN2 始终不发帧。
- 同样的 0x110 改从 CAN1 来：CAN1 的过滤器挡掉；绕过过滤器硬塞进回调，`robot.c` 也不交给 chassis_link。CAN2 最后一帧后 45 ms 仍是不跟随，60 ms 时 RELAX、0x200 全 0。
- CAN2 上先 RELAX 再不跟随能恢复；运动中后右（ID 3）停发反馈，约 100 ms 后锁住、0x200 全 0。
- 反向对照：同一份测试换成 Chassis_test 的 `robot.c`（C 板版，没对调），69 项里 35 项失败（0x110 的过滤器配在 CAN1、电机注册在 CAN2、0x200 从 CAN2 发等），说明这些检查能分出 CAN 有没有接反。
- 底盘模块本身（四种模式、斜坡、坐标变换、逆运动学、掉线锁定）没改，以 CarSim 和 `Chassis_test/notes.md` 里的测试为准；CarSim 编的是 Chassis_test 那份 `Infantry_Chassis.c`，和这边逐字节相同。

## 以前跑的：M2006 上板测试（2026-11-09，11-11 已换成底盘程序）

下面是当时的记录。要再跑这个测试，`robot.c` 和 `CMakeLists.txt` 从提交 `39c245d` 里取。注意那次提交里 `M2006_TEST_TARGET_RPM` 是 5000，不是下面表里的 500：注释"输出轴约 13.9 rpm"和下面的上板记录都是按 500 写的，什么时候改成 5000 的没有记录。

用户要求：去掉 main 之前的逻辑，注册一个 M2006，ID 为 1，速度控制到 500。总线先说 CAN2，随后改成 CAN1；电机经分电板接到 CAN2 以后，又改回 CAN2。

- **代码**：`App/robot.c` 整个换成了测试（`robot.h`、main.c 没动）。
  - `Robot_Init`：CAN2 的 manager `robot_can2` → `DJI_M2006_Register`（ID 1，0x200 槽位 0）→ `MotorControl_Init` → 切速度模式 → 目标 500 → 启动 CAN2。CAN2 的大疆过滤器是组 14，manager 按 `Instance` 自己选。先切模式再给目标，因为 `MotorControl_SetMode` 会把目标清零。
  - `Robot_Loop`：每 1 ms 调一次 `MotorControl_Update`，再 `SendAll` 发 0x200。电机 100 ms 没反馈时输出 0，这是电机层自带的。
  - 接收回调只把 `hcan == &hcan2` 的帧交给 manager。换总线时这里也要改：只改 `DJI_MotorManager_Init` 那一行的话，反馈根本进不来，电机会一直被判掉线。
  - CAN1 没有建 manager，也没启动。`MX_CAN1_Init` 照常跑，因为 .ioc 没改。
  - 换总线只改 robot.c 里的四处：`hcan1` / `hcan2`、manager 变量名、接收回调的判断、注释。
- **参数**（robot.c 开头的宏）：

  | 宏 | 值 | 说明 |
  |---|---|---|
  | `M2006_TEST_ESC_ID` | 1 | C610 电调 ID |
  | `M2006_TEST_TARGET_RPM` | 500 | 转子 rpm，和电机层的单位一样；减速比 36，输出轴约 13.9 rpm |
  | `M2006_TEST_CURRENT_LIMIT` | 2000 | C610 的 ±10000 对应 ±10 A，这里是 2 A |
  | `M2006_TEST_SPEED_KP/KI/KD` | 3 / 20 / 0 | **没调过** |

- **速度环参数的来历**：用的是 DJI 驱动工程（`C:\Clion\DJI_Motor_Driver`）测 M3508 时的起点。
  - PID.c 的积分是 Ki × ∫e·dt（按秒算），所以 Ki 20 就相当于 `motor_control.c` 里那个没被用到的 `MOTOR_CONTROL_SPEED_KI 0.02` 按每拍累加的写法（0.02 × 1000 Hz）。
  - `C:\Clion\F405_M2006_CAN1`（今天建的手写工程，没有 .ioc）写的是 Ki 0.02，配上这个 PID.c，积分几乎为零。
  - 积分项被电机层限在 ±1000（1 A）。
- **调试器里看**：
  - 反馈：`robot_m2006.feedback_count`（涨就说明收到反馈）、`robot_m2006.speed_rpm`。
  - 输出：`robot_m2006.output_current`。
  - 目标：`robot_m2006.speed.target_rpm`，可以直接改。
- **接线**：
  - 板子接 24 V，CAN 收发器的 5 V 只能由 24 V 降压得到；C610 也要 24 V。
  - 现在 C610 经分电板接 CN8 或 CN9（CAN2，GH 4P）：3 CANH、4 CANL、2 GND，**1 脚是这块板的 5 V，不要接到分电板上**（接了会把 5 V 拉低，两路 CAN 都罢工，见「上板记录」）。板子这头有 120 Ω（R11）。
  - 改回 CAN1 的话，C610 接 CN7 或 CN15（GH 1.25 2P）：1 CANL、2 CANH。线序和 C 板 CAN1、C620 自带的 2-pin CAN 线一样；C610 的线没核对过。板子这头有 120 Ω（R10）。
  - 电调 ID 设成 1。设置方法以 C610 手册为准，`docs/硬件资料/` 里还没有 C610 手册。
- **注意**：上电后只要收到反馈电机就会自己转，所以先固定好、保持空载。如果一闭环就抖或啸叫，先把 Kp 降到 1~2。

主机检查（2026-11-09，测试代码在临时目录，没进仓库）：编译了 robot.c 原文件，加上 Shared 的驱动、motor_control、PID 原文件，CAN 用桩函数。

- 结果：
  - 只启动了 CAN1，大疆过滤器配在 CAN1 的组 0。
  - M2006 的反馈 ID 是 0x201，控制帧 0x200、槽位 0。
  - 切模式后目标 500 还在。
  - 没收到反馈时每 1 ms 发一帧全 0 的 0x200，CAN2 上不发。
  - CAN2 来的帧不处理。
  - 第一拍电流 1510（3 × 500 + 积分 10），其他槽位为 0。
  - 停止反馈 100 ms 时还在出力，第 101 ms 输出归 0。
- 闭环用的是粗模型（转子 rpm' = A × 电流 − 2 × rpm），A 是估出来的，没有实测：
  - A = 95 rpm/s 每单位（按估计的转子惯量）：稳在 500，峰值 508。
  - A = 477（惯量只有估计值的 1/5）：先冲到 720 再回到 500。
  - 只说明方向和收敛没问题，参数要上板调。
- 改到 CAN1 以后重跑了一遍，结果一样，0 个失败。
- 改回 CAN2 以后又重跑了一遍：只启动了 CAN2，过滤器在 CAN2 的组 14，0x200 只从 CAN2 发，CAN1 的帧不处理。其余结果一样，0 个失败。

恢复成底盘程序的办法原来写在这里（拷 Chassis_test 的 App 五个文件和 CMakeLists.txt），2026-11-11 已经按它做了，另外按整车接线对调了 CAN，见「现在跑的：底盘程序」。

## 和 Chassis_test 的区别

| 文件 | 区别 |
|---|---|
| `Chassis_3508.ioc`（2026-12-13 以前叫 `F405_Project.ioc`） | 芯片 STM32F405RGTx（LQFP64）。<br>HSE 8 MHz、PLLM 4（C 板 12 MHz、PLLM 6）；其余时钟一样：SYSCLK 168 MHz、APB1 42 MHz、APB2 84 MHz、PLLQ 4。<br>CAN 配置：分频 3 / BS1 9 / BS2 4 = 1 Mbps，开自动离线恢复，RX0 中断优先级 0，这些一样；**两路都开了自动重发**（2026-11-11，Chassis_test 没开）；**CAN1 的位时序 2026-11-24 改成分频 2 / BS1 16 / BS2 4 / SJW 4**（还是 1 Mbps，采样点约 81%，见最后一节），CAN2 没变。<br>CAN1 引脚 PB8 RX / PB9 TX（C 板 PD0/PD1），CAN2 引脚 PB12 RX / PB13 TX（C 板 PB5/PB6）。<br>多了 PC1 `CAN1_STB`、PC2 `CAN2_STB` 两个推挽输出，初始低电平，见「上板前要知道的」第 1 条 |
| 生成的代码 | `can.c` 差引脚、`AutoRetransmission` 和 CAN1 的位时序。<br>`gpio.c` 多了 STB 两个引脚，`main.h` 多了它们的宏。<br>`main.c` 只差 `PLLM = 4`。<br>`stm32f4xx_hal_conf.h` 的 `HSE_VALUE` 是 8000000。<br>启动文件、链接脚本、`STM32F405xx` 宏、`stm32f405xx.h` 换成 F405 的 |
| `App/robot.c` | 两路 CAN 对调（2026-11-11，按整车接线）：`Infantry_Chassis_Init(&robot_can1)`（C 板版是 `robot_can2`）；`ChassisLink_Init(&hcan2)`（C 板版是 `hcan1`）；接收回调里 `ChassisLink_ProcessRxFrame` 在 CAN2 那一支（C 板版在 CAN1）。这三处的注释跟着改了。<br>2026-12-04 起还多了 CAN2 上的 yaw RS05：`robot_can2` 换成只收不发的 RS05 manager，`Robot_Loop` 用 yaw 的应答算云台相对角、yaw 掉线 RELAX（Chassis_test 配的是 GM6020 云台，还用 0x110 里的角） |
| `CMakeLists.txt` | 工程名 `Chassis_3508`（2026-12-13 以前是 `F405_Project`）。工程在仓库根目录下两层，`SHARED_DIR` 是 `../../Shared`，和 Chassis_test 一样（2026-12-13 以前在根目录下一层，是 `../Shared`；12-13 ~ 12-14 在 `F405_Project/Chassis_test/` 下，是 `../../../Shared`）。2026-11-17 起多编 IMU（ins、BMI088、Attitude、IST8310）和 USB 波形；2026-12-04 起多编 `rs05.c`，include 路径多了 RS05 驱动和云台工程的 gimbal 目录（只为 `gimbal_config.h`） |

一样的部分：`App/` 里 `robot.h` 和底盘模块三个文件（`Infantry_Chassis.c/.h`、`chassis_config.h`）、其余 Core 文件、Drivers 的文件列表（只差芯片头文件）、`CMakePresets.json`。

### 两个工程怎么保持一致

两边不会自动同步。
- 底盘模块三个文件两边要一样：哪边改了，另一边跟着改。CarSim（整车主机仿真）编的是 Chassis_test 那份，所以改了要在 Chassis_test 里跑 CarSim。
- `robot.c` 两边按各自的板子分 CAN，只有上表那几处不同（CAN 对调三处；2026-12-04 起这边还有 CAN2 上的 yaw RS05）。别的改动（比如以后换指令源、加模块）两边都要改，改完再对一遍。
- .ioc 两边芯片不同，没法直接 diff；Chassis_test 加了外设，这边要按下面的引脚表在 CubeMX 里重新选引脚。
- 2026-12-13 起还有同级的 `Chassis_JM`（同一块板，电机换 JM）：.ioc 只差工程名，底盘逻辑（模式、斜坡、坐标变换、逆运动学、掉线锁定）两边要一样，只有电机那一层不同。改了底盘逻辑三边都要对一遍。

```bash
cd /c/Project/RM_Infantry
diff -r --strip-trailing-cr Chassis/Chassis_test/App Chassis/Chassis_3508/App   # robot.c 对调 CAN 和 CAN2 上的 yaw RS05；这边多 ins/、USB/
diff --strip-trailing-cr Chassis/Chassis_test/CMakeLists.txt Chassis/Chassis_3508/CMakeLists.txt   # 工程名，这边多编 IMU、USB、rs05.c 和 gimbal 目录
diff -r --strip-trailing-cr Chassis/Chassis_3508/App Chassis/Chassis_JM/App   # 应该只差电机那一层（12-13 刚复制时完全一样）
```

## 这块板的硬件（2026-11-09 按网表整理，还没对照实物）

| 功能 | 引脚 / 器件 | 备注 |
|---|---|---|
| 主控 | STM32F405RGT6（LQFP64） | 1 MB Flash、192 KB RAM（含 64 KB CCM），和 C 板的 F407IGH6 一样 |
| 晶振 | HSE 8 MHz（X1，负载电容 20 pF） | 没有 32.768 kHz 低速晶振（PC14/PC15 悬空） |
| SWD | CN5（Molex PicoBlade 1.25 mm 4P）：1 SWDIO（PA13）、2 SWCLK（PA14）、3 GND、4 3.3 V | 4 脚接的是板子的 3.3 V |
| 复位 / 启动 | SW1 按键接 NRST（R25 10 k 上拉）；BOOT0 经 R9 10 k 下拉 | 没有用户按键 |
| CAN1 | PB8 RX / PB9 TX → U3 TJA1044GTK/3，STB 接 PC1。插座 CN7、CN15（GH 1.25 2P）：1 CANL、2 CANH | 线序和 C 板的 CAN1 一样。R10 120 Ω 板载终端，没有开关 |
| CAN2 | PB12 RX / PB13 TX → U4 TJA1044GTK/3，STB 接 PC2。插座 CN8、CN9（GH 4P）：1 5V、2 GND、3 CANH、4 CANL | 线序和 C 板的 CAN2 一样。R11 120 Ω 板载终端 |
| BMI088 | SPI1：PA5 SCK / PA7 MOSI / PA6 MISO（SDO1、SDO2 并在一起）。片选：加速度计 PA4、陀螺仪 PC3。INT1（加速度计）接 PC0，INT3（陀螺仪）接 PC4；INT2、INT4 没接 | 和 C 板不一样：C 板 SPI1 是 PB3/PA7/PB4，陀螺仪片选 PB0，中断在 PC4/PC5。这块板没有加热电阻，也没有 IST8310 |
| DBUS | H1（1 5V、2 GND、3 DBUS）→ R16 100 k 下拉 → U6 SN74LVC1G14 反相 → USART3_RX PB11 | 和 C 板一样是硬件反相 |
| 串口 | USART1：PA9 TX / PA10 RX → CN10。USART2：PA2 TX / PA3 RX → CN11。两个都是 GH 4P：1 接 MCU 的 RX、2 接 MCU 的 TX、3 GND、4 5V | 丝印上的编号以实物为准 |
| RS485 ×2 | UART4（PA0 TX / PA1 RX）→ U8 SIT3088，RE#/DE 并在一起接 PC8，A/B 接 CN14 的 3、4 脚。USART6（PC6 TX / PC7 RX）→ U9 SIT3088，RE#/DE 接 PD2，A/B 接 CN13 | 收发器是 3.3 V 供电；DI、RO 各有 5.1 k 上拉；R15、R14 120 Ω 板载终端。CN13、CN14：1 5V、2 GND、3 A、4 B |
| USB | Type-C，PA11 DM / PA12 DP；CC1、CC2 各 5.1 k 下拉 | **VBUS 没有接到板上任何地方** |
| 电源 | 24 V（XT30：CN1、CN2 母座，CN4 公座，三个并联）→ U1 TPS54540 → 5 V → U7 SY8089 → 3.3 V；24 V 上并了 D1 SMBJ30CA（TVS 管） | 两个 TJA1044 的 VCC 和各插座的 5V 都来自这路 5 V，只能由 24 V 降压得到。XT30 直接接 VCC_BAT / GND：没有保险丝、没有防反接、没有缓启动。整车第一版（2026-11-11）电池 → 3508 分电板 → 这块板（一个 XT30 进）→ 另一个 XT30 出 → CAN2 / RS05 总线分电板 → yaw RS05 和滑环，给云台、yaw 的电都从这块板穿过去（根目录 notes 第 4 节「滑环、电源」） |
| 网表里只连到 MCU 的网络 | TIM3_CH1~4（PB4、PB5、PB0、PB1）、TIM12_CH1/2（PB14、PB15）、UART3_TX（PB10）、I2C3（PA8 SCL、PC9 SDA）、SPI3（PA15 CS、PC10 SCK、PC11 MISO、PC12 MOSI） | 起了网络名，但网表里没接到任何插座或器件。板上有没有做成焊盘，要看实物或 PCB |
| 没接 | PC13、PC14、PC15、PC5、PB2、PB3、PB6、PB7；CN6（XT30）两个脚都没接 | |
| 没有 | LED、蜂鸣器、用户按键、电池电压检测、IMU 加热 | 调试只能靠调试器看变量（以后可加 USB 虚拟串口） |

## 上板前要知道的（和 C 板不一样的地方）

1. **CAN 收发器的 STB 由 MCU 控制。** C 板上 STB 直接接地；这块板接在 PC1、PC2。TJA1044 手册（NXP Rev. 8.0，7.1 节、7.3.2 节）的规定：
   - STB 低电平是正常模式；高电平是待机，待机时不能发送，也不能正常接收。
   - STB 内部上拉，悬空就是待机。

   所以 .ioc 里 PC1、PC2 必须是输出、初始低电平。现在 `MX_GPIO_Init` 在 CAN 初始化之前就把它们拉低了。以后改 .ioc 别删这两个引脚：删了编译不会报错，但两路 CAN 都不通。复位后到 `MX_GPIO_Init` 之前 STB 是悬空的，收发器处于待机，不会往总线上发东西；从待机切到正常最长 47 µs，而 CAN 要到 `Robot_Init` 里才启动，早就过了这个时间。
2. **只接 DAPLink 时 CAN 不能用。** 收发器的 VCC 是 5 V，只能由 24 V 降压得到，USB 的 VBUS 也没接。TJA1044 手册 7.3.3 节：VCC 欠压时进待机，不管 STB 是什么电平。这一点和 C 板只接调试器时一样（根目录 notes 第 5 节），要接 24 V。
3. **只插 USB 板子不上电。** 以后做 USB 虚拟串口也要接 24 V；还要把 PLLQ 改成 7（现在是 4，即 84 MHz，和 C 板一样）。USB 没有 VBUS 检测，CubeMX 里 VBUS sensing 保持关闭。
4. **下载。** CLion 打开 `Chassis/Chassis_3508`，照 Chassis_test 建「OpenOCD 下载并运行」配置。DAPLink 的 board config 用同一个 `D:\OpenOCD_Config\DAPLink\stm32f4.cfg`（用的是通用的 `target/stm32f4x.cfg`，F405 也适用）。SWD 线按 CN5 的线序接（1 SWDIO、2 SWCLK、3 GND、4 3V3），和 C 板的接口不一定一样，接之前先核对。
5. **以后要用 BMI088 时：**
   - SPI1 引脚是 PA5/PA6/PA7。
   - .ioc 里把 PA4、PC3 的标签起成 `BMI088_ACC_CS`、`BMI088_GYRO_CS`，生成的 `main.h` 宏就会覆盖 `Shared/Devices/BMI088/BMI088.h` 里 C 板的默认值（那里有 `#ifndef`）。
   - 底盘现在不用 IMU，没配置。

## 工程是怎么建的（2026-11-09）

1. 网表是 JSON。用 Python 读出每个器件 `pinInfoMap` 里的网络名，得到 MCU 每个引脚接到哪里（脚本放在临时目录，没进仓库），整理成上面的表。
2. .ioc 的做法：
   - 以队友那份 F405 .ioc（CubeMX 6.15.0）为底，芯片相关的行保留。
   - 照 Chassis_test.ioc 加上 CAN1/CAN2、NVIC、RCC、Project Manager 的设置；Code Generator 只拷用到的库（`LibraryCopy=1`），Drivers 共 76 个文件、6.3 MB。
   - 引脚按上表改，再加上 PC1、PC2。
   - 在空目录里用 CubeMX 6.15 命令行生成（做法见 Chassis_test/notes.md「工程是怎么建的」），再整体替换原来生成的文件；`405板子的网表.enet` 没动。
   - CubeMX 回写 .ioc 时只多了一行 `RCC.EthernetFreq_Value`。
3. CubeMX 加载时报了 3 条 `OptionalMessage_ERROR`：`VP_RIF_VS_RIF1`；`48MHZClocksFreq_Value`（84 MHz）；`RTCHSEDivFreq_Value`（4 MHz）。用同一个 CubeMX 加载 Chassis_test.ioc 也报这三条（RTC 那条是 6 MHz）。生成的代码不受影响，因为 48 MHz 和 RTC 这两路时钟都没用。
4. App 五个文件和顶层 CMakeLists.txt 从 Chassis_test 复制过来。Chassis_test 当时没有未提交的改动，内容就是 `989ac1e` 那次提交的。CMakeLists 改了工程名和 `SHARED_DIR`；main.c 的 USER CODE 段加了 `#include "robot.h"`、`Robot_Init()`、`Robot_Loop()`，和 Chassis_test 一样。
5. 编译：`cmake --preset Debug`，再 `cmake --build --preset Debug`，输出 `build/Debug/F405_Project.elf`。

## 上板验收（建议顺序，第 1~3 步只要这块板 + 24 V）

1. 接 24 V 和 DAPLink，下载并运行。程序没停在 `Error_Handler`（HSE 起振失败会停在那里），`SystemCoreClock` 是 168000000。
2. STB：PC1、PC2 是低电平。可以在调试器里看 `GPIOC->ODR` 的 bit1、bit2，也可以用万用表量 U3、U4 的 8 脚。
3. CAN1（底盘电机）：收发 2026-11-09 用 M2006 测试验过（那时程序用 CAN1，M2006 平均稳在 500 rpm）。底盘程序：
   - 不接电机时每 1 ms 发一帧全 0 的 0x200；用 USB-CAN 接 CN7 或 CN15 能看到（USB-CAN 会应答）。
   - 接上四个 C620（ID 1 前右、2 后右、3 后左、4 前左）后，`chassis_motors[0..3].feedback_count` 都在涨；手转轮子，`speed_rpm` 跟着变（RELAX，电机不出力）。`chassis_motors[0..3]` 是前左、前右、后右、后左，即 ID 4、1、2、3。
   - `feedback_count` 不涨时依次查：24 V、PC1 是不是低电平（第 2 步）、CANH / CANL 有没有接反、电调 ID。
4. CAN2（板间）：云台 C 板发 0x110，这块板收到，见 Chassis_test/notes.md「上板步骤与验收」第 3 步、Gimbal_test/notes.md「板间通信」的验收。整车上走 CN8 → CAN2 / RS05 总线分电板 → 滑环 → C 板 CAN1，只接 2 GND、3 CANH、4 CANL，1 脚（5 V）空着（根目录 notes 第 4 节「走线」）。
   - 收到了：`chassis_link_tick` 跟着 HAL tick 走，`chassis_cmd` 跟着云台板的指令变。
   - 收不到时依次查：PC2 是不是低电平、CN8 的线序、滑环里的 CANH、CANL；断电量 CANH–CANL 应约 60 Ω。云台没电时（滑环的 XT 没接好）C 板不发，也收不到。
   - CAN2 重焊后只验过往空总线上发（LEC 3），这是它第一次真收。
5. 接电机以后按 Chassis_test/notes.md「上板步骤与验收」做（那边写的"接 CAN2"在这块板上是 CAN1）。

## 上板记录

### 2026-11-09 第一次上板：M2006 不转（原因还没最终确认）

用 OpenOCD（DAPLink，`D:\OpenOCD_Config\DAPLink\stm32f4.cfg`）连上，不复位、不停核，直接读内存和寄存器。最后只停核一下看 PC，然后恢复运行。脚本放在临时目录，没进仓库。

- **软件这边都对**：
  - 程序在跑：`uwTick` 200 ms 涨了 205；PC 在 `Robot_Loop` 里，处于 Thread 模式，没有进异常。
  - 时钟：`SystemCoreClock` = 168000000，HSE、PLL 都已就绪，PLLM 4 / PLLN 168 / PLLQ 4，APB1 4 分频。
  - 引脚：PC1、PC2 是输出低；PB8/PB9、PB12/PB13 是 AF9。
  - CAN1：BTR 0x00380002（1 Mbps），ABOM、NART 都开了；过滤器组 0 收 0x200~0x20F；FIFO0 中断已开。
  - `robot_m2006`：类型、速度模式、ID 1、目标 500、限幅 2000、PID 3/20/0 都对。
- **CAN1 一直在 bus-off 和错误被动之间来回**：
  - 恢复以后一发送就出错，有位错误（LEC 4，发隐性读到显性）和格式错误（LEC 2）。TEC 很快涨到 232，接着又进 bus-off；之后 REC 慢慢数到 128 才恢复，要几百毫秒。
  - 三个发送邮箱都是 TERR，一次 TXOK 都没有。
  - 从来没收到过一帧：接收邮箱里是上电后的随机值。`feedback_count` = 0，所以输出电流一直是 0。
- **CAN1_RX 引脚** 1.5 s 内采样 2000 次，963 次是显性。总线上有节点几乎不停地在发，应该是 C610 一直收不到应答、一直在重发。
- **CAN2**（没接东西）：用寄存器发了一帧测试帧（ID 0x123、DLC 0、不重发），发完放回初始化模式。
  - 结果是 LEC 5（发显性、读回隐性），TEC 一次到 136：错误标志的每一位也读不回来，每次加 8，一直加到错误被动。
  - 如果 U4 能驱动总线，空总线上应该只报"没有应答"（LEC 3、TEC 8）。所以 U4 也没往总线上驱动。
- **推断（待确认）**：两个收发器都发不出去，而 MCU 给的 STB 都是低。它们的共同点是 5 V（VCC）。TJA1044 手册 7.3.3 节：VCC 欠压时进待机，不管 STB；待机时低功耗接收器由 VIO 供电，RXD 还会跟着总线变，所以 CAN1_RX 能看到 C610 的帧。所以板子的 5 V 应该没到 5 V。可能是只接了 DAPLink、没接 24 V，也可能是 5 V 降压（U1 TPS54540）没工作。
- **用户确认（同日）**：XT30 上接了 24 V，TJA1044 的 5 V 也正常。所以上面"5 V 没有"的推断不成立。
- **CAN1 静默模式实验**（同日）：用寄存器把 CAN1 临时切到静默模式（BTR.SILM，只收不发、应答只在内部给自己），约 0.5 s 后恢复正常模式。
  - 结果：REC 一直是 255，LEC 一直是 2（格式错误），一帧都没收进 FIFO，`feedback_count` 不变。
  - C610 一直没人应答，应该早就是错误被动了，它的帧对接收方是完整有效的。这时还是一帧都解不出来，说明接收方向也坏了，不只是发送。
- **推断（待确认）**：发不出去，加上接收能看到电平在变（CAN1_RX 一半时间是显性）但解不出帧，正是 TJA1044 处于待机时的表现：发送器关闭，RXD 由低功耗唤醒接收器给出，跟不上 1 Mbps。5 V 正常时会进待机，就只剩芯片第 8 脚（STB）实际不是低电平这一个原因。MCU 这边 PC1、PC2 输出低、读回来也是 0，所以问题应该在 MCU 引脚到芯片之间（走线、焊接），或者在芯片本身（方向贴反、焊接不良、料不对）。两片同时这样，更像同一个设计或装配问题。
- **要量的**（板子接 24 V、程序在跑）：
  1. U3、U4 的 8 脚（STB）对地：应该接近 0 V。如果是 3.3 V 左右，就是 STB 没接上（MCU 是 LQFP64 的 9、10 脚）。
  2. CAN2 什么都不接时，CN8 的 3 脚（CANH）、4 脚（CANL）对地：正常模式应在 2.5 V 左右；待机时手册说总线被偏置到地，接近 0 V。
  3. 对照丝印，看两片 TJA1044 的 1 脚方向。
- **确认（同日）**：用户用电压表量 U3 的 STB（红表笔接 STB、黑表笔接 GND），电机马上转了。
  - 事后读状态：表笔碰着的那段时间里，CAN1 一共收到 6071 帧 0x201，按 1 kHz 算约 6 s。C610 的 ID 确实是 1。
  - 拿开表笔以后，`feedback_count` 不再增加，CAN1 又回到错误被动（TEC 88、REC 255），电机层判断掉线，输出归 0。
  - 结论：U3 第 8 脚（STB）平时没有被 PC1 拉低，所以收发器一直在待机；表笔碰上去时 STB 临时变低才恢复。可能是表笔压住了没焊好的脚，也可能是表笔同时碰到了旁边的接地焊盘。U4 在 CAN2 测试里的表现一样，应该也是同样的问题，还没单独验证。**软件不用改。**
- **用户量通断（同日）**：MCU 9 脚（PC1）到 U3 8 脚是通的。不过 HVSON8 的引脚在芯片底下，表笔只能碰到伸出芯片的焊盘，所以这只说明焊盘到 MCU 这段走线是好的，芯片引脚和焊盘之间焊没焊上，这样量不出来。
- **用 MCU 测芯片每个脚有没有焊上**（同日，OpenOCD 改 GPIO 寄存器，测完都恢复了）。原理：TJA1044 的 TXD、STB 内部有上拉到 VIO（手册 7.3.2 节，约 1~15 µA）；RXD 是推挽输出，空闲时为高。
  - STB：PC1 / PC2 先输出低，再改成浮空输入，看会不会被拉高。
  - TXD：PB9 / PB13 先当普通 GPIO 输出低，再改成浮空输入，看会不会被拉高。
  - RXD：PB8 / PB12 打开 MCU 内部下拉，看芯片能不能把它顶成高电平。

  | 芯片 | 1 脚 TXD | 4 脚 RXD | 5 脚 VIO（看上拉在不在） | 8 脚 STB |
  |---|---|---|---|---|
  | U3（CAN1） | 有上拉 ✓ | 能顶住下拉 ✓ | ✓ | 浮空 262 ms 一直是 0，没有上拉 ✗ |
  | U4（CAN2） | 浮空一直是 0 ✗ | 200 次都是 0 ✗ | ✓（STB 有上拉） | 有上拉 ✓ |

  - U3 只有 8 脚（STB）没焊上。CANH/CANL 是好的，因为它的低功耗接收器看得到 C610 的帧。这和"表笔一压 STB 就转"吻合。
  - U4 的 1、4 脚没接上，5、8 脚是好的。HVSON8 的 1~4 脚在一边、5~8 脚在另一边，所以 U4 很可能整个 1~4 脚那一边都没焊上，包括 2 脚 GND、3 脚 VCC。
  - 板子只量了 U3 的 5 V。U4 的 VCC 引脚有没有焊上，这个方法测不出来。
- **修法**：两片 TJA1044 都重新焊。用热风枪加助焊剂，底部的散热焊盘（EP，接 GND）也要焊上。U3 补 8 脚；U4 至少补 1~4 脚，最好整片重焊。光把焊盘接到 GND 没用：断的是芯片引脚和焊盘之间。
- **修完再测一遍**：上面三种测法，正常时应该是 STB、TXD 浮空读 1，RXD 在下拉下读 1。然后让 M2006 跑，连续采样 `speed_rpm` 和 `output_current` 看速度环。之前只有掉线前最后一帧的 567 rpm 一个样本，判断不了稳不稳。

### 2026-11-09 重焊以后（用户重焊了两片 TJA1044）

先确认板子里的 Flash 和 `build/Debug/F405_Project.elf`（16:19 编的）一致：读 `Robot_Loop` 开头 4 个字对比。

- **CAN1（U3）修好了，M2006 转起来了**：
  - CAN1 的 TEC、REC、LEC 都是 0；发送邮箱是 TXOK；1 s 收到 1015~1021 帧 0x201（1 kHz）。
  - 速度环（读 `robot_m2006`，没停核）：

    | 采样方式 | 时间跨度 | 转速平均 | 标准差 | 范围 | 电流平均 / 范围 |
    |---|---|---|---|---|---|
    | 连续读，约 2 ms 一次，150 次 | 0.33 s | 473 | 54 | 351~607 | 481 / 44~913 |
    | 每 50 ms 一次，60 次 | 3.7 s | 503 | 50 | 391~640 | 331 / −42~706 |

  - 平均值稳在 500 附近，但波动约 ±10%，相邻两次采样（约 2 ms）就能差 100 rpm。电流和转速反着变，是 P 项在响应。
  - 分不清是反馈噪声（转子 500 rpm 只有每秒 8.3 圈，低速时电调算的转速会抖，减速箱也有齿槽脉动）还是 Kp 3 偏大引起的小振荡。可以在调试器里直接改 `robot_m2006.speed.pid.Kp`（比如 1.5、1），看标准差变不变：Kp 降了波动也跟着降，说明是增益偏大；基本不变，就是反馈本身的噪声。
- **CAN2（U4）还没好**：
  - STB（PC2）、TXD（PB13）浮空都会被拉回 1，现在焊上了（重焊前 TXD 是 0）。
  - RXD（PB12）在空总线上自己在跳：不加上下拉 60% 高；加 MCU 下拉还是约 60% 高；加 MCU 上拉 100% 高。说明 RXD 输出高电平有力，拉低很弱。
  - CAN2 测试帧还是 LEC 5、TEC 136。
  - 推断：U4 的地没接上，即 2 脚 GND 和底部散热焊盘 EP（9 脚）。没有地，RXD 输出级的下管拉不低，发送也不会工作；STB、TXD 的上拉接在 VIO 上，所以照样好。3 脚 VCC 有没有焊上，这个方法测不出来。
  - 修法：U4 再焊一次，重点是底部的 EP（要在焊盘上加锡、用热风焊，烙铁很难焊到）和 2、3 脚。现在的 M2006 测试不用 CAN2；底盘版的电机在 CAN2 上，那之前要修好。

### 2026-11-09 U4 再焊以后

- 板子刚重新上电（运行约 37 s），Flash 和 ELF 一致。
- **两片芯片的信号脚都好了**：
  - U3：STB、TXD 浮空都会被拉回 1；RXD 不管加不加上下拉，都稳定是 1。
  - U4：同上，RXD 不再乱跳。
- **但两片都发不出去**：
  - CAN2 测试帧还是 LEC 5、TEC 136。
  - CAN1 又回到最开始的样子：TEC 192~240、LEC 5、进 bus-off，上电以来一帧反馈都没收到。
  - CAN1_RX 采样 1000 次全是 1。重焊前 C610 一直在重发，线上约一半时间是显性；现在 C610 不出声了。
- **推断**：两片同时发不出去，C610 也不出声，最像这次上电没接 24 V：板子只靠 DAPLink 的 3.3 V 在跑，收发器没有 5 V，C610 也没电。VCC（3 脚）和 GND（2 脚、EP）这几个脚用 MCU 测不出来，所以也不能排除重焊时伤到了 5 V 这一路。
- **要查**：XT30 的 24 V 接上了没有；C610 的灯亮不亮；量 CN8 的 1 脚、U3 和 U4 的 3 脚是不是 5 V。
- **用户确认（同日）**：24 V 接着，C610 的灯也亮，所以不是没上电。
  - 改为怀疑 CANH 和 CANL 短路。短路时总线建立不起压差，我们发显性读回隐性（LEC 5）；C610 发的帧在线上也看不到，它一直出错，可能就此 bus-off、不发了。热风重焊时，容易在 6、7 脚（CANL、CANH）之间连锡，或者把旁边的 U3 吹动。
  - 也可能是 5 V 被短到地，比如 2、3 脚（GND、VCC）连锡。但那样 C610 应该还在重发，接收脚能看到动静，所以可能性小一些。
  - 待量：断电时 CN7 的 1、2 脚之间、CN8 的 3、4 脚之间的电阻（正常约 120 Ω，C610 也带终端电阻时约 60 Ω；接近 0 Ω 就是短路）；通电时 U3、U4 的 3 脚和 CN8 的 1 脚的电压；放大镜看 6、7 脚和 2、3 脚有没有连锡。

### 2026-11-09 重测 CAN2：两路都好了

- 板子这段时间没有重启：运行时间从上一次测时的 75 s，一直涨到这次的 227 s。
- **CAN1**：TEC、REC、LEC 都是 0，0.5 s 收到 518 帧（1 kHz）。CAN1_RX 约 17% 的时间是显性，是我们的 0x200 和 C610 的反馈，属于正常通信。M2006 在转。
- **CAN2（U4）**：STB、TXD 浮空读 1；RXD 不管加上拉还是下拉都稳定是 1。测试帧报 **LEC 3（没有应答）**：自己发的帧完整读回来了，只是 CAN2 上没有别的节点应答，这是 U4 正常时应有的结果。TEC 停在之前的 136，因为错误被动时，按协议应答错误不再加计数。
- **上一次两路都不行的原因**：按累计帧数 126300 倒推，CAN1 是上电后约 101 s 才开始收到反馈的，那时板子没有重启、程序也没改。最可能是那时 24 V 还没接上：板子只靠 DAPLink 供电，收发器没有 5 V，C610 也没电，线上就没有动静。上面怀疑的 CANH-CANL 短路，现在看不需要。
- **结论**：两片 TJA1044 都是焊接问题，重焊后都正常了：U3 是 8 脚，U4 是 1、4 脚，以及地。软件没改过。
- 还没验的：CAN2 上真的接一个电调收发（现在只验了自己发、自己读回）。底盘版的电机在 CAN2 上，到时候一接就能看出来；想现在验，可以把 robot.c 里的 `hcan1` / `robot_can1` 临时换成 CAN2，电机接 CN8 或 CN9。

### 2026-11-09 CAN2 接分电板（分电板上接了电调）以后

- 用户把 CAN2 接到分电板上，分电板接了电调，让我测 CAN2。我没改程序，用寄存器测：临时用过滤器组 14 全收，CAN2 退出初始化模式后直接读 FIFO0，再发一帧测试帧，最后都恢复原状。
- **结果是两路都发不出去**：
  - CAN2：接收脚一直是 1，一帧都没收到；测试帧报 LEC 5，TEC 从 136 涨到 144。
  - CAN1：TEC 184~240、LEC 5，CAN1_RX 一直是 1。
- **断的时间**：最后一帧 0x201 是在上电后 318.5 s 收到的（`last_feedback_tick`）。反馈从约 101 s 到 318.5 s 一直没断，共 218197 帧；板子一直没重启。所以 318.5 s 时出了事，应该就是接分电板或者挪线的时候。
- **推断（待确认）**：
  - CAN1 断开后报的是 LEC 5（发不出去），不是 LEC 3（没人应答），说明那时 U3 没了 5 V；U4 也一样。两条总线都没动静，和没接 24 V 时一模一样。
  - 可能是接线时 24 V 断了；也可能是分电板接上 CN8 以后把 5 V 拉垮了。CN8/CN9 是 1 脚 5V、2 脚 GND、3 脚 CANH、4 脚 CANL，分电板那头线序不一样的话可能短路，甚至伤到板子。
- **要查**：先把分电板的 CAN 线从 CN8 拔下来；看 XT30 的 24 V 还在不在；量 CN8 的 1 脚是不是 5 V；对照分电板 CAN 口的线序，一致了再接。
- **用户说"接上了"以后再测**（运行到 646 s，没重启）：和上一次一样。CAN1 是 LEC 5、TEC 208~240，318.5 s 以后再也没收到 0x201；CAN2 收不到帧，测试帧也是 LEC 5。U3 的 STB、TXD、RXD 都测过是好的，STB 也被拉低，这种情况下 CAN1 什么都不接也该报 LEC 3。现在报 LEC 5，所以收发器的 5 V 仍然没有。用户还没报 5 V 的读数。
  - 待量：接着分电板时 CN8 的 1 脚对 GND 的电压。不是 5 V 就拔掉分电板再量：拔了就恢复，说明分电板线序不对，把 5 V 拉垮了；拔了还是没有，就要确认 24 V 接的是这块板自己的 XT30，再查 U1（TPS54540）。
- **用户量了（同日）**：CN8 的 1 脚不到 5 V，具体读数和是否接着分电板还没报。所以两路 CAN 都发不出去，是收发器 5 V 欠压，进了待机。
  - 注意：3.3 V 那一路有电时（比如 DAPLink 在供电），即使 U1 不工作，5 V 线也会被倒灌到两三伏，所以读数不一定是 0。
- **找到了（同日）**：用户把分电板的 CAN 线从 CN8 拔掉，5 V 马上恢复。
  - 再测（运行到 868 s，没重启）：CAN1 测试帧报 LEC 3（没人应答，C610 已经挪到分电板上了）；CAN2 测试帧也报 LEC 3。两个收发器都正常。
  - 结论：是分电板或那根线把这块板的 5 V 拉低了，收发器欠压，两路一起罢工；收发器本身没坏。
  - 最可能是线序不对：CN8/CN9 是 1 脚 5V、2 脚 GND、3 脚 CANH、4 脚 CANL，分电板那头的 1 脚可能接到了地、负载或别的网络上。
  - 接回去之前，先用万用表对清楚分电板那个口每个脚是什么。最稳妥的做法是只接 CANH、CANL、GND，不接 5 V 那根：分电板一般有自己的电源，两边的 5 V 本来就不该连在一起。
  - 下一步：
    1. 拔掉分电板的 CAN 线再量：恢复了就是分电板或那根线的问题。
    2. 量板上 XT30 的 24 V。
    3. 有 24 V、5 V 还不对，就摸 U1、L1 烫不烫；断电量 CN8 的 1 脚对 GND 的电阻（只有几欧或接近 0 就是短路）。

## 2026-11-17 第二版板子（网表 `405板子的网表_v2.enet`）

### 和第一版的差别（Python 读两份网表逐网络对比）

MCU 引脚分配没变，只多了两处用法；其余是电源、插座。
- 新增 IMU 加热：PB0（网络名 TIM3_CH3）经 R35 120 Ω 接 Q1（YJL3400A，N 沟道）栅极，R37 10 k 下拉；漏极（网络名 `S`）接 10 个 430 Ω（R17、R26~R34）并联到 5 V。满功率约 5²/43 = 0.58 W，每个电阻约 58 mW。
- 新增 LED1：阳极接 3.3 V，阴极经 R36 1 k 接 PA15（网络名还叫 SPI3_CS），低电平亮。固件还没配这个脚。
- 电源：XT30（CN1、CN2、CN4，以及第一版两个脚都没接的 CN6）现在都在 `VCC_BAT_IN`，经 D4（SS54 肖特基）才到板子的 `VCC_BAT`，即防反接只管这块板，穿过 XT30 给云台的那路不经过 D4。5 V 上加了 D3（SMAJ5.0A，TVS 管）。
- DBUS 插座 H1 换成 CN3（GH 1.25 3P）：1 DBUS、2 GND、3 5V。
- **CAN1 插座 CN7、CN15 的线序和第一版反了**：第一版 1 CANL、2 CANH（和 C 板、C620 自带的 2-pin 线一样），第二版 1 CANH、2 CANL。见下面「问题」第 1 条。

### 检查出来的问题（还没和设计的队友对过）

1. **CAN1 线序（要改）**：照第二版做，C620 原装 2-pin 线插上就是 H、L 反接，四个电机都不通。除非 PCB 上插座的朝向也跟着转了，否则要改回 1 CANL、2 CANH。 2026-12-14：已经改对。
2. **加热电阻功率偏紧**：每个 0402 约 58 mW，0402 一般额定 1/16 W（62.5 mW），FRC0402 系列的额定以规格书为准。软件里的加热 PID 输出最大是 1（满功率），升温时会长时间满功率；放得下的话换 0603，不然软件限一下最大占空比。 2026-12-14：加热电路实测没问题。
3. 3.3 V 实际约 3.38 V：SY8089 反馈 R19 52.3 k / R20 11.3 k，0.6 ×（1 + 52.3/11.3）= 3.38 V（SY8089 的 0.6 V 基准以规格书为准）。在 STM32 和 BMI088 的 3.6 V 上限以内，第一版也是这样，不用改。
4. 和第一版一样只连到 MCU、没接到插座的网络还在：TIM3_CH1/2/4、TIM12_CH1/2、UART3_TX、I2C3、SPI3（PA15 现在接了 LED）。VBUS 还是没接，只插 USB 板子不上电。

### 照 C 板移植（2026-11-17，进行中）

范围：C 板上有、这块板第二版也有的 BMI088 + ins（姿态解算）、IMU 加热、USB CDC 波形（每 20 ms 发板子 z 轴角速度），代码从 Gimbal_test_RS05 搬过来。底盘代码不动，底盘也不用 ins 的结果，在调试器里看 `ins_feedback`。DBUS（没有遥控）、RS485、LED 不做。
- `.ioc`（照 Gimbal_test_RS05.ioc 的写法加）：
  - SPI1：PA5 / PA6 / PA7，主机全双工，16 分频 = 5.25 Mbit/s；DMA2 Stream0 收、Stream3 发，中断优先级 5。
  - GPIO：PA4 `BMI088_ACC_CS`、PC3 `BMI088_GYRO_CS`，都是推挽输出、初始高电平（`main.h` 的宏覆盖 `BMI088.h` 里 C 板的默认片选）；PC0 `BMI088_ACC_DRDY`、PC4 `BMI088_GYRO_DRDY` 输入（代码没用中断）。
  - TIM3_CH3（PB0）：PWM1，预分频 3、周期 999，84 MHz / 4 / 1000 = 21 kHz，和 C 板 TIM10 的频率一样。
  - USB_OTG_FS Device_Only（PA11 / PA12）+ USB_DEVICE CDC，OTG_FS 中断优先级 6（比 SPI/DMA 的 5 低，原因见 Gimbal_test_RS05 notes「接入 USB 后 BMI088 采样卡住」）；PLLQ 4 → 7，48 MHz。VBUS 检测保持关。
  - I2C3（PA8 / PC9）：只是为了让 CubeMX 拷 HAL 的 I2C 文件。`Attitude.h` 引用了 `IST8310.h`，后者直接 include `stm32f4xx_hal_i2c.h`；这个工程只拷用到的库，不开 I2C 就没有这个头文件。这两个脚板上没接东西，不会去读。
- App：`App/ins/`、`App/USB/` 从 Gimbal_test_RS05 拷来。ins 只改了加热通道（`TIM_CHANNEL_1` → `TIM_CHANNEL_3`）和注释里的坐标系（底盘：x 朝车头、y 朝左、z 朝上），安装矩阵还是单位阵，待标定。`robot.c`：`INS_Init(&hspi1, &htim3)` 放在 CAN 启动前，每周期先 `INS_Update(now)`，加了两个 SPI 回调。`main.c` 的 USER CODE 段加了 `#include "USB.h"`、`Usb_SendGyro()`。CMake 加了 ins、USB、vofa、Attitude、BMI088、IST8310。
- 第一版板子也能跑这份程序：BMI088 的引脚两版一样，第一版 PB0 没接东西，加热就没有效果，ins 会等满 `INS_HEAT_TIMEOUT_MS`（120 s）才标定。
- 生成：CubeMX 经 ssh 用命令行生成会停在 `UserAuth ... Internet connection configuration mode` 之后不动（原来那份 .ioc 也一样），改由用户在 B 上用 GUI 生成。第一次 Claude 手写的 .ioc 没把 `PLLQ` 列进 `RCC.IPParameters`，CubeMX 读进去就丢了，生成出来 PLLQ 还是 4（USB 时钟 84 MHz）；以 CubeMX 存回的 .ioc 为底补上 `RCC.PLLQ=7` 再生成，`main.c` 里 PLLQ = 7。以后手改 .ioc，新参数要同时加进该外设的 `IPParameters`。
- 生成结果核对过：初始化顺序 GPIO → DMA → CAN1 → CAN2 → SPI1 → TIM3 → I2C3 → USB；SPI1 DMA2 Stream0/3、优先级 5；OTG_FS 优先级 6；`vbus_sensing_enable = DISABLE`；TIM3 预分频 3、周期 999、通道 3；`main.h` 有 `BMI088_ACC_CS`（PA4）、`BMI088_GYRO_CS`（PC3）；USER CODE 段（robot、USB）都在。
- ARM Debug 清理编译 0 警告：FLASH 63768 B，RAM 11128 B（原来底盘程序 21064 B / 2952 B，多出来的是 USB 库、SPI / TIM / I2C 的 HAL 和姿态解算）。**没上板。**（11-19 在 bc243f3 提交了）
- 上板要看的：接 24 V 和 DAPLink，`ins_init_status` 是 0（BMI088 读到 ID）；`ins_bmi088_temp_pid.actual` 升到 40 ℃ 附近稳住（第二版板子才有加热）；`ins_calibrate_count` 到 5000 后 `ins_feedback.valid` 变 1，转车身 yaw 跟着变；插 USB 后电脑出现虚拟串口，VOFA+ 用 JustFloat 能看到 z 轴角速度。底盘照常跑（CAN1 电机、CAN2 收 0x110）。

## 2026-11-24 CAN1 位时序（自己改的，11-29 提交）

- `.ioc` 里改、CubeMX 生成 `can.c`：CAN1 分频 3 → 2、BS1 9 → 16 TQ、SJW 1 → 4 TQ，BS2 还是 4 TQ，还是 1 Mbps。CAN2 没动（分频 3 / BS1 9 / BS2 4 / SJW 1）。
- 换算（APB1 42 MHz）：原来 42 / 3 = 14 MHz，一位 1 + 9 + 4 = 14 TQ，采样点 (1 + 9) / 14 ≈ 71.4%；现在 42 / 2 = 21 MHz（TQ 约 47.6 ns），一位 1 + 16 + 4 = 21 TQ，采样点 (1 + 16) / 21 ≈ 81.0%。
- 11-29 提交前在 %TEMP% 全量编译 ARM Debug：0 警告，FLASH 63904 B、RAM 11128 B。改了以后有没有上过板没记。

## 2026-12-04 VS Code 的 C 语义高亮和补全

- **当前进度**：保存并打开本机工作区 `.vscode/F405_Project.code-workspace`，同时包含 F405_Project 和 Shared。工作区启用了语义高亮，STM32Cube clangd 使用现有的 `build/Debug/compile_commands.json` 和 ARM GCC。
- **已验证**：VS Code 日志确认 clangd 已启动并返回语义标记。直接请求 clangd，能对 `App/robot.c` 返回语义标记和 `HAL_CAN_RxFifo0MsgPendingCallback` 补全。`clangd --check` 为 0 错误。
- **未验证**：Windows 界面工具连接失败，未直接查看配色或按键测试补全弹窗。本次未重新编译固件，也未进行烧录和上板测试。
- **对外接口**：此配置只涉及编辑器。
- **注意事项和踩过的坑**：原工作区已识别 C，但 STM32Cube clangd 未成功启动。工作区配置放在 Git 忽略的 `.vscode` 下，其中的工具路径对应本机安装位置。
- **下一步**：继续开发时可直接打开已保存的工作区。移动工具链或构建目录后，更新工作区中的对应路径。

## 2026-12-04 CAN2 收 yaw RS05 的应答，自己算云台相对角（ARM 0 警告、主机上验过；没烧、没上板）

- 为什么：0x110 降到 100 Hz 以后，帧里的云台相对角 10 ms 才更新一次（底盘每转 100°/s 最多落后约 1°，小陀螺时平移分到各轮的目标每 10 ms 跳一次）。想让它实时，原来只能把 0x110 提回 1 kHz（C 板 CAN1 多占 10%~12%）。yaw RS05 和这块板的 CAN2 本来就在同一路上，云台板每 1 ms 给它发一帧，它每帧都回类型 2 应答（输出轴角度），这块板把应答收进来自己算就行，总线上一帧不多：这块板本来就在给这些帧回 ACK，过滤器只决定收不收进 FIFO。
- 定下来的两点：
  - 0x110 格式不动，这块板不用帧里的角。删掉的话每帧只少 2 字节，100 Hz 下约省 0.2% 总线；可 Chassis_test（GM6020 那套）就没有角度来源了，CarSim、HostTest 的 chassis_cmd 场景也得改。云台板固件逐字节没变，不用重烧。
  - yaw 的 CAN ID、方向、中值不抄一份：CMake 把 `Test_Module/Gimbal/Gimbal_test_RS05/App/gimbal` 加进 include 路径，robot.c 直接 include 那边的 `gimbal_config.h`。只存一份，RM-Tuner 照旧读写那一个文件。改了这三个，两块板都要重编、重烧。
- 改了什么：
  - `App/robot.c`：`robot_can2` 换成 RS05 manager，只注册 yaw（`GIMBAL_YAW_CAN_ID`），永远不调 `RS05_Manager_SendAll`，一发就和云台板抢着控制 yaw 了。`RS05_Manager_Start` 给 CAN2 配组 15（扩展帧、类型 2；yaw、pitch 的应答都进来，驱动按 ID 只认 yaw）并启动 CAN2；接收回调 CAN2 那一支加了 `RS05_Manager_ProcessRxFrame`。`Robot_Loop` 在 `ChassisLink_GetCmd` 之后用 `robot_yaw.position_rad` 覆盖 `cmd.gimbal_yaw_rel_deg`，式子和云台板 `gimbal.c` 的 `Gimbal_AxisRead` 一样：方向 × 折到 ±180°((读数 − 中值) × 57.3)。`RS05_IsOnline(…, 20 ms)` 为 0（20 ms 没应答，或 fault 不为 0）就把模式改成 RELAX。
  - CAN2 上原来那个没有电机的大疆 manager 删了：它只负责启动 CAN2，组 14 在这一路上收不到东西，SendAll 什么也不发。
  - `CMakeLists.txt`：加了 `rs05.c`、`Shared/Devices/RS05` 和 gimbal 目录（目录里找不到 `gimbal_config.h` 时 CMake 直接报错）。
  - 注释、说明跟着改：README、`docs/整车通讯图.svg`（F405 收什么、滑环断了以后底盘多久 RELAX；F405 那行字在浏览器里量过，右端到 x≈752，没压到 795 处的 F405 框边和后面的滑环）、`Shared/Link/chassis_link.h` 的帧格式和 `CHASSIS_LINK_PERIOD_MS` 两处、云台工程 `gimbal_config.h` 开头。
- 20 ms 的来由：云台板每 1 ms 发一帧，RS05 每帧都回，正常最多隔 2 ms，20 ms 就是真出问题了。这 20 ms 里角度停着不动，按小陀螺 36°/s 算平移方向最多偏约 0.7°。云台板自己判 yaw 掉线要 100 ms（之后整车无力、云台锁住），这块板会先停。yaw 恢复以后，底盘直接按 0x110 的模式接着动、不锁；要是断满了 100 ms，云台板那边已经锁住，发来的就是 RELAX。
- 验证：
  - `%TEMP%` 全量编译：F405 0 警告，text 63568 → 65008 B、bss 10792 → 10800 B（FLASH 63904 → 65344 B，RAM 11128 → 11136 B）；robot.c 再加 `-Wextra -Wconversion -Wshadow` 也是 0 警告。Gimbal_test_RS05、Gimbal_test、Chassis_test 0 警告，`.bin` 和改前逐字节相同。
  - 主机检查（`%TEMP%\yawlisten_host`，没进仓库）：真的 robot.c、底盘模块、chassis_link、rs05、can_bus、DJI 驱动，配假 HAL；过滤器按 bxCAN 的寄存器排法（32 位掩码、16 位列表）逐位模拟。19767 项全过：
    - 过滤器：CAN1 组 0；CAN2 组 15（FR1 `0x10000004`、FR2 `0xF8000006`，只比较类型 2、扩展帧、数据帧）和组 16；组 14 及其余各组都没配。CAN2 收 yaw / pitch 的应答和 0x110；C 板发给 RS05 的写参数、停止、使能、读参数、类型 0，远程帧，0x205 这类标准帧都不收。
    - 0x110 里故意写 −50°，yaw 实际在 30°：底盘拿到 29.9935°（RS05 位置量化一格约 0.022°），跟随的 wz 稳在 89.98°/s（Kp 3）。电机多转一整圈或少转一整圈，角度不变。
    - yaw 以 360°/s 相对底盘转 1.5 s（跨 ±180° 两次）：每 1 ms 都跟得上，和另算的双精度结果最多差 0.00009°；同样的情况只用 0x110 的角最多落后 3.24°。
    - yaw 应答停掉（pitch、0x110 照常）：第 21 ms RELAX，0x200 全 0，第一帧应答回来就回到 FOLLOW；fault 不为 0 时当拍 RELAX；0x110 停掉照旧 51 ms RELAX。
    - 全程 CAN2 一帧没发，CAN1 每 1 ms 一帧 0x200。
    - 把 robot.c 故意改坏 5 种（不覆盖角度、不判超时、方向取反、不处理 RS05 接收、超时写成 100 ms），分别 7、4、7、14、3 项失败，都抓得出来。
- 要注意：
  - 云台相对角的式子现在有两份：这里一份，云台板 `Gimbal_AxisRead` 一份。以后 yaw 不是 1:1（`Gimbal_AxisRead` 要加传动比、多圈展开，根目录 notes 第 5 节「整车机械」）时，两处要一起改。
  - 这块板只认编译进去的中值。以后 RM-Tuner 在 C 板上运行时改 yaw 中值（它的 STM32 端还没写），这块板跟不上，得改 `gimbal_config.h` 再重编两块板。
  - 换回 GM6020 云台，或者 yaw 电机不在这块板的 CAN2 上，这一套就用不了，要退回用 0x110 里的角。
- 上板怎么看（只烧这块板，云台板照常跑）：`robot_yaw.feedback_tick` 每 1 ms 跳、`fault` 为 0；手转云台，枪口朝车头时 `chassis_cmd.gimbal_yaw_rel_deg` 接近 0，俯视逆时针转是正、转 90° 读 +90 左右；拔掉过滑环的 CAN 或者断开云台板，底盘 20 ms 内 RELAX。

## 2026-12-13 挪进 `F405_Project/Chassis_test/Chassis_3508`、改名（代码没改，不用重烧）

- 为什么：底盘电机要换 YHorizon-JM 驱动板（RS02 本体）。JM 和大疆电调不能挂同一路 CAN（JM 的管理帧 `0x200+ID` 和大疆的控制帧、反馈重叠，根目录 notes 第 4 节 JM 那条），一个工程里两种接不到一起。照云台 `Gimbal_test` / `Gimbal_test_RS05` 的做法分成两个并列工程：`F405_Project/Chassis_test/` 是总文件夹，下面 `Chassis_3508`（就是原来的 F405_Project）和 `Chassis_JM`（从这里复制，改电机那一层）。
- 做了什么：
  - 原来 `F405_Project/` 里的东西（网表、README、notes，还有不进 git 的 `.idea`、`.vscode`）整个挪进 `Chassis_3508/`。旧的 `build/`、`.cache/`（CMake 缓存、clangd 索引，里面记的是旧路径）没跟着挪，移到了 `%TEMP%\chassis_move_check\old_f405_untracked`，重新编译会自己生成。
  - `.ioc` 改名 `Chassis_3508.ioc`，里面只改 `ProjectManager.ProjectFileName`、`ProjectManager.ProjectName` 两行，CRLF 保持（Git Bash 的 `sed -i` 会把 CRLF 改成 LF，要用 `sed -b`）。CMake 工程名改成 `Chassis_3508`，`SHARED_DIR`、`GIMBAL_CONFIG_DIR` 前面多两级 `../`。
  - 跟着改的：Tuner_Computer 的 `tuner/params.py`、`build_exe.bat` 里 `chassis_config.h` 的路径（四个 config 头只要有一个找不到，上位机就不读源码，改用 exe 里打包的快照）；根目录 README；本工程 README 里的相对路径；`docs/整车通讯图.svg` 里 F405 框的程序名；云台工程 `gimbal_config.h` 开头那句注释。
- 验证：
  - 挪之前先在 `%TEMP%` 编一份当基准：0 警告，FLASH 65344 B、RAM 11136 B，`.bin` 的 SHA256 是 `efc644b2…5127c4eeb`。
  - 挪完、改完名再编：0 警告，大小一样，`.bin` 逐字节相同（工程名、路径都不进固件）。
  - git 跟踪的 157 个文件，按 git 入库时的换行规则算哈希（`git hash-object --path`）和 HEAD 比：155 个相同，只有 `.ioc`、`CMakeLists.txt` 不同。
  - CubeMX 6.15 命令行按 `Chassis_3508.ioc` 在临时副本里重新生成（32 个文件）：和工程里的完全一样，回写的 `.ioc` 也没变。
- CLion：重新打开 `F405_Project/Chassis_test/Chassis_3508`。`.idea` 跟着挪过来了，但原来的下载配置选的是 `F405_Project` 目标，要改成 `Chassis_3508`，ELF 选 `build/Debug/Chassis_3508.elf`。CLion 关的时候开着旧的 `F405_Project`，下次启动可能还会去开它（现在里面只有 `Chassis_test/`），关掉就行；在那里新建的 `.idea` 删掉也没关系（不进 git）。
- git：没用 `git mv`，暂存区里没留东西（本机几个对话共用一个工作区）。提交时 `git add -A F405_Project` 会按内容认成改名，`git log --follow` 接得上历史。
