# JM_test 笔记（JM 单电机测试，C 板）

> C 板 CAN1 上只接一个 YHorizon-JM 驱动板（RS02 本体，原生协议固件）。测：手转看 `position_rad`；电流方向；读设备信息、电流环配置、实测 Id / Iq；清故障、换节点号。驱动用 `Shared/Devices/JM`（原生备用驱动），以后底盘、云台换 JM 原生协议时用的也是这一份。变量用 OpenOCD 不停核读写（`tools/jm_watch.py`）。
> 跨模块约定见 `RM_Infantry/notes.md`。JM 板的协议、固件、node 1 的实测见根目录 notes 最后 JM 那节；驱动怎么工作见 `jm.h` 开头和那节的「原生备用驱动」。
> 最后更新：2026-12-16 云台那台 RS02（UID 3435DC3C）换成 1.8 双编码器固件，校准过了，节点号 1，接这个工程直接给电流：起转在 0.3~0.5 A 之间，从输出轴那面看逆时针为正，和 node 1 一样。1.8 多了 50 ms 的指令租约，见「容易错的」第 1 条。`jm_watch.py` 的故障位补了 bit7 指令超时，bit5 改叫堵转 / 过载。代码没改，不用重烧。2026-12-14 目录整理：本工程从 `Test_Module/JM_test` 挪到 `Device_Test/JM_test`，CMake 不用改（本来就在根目录下两层），`tools/jm_watch.py` 开头用法里的路径改了；代码没改，`.bin` 和挪之前逐字节相同，不用重烧。文中还在用的路径改了，旧记录里的路径按根目录 notes「2026-12-14 仓库目录重新分类」那节的对照表找。2026-12-13 最后 底盘四台测过，和 node 1 一样；云台不用 RS02，以后打算换开源那款原电机（WK4310H + 8:1），按 RS02 推的云台方向宏用不上了。同日 第 3 步：手转一圈 6.271 rad，减速比 7.75 对，node 1 上板步骤做完了。同日 第 4 步：0.3 A 起转；从输出轴那面看逆时针为正，和 RS05 相反（rs05 镜像也一样），云台换 JM 时方向宏取反，方向照 RS05 放在模块里、JM 驱动不管，见「上板记录」第二节。同日 第一次上板：通信、状态都正常；0.1 A 转不动，`iq` 实测 Iq 约 0.1 A，电流环是好的，是静摩擦比 0.1 A 大，见「上板记录」。同日 建工程、写脚本；ARM 0 警告，主机仿真 92 项全过

## 当前状态

- 2026-12-13 建：一个电机接在 CAN1 上，DAPLink 经 OpenOCD 读写变量，结构照 `Gimbal/RS05_test`。
- 电机那边要是原生镜像。node 1 现在烧的 `fw_dual_trip4.bin`（原生、双编码器）能直接测；卖家原来的固件也是原生协议（单编码器）。烧了兼容镜像（rs05、c620）就用不了这个工程，rs05 镜像用 `Gimbal/RS05_test`。
- ARM Debug 编译 0 警告：FLASH 12332 B（text 12320 + data 12）、RAM 1920 B（data 12 + bss 1908）。robot.c、jm.c 加 `-Wall -Wextra -Wconversion -Wshadow -O2` 也没有警告。
- 主机仿真 92 项全过（固件 63 项、脚本 29 项），见最后一节。
- 2026-12-13 第一次上板（node 1），见「上板记录」：第 2 步正常。第 4 步做完：0.3 A 起转（0.1 A 不转，电流环是好的）；正电流、正速度、角度变大同号，从输出轴那面看逆时针为正，和 RS05 相反。
- 第 3 步也做完了：手转一圈 6.271 rad（2π 差 0.2%），减速比 7.75 对。node 1 的上板步骤 0~4 都做完了。
- 底盘那四台也测过，和 node 1 一样。当时定了云台不用 RS02，后来又改回用 RS02（见根目录 notes 12-16）。
- 2026-12-16 云台那台（UID 3435DC3C）：1.8 双编码器固件（`YH-JM-6012-dual`），第二颗的磁铁垫高到约 2 mm 后校准过了，节点号 1，详见根目录 notes 12-16。这个工程不用改就能直接给电流：直接 Iq 帧格式没变；默认就是运控外环 + 电流内环；jm.c 的 `JM_IQ_MAX_A` 20 A 正好是 6012 配置的 I_max。和 1.6 不同的是有指令租约（第 1 条）。
  - 直接给电流：0.1 A、0.3 A 不转，0.2 A 挪了 0.05 rad 就卡住，0.5 A 转起来（0.4 A 没记）。起转比 node 1 在 1.6 上的 0.3 A 大，原因没查。正电流时 position 变大，从输出轴那面看逆时针，和 node 1 一样。
  - 这次 SWD 不稳：一直读的时候两次读内存失败、脚本退出（默认 1000 kHz 一次，降到 400 kHz 又一次），两次退出前都把 jm_test_enable 清了，DISABLE 有 ACK。
  - 同日 CAN 断过一次：转完以后 C 板突然收不到节点 1（掉线前最后一帧 RUNNING、故障 0、25.58 V），C 板 TEC 128、LEC 3，中途还出现过 BUS-OFF、LEC 5。DAPLink 改接电机读：单片机在跑，CAN0 正常模式、PB8 / PB9 配置对、错误计数 0；让它发一帧测试帧，TEC 到 128、LEC 3、没有位错误，电机的收发器是好的。两头单独都正常，断在中间的线或插座；重接以后好了，具体是哪里没查到。查法见「容易错的」第 4 条。

## 文件

| 文件 | 内容 |
|---|---|
| `App/robot.c` | 全部测试代码：`Robot_Init`、`Robot_Loop`、换节点号、状态帧、收帧记录、发任意一帧、CAN 接收回调 |
| `App/robot.h` | 只有 `Robot_Init`、`Robot_Loop` 两个声明 |
| `tools/jm_watch.py` | OpenOCD 读写脚本，用法见「怎么读写」 |
| `JM_test.ioc` | 和 `RS05_test.ioc` 只差工程名，见「工程是怎么建的」 |
| `CMakeLists.txt` | 编 `App/robot.c`，再加 Shared 里的 `jm.c`、`can_bus.c`、`user_math.c` |

## 工程是怎么建的（2026-12-13）

1. `.ioc` 是 `Gimbal/RS05_test/RS05_test.ioc` 的拷贝，只改了 `ProjectManager.ProjectFileName`、`ProjectManager.ProjectName` 两行，所以配置和 RS05_test 一样：
   - HSE 12 MHz → 168 MHz；只开 CAN1，PD0/PD1，1 Mbps（分频 3、BS1 9、BS2 4）；RX0 中断优先级 0。
   - 自动重发开（`CAN1.NART=ENABLE`）：JM 的 `0x300` 比 Iq 指令优先，不重发的话同时起步时 C 板的帧会丢（根目录第 4 节 JM 那条）。
   - 自动离线恢复开（`ABOM`）；只拷用到的库（Drivers 76 个文件、6.4 MB）。
2. CubeMX 6.15.0 命令行生成（FW_F4 V1.28.3），做法见 `Chassis/Chassis_test/notes.md`「工程是怎么建的」。先在 `%TEMP%` 里生成再拷进来；和 RS05_test 比，生成的文件只差工程名。`can.c` 里 `AutoRetransmission = ENABLE`、`AutoBusOff = ENABLE`。
3. main.c 只在 USER CODE 段里加了 `#include "robot.h"`、`Robot_Init()`、`Robot_Loop()`。顶层 CMakeLists.txt 加了 `SHARED_DIR`（`../../Shared`：工程在仓库根目录下两层；2026-12-14 目录整理以前在 `Test_Module/` 下，也是两层）和上表那几个文件。
4. CLion 打开 `Device_Test/JM_test`，照别的工程建「OpenOCD 下载并运行」配置，board config 用 `D:\OpenOCD_Config\DAPLink\stm32f4.cfg`。用 Debug 预设编译，输出 `build/Debug/JM_test.elf`，脚本默认读这个 ELF。

自动重发的副作用（和 RS05_test 一样）：电机没上电时没人应答，帧在邮箱里一直重发，3 个邮箱很快占满，`JM_Manager_SendAll` 返回 `HAL_BUSY`；TEC 涨到 128 停住，LEC 3。电机上电后自己恢复。

## 程序做什么

- **每 1 ms 一帧电机帧**（`JM_Manager_SendAll`，每一帧怎么选见 jm.h 开头）：
  - 上电（和换节点号）后第一帧 GET_STATUS、第二帧 DISABLE：先让电机缓存一条新的应答，DISABLE 才不会被重发缓存吞掉。
  - `jm_test_enable = 0`：上一条是电流时先发一次 DISABLE（关桥），之后发 GET_FEEDBACK，电机回 `0x300`。
  - `= 1`：每 1 ms 一帧直接 Iq（`0x4C0+ID`，mA），电机回 `0x300`。没有单独的使能：第一条合法的 Iq 就开桥。
  - 每 100 ms 用 GET_STATUS 顶替一帧，电机回 `0x380`。
  - 电流先限到 ±1 A（`JM_TEST_CURRENT_LIMIT_A`，RS02 输出轴约 0.86 N·m）。
  - 输出轴超过 6 rad/s（`JM_TEST_SPEED_LIMIT_RAD_S`，约 1 圈/秒）就给 0，降下来再给。直接 Iq 没有速度环，空载会一直加速（实测能到约 20 rad/s）。
  - 出力时实际发出去的电流看 `jm_motor.current_a`。
- **状态帧**：现在这个电机的 `0x380`（每 100 ms 问一次的应答，加上新出故障时的主动上报）原样存进 `jm_test_status[8]`，收到时的 tick 存在 `jm_test_status_tick`（0 是还没收到过）。驱动自己只存故障和警告（`jm_motor.fault`、`warning`）；状态、母线电压、板温、控制模式只在这 8 个字节里。
- **过滤器**：组 3 是驱动配的（0x300~0x3FF）；组 4 收全部标准数据帧（ID、掩码都是 0；`CAN_Bus_ConfigStdIdMask` 比较 IDE、RTR，扩展帧、远程帧进不来）。用组 4 是因为 can_bus.h 里 CAN1 的组 0~3 分给了大疆电机、RS05、板间帧、JM。
- **接收回调**每次读一帧：先交给驱动（只认现在这个电机的 `0x300`、`0x380`），再交给记录。
- **收帧记录**（`jm_test_rx_log`，16 帧环形，`jm_test_rx_count` 是记过的总数）：现在这个电机 DLC 8 的 `0x300`、`0x380` 不记（免得 1 kHz 的反馈把别的帧冲掉），其余都记，包括 ACK（`0x280+ID`）和别的节点的帧。每帧 12 字节：id（u16）、dlc、data[8]。
- **发任意一帧**（`jm_test_tx_frame` + `jm_test_tx_pending`）：外面先填好帧，再把 pending 置 1；程序在下一个 1 ms 里、电机帧后面发，发进邮箱后清 0；ID 超过 0x7FF 或 DLC 超过 8 时改成 2、什么都不发；邮箱满就下次再发。脚本的 `stop`、`info`、`config`、`iq`、`clear`、`scan`、`send` 都是这样发的。
- **换节点号**（`jm_test_new_id`）：外面写 1~63，程序先把 `jm_test_enable` 清 0，等驱动给原来那个发出 DISABLE（`jm_motor.driving` 变 0），再关着中断从头注册新的（`JM_Manager_Init` + `JM_Register`，状态帧也清掉），换完清 0。写的数不在 1~63 也清 0、不换。节点号只存一份，在 `jm_motor.id`（上电是 `JM_TEST_NODE_ID` = 1）。

## 怎么读写（OpenOCD 不停核）

脚本路径写全，在哪个目录下运行都行：

```
python C:/Project/RM_Infantry/Device_Test/JM_test/tools/jm_watch.py
```

后面的参数加在这一行最后：

| 加的参数 | 作用 |
|---|---|
| （不加） | 一直读，每 0.2 s 一行；收到新帧（ACK 等）另起一行打出来。可以直接在这个窗口里输下面的命令（不带 `python` 和路径；`log` 除外），还有 `once`。Ctrl+C 退出，`jm_test_enable` 是 1 就先清 0 |
| `--once` | 读一次，打全部字段：状态帧逐项解开、驱动里的字段、最近收到的帧；不对时给出该查什么 |
| `set enable 1` | 0 关桥（没力），1 出力 |
| `set current 0.1` | A，程序里限到 ±1 A |
| `set id 2` | 换成测节点 2（1~63），不用重新烧（复位后回到 1） |
| `stop` | `jm_test_enable` 清 0，再发广播 DISABLE（`0x200`，不回 ACK）：总线上所有节点关桥 |
| `info` | GET_DEVICE_INFO：板号、固件版本、能力位（有没有第二编码器、NTC 等） |
| `config` | GET_CURRENT_CONFIG 第 0~2 页：电流上限、电压上限、电流环带宽、Kp、Ki、执行频率、Kt、减速比、支不支持直接 Iq |
| `iq` | GET_CURRENT_STATE 连问 5 次：实测 Id、Iq，Iq 目标，Vq（关桥时不更新） |
| `clear` | CLEAR_FAULT：清闩锁的故障；条件还在时回 FAULT_ACTIVE |
| `scan` | 先报现在这个节点的状态帧，再给其余节点 1~63 各发一次 GET_STATUS，列出回话的（一个节点号回了几帧就是有几个重号的）和别的帧，最后建议 `set id` |
| `log` | 一直打印新收到的帧，每帧后面写上猜它是什么；Ctrl+C 退出 |
| `send 0x201 22 05 02 00 00 00 00 00` | 发一帧标准帧（ID、0~8 个十六进制字节），再打印 0.2 s 内收到的帧。例子是问节点 1 电流环配置第 2 页、Sequence 5 |

- 管理帧（`info`、`config`、`iq`、`clear`、`scan`）的 Sequence 从一个随机数开始、每帧加 1，躲开重发缓存（「容易错的」第 7 条）。
- 先连 127.0.0.1:6666（OpenOCD 的 TCL 端口），连不上就自己起一个 OpenOCD（`D:\DevEnv\DevEnv\DevEnv\openocd-v0.12.0-i686-w64-mingw32\bin\openocd.exe` + 上面的 board config，只开 TCL 端口，只连、不复位、不停核），退出时发 `shutdown`。自己起的放在单独的进程组里，Ctrl+C 只打断脚本。遇到 `CMSIS-DAP command mismatch` 自动再连一次。日志在 `%TEMP%\jm_watch_openocd.log`。这部分和 `rs05_watch.py` 一样。
- 变量地址每次都用 `arm-none-eabi-nm` 从 ELF 里查。开头先核对变量大小，再核对几个一定成立的数（节点号 1~63、enable 只有 0 / 1、tick 不超过 uwTick 等），对不上就退出，什么都不写；`uwTick` 不涨时提示程序停住了。ELF 不在 `build/Debug` 时用 `--elf` 指定。
- 一行里各列的意思：
  - `tick`：HAL 毫秒数；`id`：节点号（`jm_motor.id`）。
  - `fb`、`sa`：最后一帧 `0x300`、`0x380` 是几毫秒前收到的，`--` 是还没收到过，`>1s` 是超过 1 秒。`sa` 正常在 0~100 之间（每 100 ms 问一次）。
  - `st`：`RUN` / `FLT` / `CAL`。这版固件只用 2 RUNNING、3 FAULT、4 CALIBRATING 三个状态，不出力时也是 `RUN`。
  - `Vbus`、`temp`：母线电压 V、板温 ℃（没有 NTC 时是 0）。
  - `fault`：bit0 过温、1 过流、3 欠压、4 编码器、10 校准、11 电流采样（十六进制）。`wn`：bit0 板温 ≥ 80 ℃、bit4 多圈位置未建立。
  - `mode`：外环 / 内环，`MOT/I` 是运控外环 + 电流内环，直接 Iq 只在这个模式下收。
  - `pos_rad`、`vel`：输出轴角度 rad（连续多圈）、角速度 rad/s（0.1 一格）。
  - `en`、`cmd_A`：写进去的指令；`out_A`：限流、限速以后实际发的，不出力时是 `--`；`dv`：`jm_motor.driving`（1 = 上一条是电流）。
  - `rx`：收帧记录的总数；`TEC`、`REC`、`LEC`：CAN1 的错误计数和最近一次错误类型，BUS-OFF 时行尾标出来。

这次编译（ARM Debug）的地址如下。重新编译后可能会变，以 `arm-none-eabi-nm` 为准：

| 变量 | 地址 | 类型 / 字段偏移 |
|---|---|---|
| `jm_motor` | 0x2000006C | `JM_Motor_t`，32 B：+0 id（u8）、+1 enable、+4 current_a（f32）、+8 driving、+9 sequence、+12 status_tick、+16 position_rad、+20 velocity_rad_s、+24 feedback_tick、+28 fault（u16）、+30 warning（u8） |
| `jm_test_enable` | 0x2000008C | u8，写 |
| `jm_test_current_a` | 0x20000090 | f32，写 |
| `jm_test_new_id` | 0x20000094 | u8，写 1~63 换节点号，换完程序清 0 |
| `jm_test_status` | 0x20000098 | 8 B，最近一帧 `0x380` 原样：Byte0 状态、Byte1~2 故障、Byte3~4 母线 0.01 V、Byte5~6 板温 0.1 ℃、Byte7 bit0~4 警告 / bit5~6 外环 / bit7 内环（1 = 电流） |
| `jm_test_status_tick` | 0x200000A0 | u32 |
| `jm_test_rx_log` | 0x200000A4 | 16 × 12 B，每帧：+0 id（u16）、+2 dlc、+3 data[8]；最新一帧在 `rx_log[(count − 1) % 16]` |
| `jm_test_rx_count` | 0x20000164 | u32 |
| `jm_test_tx_frame` | 0x20000168 | 12 B，格式同上，写 |
| `jm_test_tx_pending` | 0x20000174 | u8：写 1 发上面那一帧，发进邮箱后程序清 0，不合法时变 2 |
| `uwTick` | 0x20000028 | u32 |
| `CAN1->ESR` | 0x40006418 | bit2 BOFF、bit6~4 LEC、bit23~16 TEC、bit31~24 REC |

不用脚本时，也可以在 OpenOCD 的 telnet（4444）里直接读写，例如 `mdw 0x2000006c 8`、`mwb 0x2000008c 0`、`mww 0x20000090 0x3DCCCCCD`。float 换成十六进制：0.1 = 0x3DCCCCCD，−0.1 = 0xBDCCCCCD，0.2 = 0x3E4CCCCD，−0.2 = 0xBE4CCCCD，0 = 0。

## 上板步骤

0. **电机。** 原生镜像，节点号 1（和 `JM_TEST_NODE_ID` 一样）。不知道是多少时第 2 步用 `scan` 找、`set id` 换过去。电机固定好：出力时会转起来，没固定的话反作用力矩会让电机自己转。
1. **接线。**
   - JM 板接 24 V（RS02 标的是 24~60 V）。CANH、CANL 接 C 板 CAN1 的 2-pin 口：1 脚 CANL、2 脚 CANH。
   - C 板也要接 24 V 或插 USB：只接 DAPLink 时，CAN 收发器没有 5 V（根目录第 5 节）。
   - 终端：C 板有板载 120 Ω，JM 板的 R20（120 Ω）应该是焊上的（根目录 JM 那节「CAN 终端」）。断电量 CANH–CANL 约 60 Ω 就是两个都在。
2. **烧录，读一次。** CLion 编译、烧录，然后跑 `--once`。正常的样子：节点 1 反馈几毫秒内、状态帧 100 ms 内；RUNNING、故障 0；运控外环 + 电流内环（「直接 Iq 能用」）；母线约 24 V。
   - 不对就看提示：TEC 128 + LEC 3 是电机没上电或 CAN 线没接上；TEC、LEC 都是 0 但不回话，先 `scan`；谁都不回，多半是电机烧的不是原生镜像（兼容镜像不认原生协议）。
   - 有「多圈位置未建立」警告时，不出力等一会儿（固件每 1 ms 读一次游标，连续 20 次一致就补上），一直不撤销看根目录 JM 那节。
   - `info` 看固件版本、有没有第二编码器；`config` 看 Kt、减速比（fw_src 编的是 0.111、7.75，卖家固件 Kt 是 1.2）。直接 Iq 按 A，不受 Kt 影响。
3. **手转。** 保持 `jm_test_enable = 0`，电机没力。手转输出轴，看 `pos_rad`、`vel`：从哪一面看、往哪边转时角度变大；转一整圈是不是 6.283 rad（减速比常数是 8 的固件读 6.087）。
4. **电流方向。**
   - 先 `set current 0.1`，再 `set enable 1`，看往哪边转。不转再一点点加，最多 1 A（node 1 是 0.1 A 不转、0.3 A 转）。jm.h 按源码写的是正电流使位置、速度增大，这一步就是核对它。
   - 出力时 `iq` 看实测 Iq 跟不跟得上目标。
   - 空载转起来以后会在 6 rad/s 附近来回（超了给 0，降下来再给），正常。
   - 测完 `set enable 0`。
5. **其他（可选）。** 故意让它报故障（比如断 24 V 再上）后 `clear`；`stop` 看广播 DISABLE；`log` 看总线上还有什么。
6. **结果记到哪。** 方向、一圈多少 rad 记进根目录 JM 那节；装车时方向宏按这个填。

## 容易错的

1. **1.8 有 50 ms 指令租约，1.6 没有。**
   - 1.8：出力时 C 板停发直接 Iq 超过 50 ms（CLion 断点、暂停、烧录、复位，或者 CAN 断开），电机就闩锁故障 bit7（指令超时，`fault` 0x0080）并软停，之后不收实时帧、不回 `0x300`。驱动不会自动发 CLEAR_FAULT，要用 `jm_watch.py clear` 手动清（三相电流都要 ≤ 1 A），清完再 `set enable 1`。不出力时驱动发的是 DISABLE，DISABLE 会撤销租约，所以停着不会超时。
   - 1.6（node 1 的 `fw_dual_trip4`、卖家原固件）：没有指令超时，按下面那段。
   - 1.6 下 C 板停住（CLion 断点、暂停、烧录、复位）时，电机一直保持最后一条电流，程序里的限速也管不到，空载会一直加速。停 C 板、烧录之前先 `set enable 0`（或 `stop`）。C 板重新跑起来后，驱动的第二帧就是 DISABLE。一直读的时候按 Ctrl+C 退出，enable 是 1 会先清 0；直接关窗口、或者别的命令退出不会。
2. DAPLink 同时只能给一个 OpenOCD 用。脚本开着时，CLion 烧不了程序，先 Ctrl+C。CLion 的调试会话开着时，脚本起不了自己的 OpenOCD。
3. 重新编译后地址可能会变，ELF 必须和板子里的程序是同一次编译的；对不上时脚本报错退出。改了 `JM_Motor_t`（jm.h）或 `TestFrame_t`（robot.c）的字段，脚本里的 `MOTOR_FORMAT`、`FRAME_FORMAT` 要跟着改（大小变了脚本会报错，只换了顺序报不出来）。
4. 没人应答时，自动重发让 TEC 涨到 128（错误被动）就停住，LEC 3。所以 TEC 128 + LEC 3 是电机没上电、CAN 线没接好，不是 C 板坏了；先看 LEC 再看 TEC。反过来，TEC、LEC 都是 0 只说明有节点应答（应答是 CAN 控制器硬件做的），不说明节点号对、协议对。
   - CANH、CANL 接反也是 TEC 128 + LEC 3：对方把显性读成隐性，看不到帧头，既不应答也不发错误帧。插到 C 板 CAN2 口上也一样（这个工程只开 CAN1）。
   - LEC 5（发显性、读回隐性）是总线拉不动：CANH、CANL 短路，或者这一头的收发器没电。很快就 BUS-OFF，自动恢复后再来一遍。
   - 分清是电机还是线：DAPLink 改接电机（OpenOCD 参数见根目录 JM 那节），读 CAN0（GD32F30x，基址 0x40006400；CTL +0x00、STAT +0x04、TSTAT +0x08、ERR +0x18、BT +0x1C）。再让它从邮箱 0 发一帧：TMP0（+0x184）写 0，TMI0（+0x180）写 `(0x7F0 << 21) | 1`，200 ms 后读 ERR：TEC 128、LEC 3、没有位错误，说明它的收发器能驱动、能读回，只是没人应答。测完往 TSTAT 写 0x80（MST0）撤掉；TEC 断电清零，接上正常总线后每发成一帧减 1。
5. 大疆的 ID 和 JM 的管理帧重叠：`0x201`~`0x20B` 是节点 1~11 的管理帧（Byte0 当命令），`0x200` 是 JM 的广播 DISABLE，也是大疆 1~4 号电调的控制帧。这一路不能接大疆电调。仿真里注入一帧 `0x205`，节点 5 就当管理帧收了，回 ACK INVALID_COMMAND（`0x285`）。`send` 发到 `0x2xx` 也是一样：Byte0 是 0x03 SET_ZERO、0x07 SET_NODE_ID、0x08 SAVE 时会改电机，别手误。
6. `send` 发实时指令（`0x100`、`0x140`、`0x1C0`、`0x4C0` + ID）时电机会一直保持它，程序里的限流、限速管不到，脚本会提示；停用 `stop`。
7. 重发缓存：管理帧的 Command + Sequence 和电机缓存的上一条应答一样时，电机只重发那条应答、不执行。手打管理帧时每次换一个 Byte1。脚本的命令自己换。广播 DISABLE（`0x200`）不进缓存。
8. 直接 Iq 只在运控外环 + 电流内环、状态 RUNNING、伺服在运行时收，否则整帧丢、不回 `0x300`（`fb` 不涨）。上电默认就是这个模式；被上位机改过的话，模式只存在 RAM 里，电机断电重上就回来了。`--once` 和 `set enable 1` 都会提示。
9. 故障：过流、编码器、电流采样是闩锁的，条件恢复后 `clear` 才清得掉；过温 ≥ 100 ℃ 闩锁，降到 75 ℃ 以下才清得掉；欠压看母线。清掉以后驱动下一次问状态（100 ms 内）才更新。
10. 多圈位置未建立（双编码器固件，`wn` bit4）时位置只在零点所在那一圈电机轴里对，`JM_IsOnline` 一直是 0。这个工程不看 `JM_IsOnline`，照样给电流；固件也照样执行。
11. 在 PowerShell 提示符下直接敲 `set enable 1` 不行：PowerShell 把 `set` 当成它自己的 Set-Variable，不报错、也不碰板子。要么在一直读的窗口里输，要么写完整的 `python …\jm_watch.py set enable 1`。

## 上板记录

### 2026-12-13 第一次上板：0.1 A 转不动，电流环是好的

- CLion 编译、烧录正常（Debug 预设，`build/Debug/JM_test.elf`），脚本一直读能连上。
- 不出力时：节点 1 每帧都回，`sa` 在 0~100 之间转；RUNNING、故障 0、警告 0、`MOT/I`；母线 24.8 V；`rx` 1（上电那帧 DISABLE 的 ACK）。手转时 `pos_rad` 跟着变。
- `set current 0.1` + `set enable 1`：`out_A +0.100`、`dv 1`，`0x300` 一直在回（Iq 帧收下了），但电机不转；手拨一下会动，松手就停。
- 另开一个终端连同一个 OpenOCD 跑 `iq`（出力中）：Iq 目标 +100 mA，实测 Iq +86 ~ +121 mA，Id ±44 mA 以内，Vq 约 0.0013 pu。电流环跟上了，电流确实加上了。
- 结论：0.1 A（输出轴约 0.086 N·m）小于这台 RS02 的静摩擦，不是程序或固件的问题。固件里直接 Iq 只按 1000 A/s 的斜率升到目标，原生镜像上限 20 A（`CFG_DRIVE_I_LIMIT_A` = `CFG_I_LIMIT_A`），没有别的门槛。
- 下一步（当时写的）：往上加，记下开始转的电流和方向。后来加到 0.3 A 转了，见下一节。

### 2026-12-13 第 4 步：0.3 A 起转，方向和 RS05 相反

- 加到 0.3 A 开始转（0.1 A 不转），静摩擦在 0.1~0.3 A 之间（输出轴约 0.09~0.26 N·m），没再细分。云台摩擦前馈按 A 调，到时候要重新量。
- 正电流时 `pos_rad` 变大、`vel` 为正：正电流、正速度、角度变大三者同号，和 RS05 一样，所以用它的模块还是一个方向系数就够。
- 转向：从输出轴那一面看逆时针为正，和 RS05 相反（RS05 从输出轴那面看顺时针为正，见 `Gimbal/RS05_test/notes.md`「第 3、4 步：方向」）。
- 固件里正方向怎么来的：位置 = 编码器原始角 × 校准记录里的 `encoder_dir`（`Foc_ApplyEncoderDirToMechTheta`）。`encoder_dir` 在校准时按“磁场正向转时编码器往哪边走”定，所以正方向由三根相线的接法决定，和编码器芯片怎么装无关；电流方向另有一个 `closed_loop_dir`，也存在校准记录里。相线接法一样的几台方向一样，但没核过，每台装车前用这个工程核一次。
- 兼容 rs05 镜像方向一样：`comm_profile.c` 直接用伺服的 `p_act`、`v_act`（只减零点），`stride.c` 打包没有取反；电流也是原样交给 `Servo_SetDirectIq`。所以烧 rs05 镜像后也和真 RS05 相反。
- 方向照 RS05 的做法放在用它的模块里（gimbal.c 的 `direction`，值是 `GIMBAL_YAW_DIRECTION`、`GIMBAL_PITCH_DIRECTION`），JM 驱动不管方向，`JM_Motor_t` 不加方向字段：一个方向只存一份，gimbal.c 从 RS05 换成 JM 也只换函数名。
- 云台换成 JM（原生或 rs05 镜像都一样）、装法不变的话，两个方向宏都取反：现在 yaw −1、pitch +1，换成 yaw +1、pitch −1。这是推出来的，装好后在 RELAX 下手转核对（yaw 俯视逆时针、pitch 抬头时角度变大）。（后来定了云台不用 RS02，这条用不上，见「底盘四台」那节。）

### 2026-12-13 第 3 步：手转一圈 6.271 rad

- `set enable 1`、电流 0（桥开着、电流环给 0 A，转起来和没力一样）时手转输出轴一整圈：`pos_rad` −0.0201 → +6.2507，差 6.271 rad，比 2π 少 0.012 rad（约 0.7°，手转对不准）。
- 固件里的减速比 7.75 是对的：还是 8 的话一圈读 6.087，差 3%；现在差 0.2%。
- 测完脚本报 `read_memory: failed to read memory` 退出。OpenOCD 日志是先 `cannot read IDR`（SWD 连不上目标），后 `external reset detected`：C 板断过电或复位过，不是程序的问题。复位后 `jm_test_enable` 回到 0、驱动第二帧发 DISABLE；脚本退出时也另开连接去读 enable（一直读的时候不管怎么退出都会去读），读到 0，没写。

### 2026-12-13 底盘四台：和 node 1 一样；云台不用 RS02

- 底盘那四台 RS02 + JM 也用这个工程测过，都正常，结果和 node 1 一样：0.3 A 左右起转；正电流、正速度、角度变大同号，从输出轴那面看逆时针为正。四台的节点号、烧的哪个固件这里没记。
- 云台不用 RS02（定了），以后打算换成开源那款原电机：资料包 README 写的是 WK4310H 无框电机 + 自制 8:1 行星，资料包镜像的常数本来就是按它编的（减速比 8、Kt 0.23、游标 30/31）。
- 所以上面按 RS02 装云台推的方向宏取反用不上了。换新电机后，方向、起转电流、一圈多少 rad 都用这个工程重测（还是原生协议的话直接能用）。

## 主机检查（2026-12-13；测试代码在 `C:\Users\Lenovo\Desktop\jm_test\tools\jm_test_sim`，没进仓库）

- 怎么搭的：
  - C 板这边：`sim_fw.c` 直接 include 仓库里的 `App/robot.c`（好看到 static 变量），再编仓库里的 `jm.c`、`user_math.c`。CAN BSP 换成假的：过滤器照 bxCAN 掩码规则、3 个发送邮箱；没人应答时帧堵在邮箱里，TEC 每 ms 加 8 到 128、LEC 3。
  - 电机那边：4 个节点，各编一份资料包原样的原生 `comm.c`（常数取 fw_src 改过的 config.h、board_config.h：Kt 0.111、减速比 7.75）。伺服层照 servo.c 打桩：直接 Iq 收下的条件、DISABLE 关桥清目标、补定圈的条件、`Servo_SetMode`、`Servo_ClearFault`（故障条件还在时清不掉）。
  - 脚本这边：`jm_sim.py` 用 ctypes 加载 DLL，再起一个假的 OpenOCD TCL 服务器（`target current`、`catch` 包着的 `read_memory` / `write_memory`、`shutdown`），按 ARM ELF 里 nm 查到的地址和大小映射到 DLL 的变量，`CAN1->ESR` 接假 BSP 的错误计数；脚本连着时按真实时间推进（1 ms 一步）。`drive_watch.py` 给一直读的模式按时间喂输入、最后发 Ctrl+C。
- 怎么跑（Git Bash）：`bash build.sh`（CLion 自带的 MinGW 64 位，`-Wall -Wextra` 0 警告，输出 `%TEMP%\jm_test_sim\jm_test_sim.dll`），然后 `python -I run_tests.py <ARM 的 JM_test.elf> <仓库里的 jm_watch.py> AB`。A 是固件场景，B 是脚本。
- 2026-12-16：12-14 挪目录时 `build.sh`（和 `sim_fw.c` 的注释）里的 `Test_Module/JM_test` 没改，编不过，已改成 `Device_Test/JM_test`。`jm_watch.py` 补了故障位名字以后，拿 %TEMP% 里重新编的 ARM ELF（0 警告）重跑，92 项照旧全过。
- A（63 项）：
  - 上电：过滤器组 3 是 0x300 / 0x700，组 4 是 0 / 0（`SlaveStartFilterBank` 14）；第一帧 GET_STATUS，第二帧 DISABLE（Sequence 加 1，执行了）；之后每 1 ms 一帧 GET_FEEDBACK、每秒 10 次 GET_STATUS；状态帧原样存进 `jm_test_status`，DISABLE 的 ACK 进记录，`0x301`、`0x381` 不进；补定圈完成后警告清掉。
  - 出力：300 mA 帧；限到 ±1000 mA；−0.25 A 发 −250 mA；速度 +7、−6.5 rad/s 时发 0，5.9 时照常发；问状态那一轮顶掉一帧（300 ms 3 帧）；关掉时先 DISABLE 再 GET_FEEDBACK。
  - 换节点号：enable 被清 0，原来那个最后一帧是 DISABLE，新的先 GET_STATUS 再 DISABLE，换的时候关了中断；写 64 不换。
  - 发任意一帧：GET_DEVICE_INFO 的 ACK `09 55 00 02 01 7B 01 06` 进记录；ID 0x800、DLC 9 时 pending 变 2；别的帧都记，环形记录按顺序留最后 16 帧；邮箱满时 pending 一直是 1，有节点上电后发出去一次。
  - 注入 `0x205` 时节点 5 回 ACK INVALID_COMMAND（「容易错的」第 5 条，第一版测试没想到）。
  - 故障：主动上报的状态帧（FAULT、过流）收到了，电流帧不回 `0x300`；故障条件还在时 `CLEAR_FAULT` 回 FAULT_ACTIVE，条件没了回 OK，反馈恢复。
  - C 板停住 500 ms：电机一直保持 0.3 A（没有超时）；复位后第一帧 GET_STATUS、第二帧 DISABLE。
  - 总线没人应答时换节点号：DISABLE 进不了邮箱就一直等，有节点上电后换过去；全程没进 `Error_Handler`。
- B（29 项，脚本经假 OpenOCD）：`--once` 的解码；`set current`、`set enable`、`iq`；`info`、`config`（20 A、0.45、20000 Hz、Kt 0.111、7.75）；`scan`（节点 3 有两个时报「回了 2 帧」，还有节点 5，建议 `set id 3`；现在测的节点 1 单独报、不在扫描结果里）；`set id 5`；FAULT 的显示和 `clear` 两种结果；`send`（`0x445` 的应答、实时指令的提示）；`stop`（所有节点关桥）；`log`；参数不对时退出码 2；布局对不上时退出码 1、什么都不写；程序停住的提示；电机没电时 TEC 128 + LEC 3 的提示和状态帧过期的标记；一直读时输命令，Ctrl+C 退出前把 enable 清 0（电机关桥）。
- 测的时候改的：没人应答的提示先看 LEC 3（TEC 也会到 128，原来先报成了“发不出去”）；FAULT 时不再显示「直接 Iq 能用」；状态帧超过 300 ms 的标「过期了」。
- 没覆盖：真实伺服（开桥延迟、电流斜坡）、CAN 仲裁和时序、电机应答延迟；真 OpenOCD 的 `read_memory` 输出（写法和 rs05_watch.py 一样，那个在真板子上用过）；Windows 控制台里 Ctrl+C 和脚本自己起的 OpenOCD（同 rs05_watch.py）。
