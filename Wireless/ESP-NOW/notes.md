# ESP-NOW 双板通信笔记

> 记进度和注意事项。

## 当前进度（2026-11-28）

- 第 1 步的固件写好了：一个工程两种角色（`main/link_config.h` 的 `LINK_IS_BRIDGE`），自动配对、两个方向按帧透传、桥端自报 LINK_STATUS、车端每秒一行日志。两种角色 IDF 6.0.1 编译 0 警告，电脑上用假 IDF 接口跑过配对、断开、换板；**还没烧、没上板**。细节见最后一节。
- 定方向：一对经典 ESP32 同时承载控制（RM-Link）和调参（RM-Tuner），替换现在两套 Arduino 固件、两对板子的做法。
- 下一步：烧两块板，先只看两块 ESP32 连上，再接 C 板（最后一节「上板步骤」）。

## 现有两套协议的问题（合并时要解决）

- `Upper_Computer`（RM-Link）信道 1、单帧 ≤ 64 B；`Tuner_Computer`（RM-Tuner）信道 6、单帧 ≤ 180 B。帧格式相同（`A5` 帧头、裁判系统的 CRC8/CRC16），命令码冲突：`0x0001`、`0x0202` 两边都用；写参数 `0x0301`（i32）和 `0x0401`（float）；应答 `0x0302` 和 `0x0407`。
- 默认广播 + 车端锁定第一个发送方：没有 MAC 层应答和重传，同信道别的 ESP32 也可能被锁上。
- 波形一帧一个采样按 1 kHz 设计。按估算，1 Mbps 下约 50 B 的单播包连前导和应答占空口约 1.2–1.5 ms，整条链路每秒约 700 包上限，装不下（没实测）。
- 没有地址：车上有云台 C 板和 F405 两个终点，板间 CAN1 已占 54–65%，底盘调参不能经 CAN 转。
- 车载 ESP32 替 STM32 回心跳，分不清是 ESP32 在线还是主控在线。
- RM-Link 的 6 种模式和固件的 `ChassisMode_e`（4 种）、`GimbalMode_e` 对不上。

## 协议草案

- 链路：PC ─USB 921600─ 桥端 ESP32 ═ESP-NOW 单播═ 车端 ESP32 ─UART2─ 云台 C 板 / ─UART1─ F405。
- 串口帧 v2：`A5 | len(2) | seq | route | CRC8 | cmd(2) | data | CRC16`，route 高 4 位 src、低 4 位 dst，开销 10 B，data ≤ 200 B。CRC 算法不变。
- 地址：0 PC，1 桥端，2 车端，3 云台 C 板，4 F405，F 广播。ESP32 只按 dst 转发，不看内容；参数发给哪块板由上位机填 dst。
- 空口包：`0x52 | ver+flags | net_id | link_seq(u16) | 串口帧…`，link_seq 用来统计丢包。
- 命令码合成一张表，尽量保留 RM-Tuner 原编号（0x04xx 调参、`0x0407` 应答），控制帧改成和固件模式对应的 ROBOT_CMD（`gimbal_mode`、`chassis_mode`、flags、vx、vy、yaw、pitch、shoot）。
- 安全：控制 100 Hz；桥端串口 300 ms 无数据停发控制；C 板 100 ms 收不到控制帧进 RELAX，0x110 跟着发 RELAX；F405 沿用 50 ms 超时。急停独立帧连发到应答，控制帧里也带急停位，C 板锁存。

## 分步（只写当前这步要用的）

1. 先跑通：两边写死对端 MAC（menuconfig 里填），单播透传，串口帧 v2 + route 转发，桥端 LINK_STATUS，各级心跳。不接 STM32，用 PC 回环看 RSSI、丢包、往返时间。（2026-11-28 写好，和这里不一样的：MAC 不写死，用 demo 的广播自动配对；帧不加 route；两个上位机只认 C 板回的心跳算往返时间，不接 C 板时只看得到 LINK_STATUS 和车端日志。见最后一节）
2. 实测空口速率：1 Mbps 和 802.11g 6 / 12 / 24 Mbps 下每秒能发多少包、丢包率、距离，再决定波形要不要一包多个采样（草案是 8 通道 × 5 采样 = 160 B，每秒 200 包）。
3. 接 C 板：ROBOT_CMD + 失控保护 + 急停。
4. 接调参：PARAM_SET / VALUE / ACK，再按第 2 步的结果定波形帧。（2026-12-22 写好，没等第 2 步：波形先按 1 Mbps 估着定成一帧 5 个采样，见最后一节）
5. 接 F405（要先在 `.ioc` 里开一路 UART，确认第二版网表有没有引出）。
- 暂时不做、等用到再说：BOOT 键配对和 LMK 加密、NODE_INFO 版本握手、原始键鼠 RC_INPUT、发送优先级队列和聚合、RM-Link 原来的 MAX_SPEED 这类操作手参数。
- 去掉：车端 ESP32 断链后主动往 UART 发急停帧——C 板自己 100 ms 超时已经会进 RELAX，这一条只是重复。

## 还没定

- ~~串口只能被一个程序打开~~：2026-11-28 定了，先调参、后控制，一次只开一个上位机，不做转发。
- F405 用哪路 UART、哪几个引脚；C 板用 USART6 还是 USART1。
- 空口速率等第 2 步实测。

## 2026-11-28 定的：帧格式不动，只合并命令码

- 双板 ESP-NOW demo（SoftAP + 网页 + 广播心跳自动配对，`NODE_ROLE_MASTER` 单工程双角色）已经跑通，代码还没放进这个目录。车上用时空口包拆两层：空口头（magic、type 只留 PAIR / HEARTBEAT / DATA、link_seq）+ 一整帧串口帧原样透传；`espnow_recv_cb` 的定长 80 B 检查改成变长，单包按 ≤ 250 B 设计；GPIO、文本那套业务删掉。
- 一次只开一个上位机，所以 **串口帧不加 route**，沿用现有格式 `A5 | len(2) | seq | CRC8 | cmd(2) | data | CRC16`（开销 9 B），两个上位机的拆包、CRC 都不用改。上面「协议草案」里的 v2 帧和地址表先不做，等接 F405（第 5 步）真要区分两块板时再说。
- data 上限取 180 B（RM-Tuner 的值，帧最长 189 B）。RM-Link 的解析器 >64 B 记 len_err 丢掉，控制时 C 板不开波形就没事（波形默认关，要 SYS_CTRL 开）。
- 信道统一成一个（现在 RM-Link 1、RM-Tuner 6），两个上位机的桥端固件都换成自己写的这一版。
- 一版 STM32 固件里两类 cmd 都认，换上位机不用重烧；ESP32 两块板按角色各烧一次。
- 只开调参程序时没有控制帧：robot_cmd 加了超时以后云台会一直 RELAX。调参阶段 robot.c 继续用 `gimbal_test_cmd`（调试器给目标、出方波），调参帧只改参数，robot_cmd 到控制那一步再写。

更正上面「现有两套协议的问题」第一条：`0x0001` HEARTBEAT 和 `0x0202` LINK_STATUS 两边布局、含义都一样（6 B、12 B），不算冲突。真正重复的是写参数 / 应答两套，以及急停两种写法。

### 合并后的命令码表

按段分：`0x00xx` 链路与安全，`0x01xx` 控制下行，`0x02xx` 状态上行，`0x04xx` 调参；`0x03xx` 空着。

| cmd | 名称 | 方向 | 长度 | 来源 | 处理 |
|---|---|---|---|---|---|
| 0x0001 | HEARTBEAT | PC ⇄ 车 | 6 | 两边一样 | 保留。C 板回的 state：0 云台在闭环、2 无力（Gimbal_test_JM 看云台的实际模式，调参时没有控制帧也可能是 0；另外两个云台工程按控制帧的 mode 报）；1 不发（RM-Tuner 显示成“演示”，只有早先那份 Arduino 车载固件的演示模式会发） |
| 0x0002 | ESTOP | PC → 车 | 2 | RM-Link | 保留，作为唯一的急停：`active` 1 进 0 解。C 板用 0x0407 应答，RM-Link v1.1 按 seq 认（12-21） |
| 0x0102 | ROBOT_CMD | PC → 车 | 16 | RM-Link | 沿用 RM-Link 的 CHASSIS_CMD 布局（C 板里叫 ROBOT）：mode 0~4、yaw 对地绝对角、pitch 和 CAR_STATUS 回的同一种角；字段说明见 `PC/Upper_Computer/docs/PROTOCOL.md` |
| 0x0201 | CAR_STATUS | 车 → PC | 20 | RM-Link | 沿用 RM-Link 的布局，C 板只填 mode、flags、heading、云台两个角、err_code bit0，其余 0。RM-Tuner 也收，只看急停位 |
| 0x0202 | LINK_STATUS | 桥端 → PC | 12 | 两边一样 | 保留，桥端 ESP32 自己生成 |
| 0x0401 | PARAM_SET | PC → 车 | 6 | RM-Tuner | 保留（u16 id + float）。C 板只回 PARAM_VALUE，不另回 ACK |
| 0x0402 | PARAM_GET | PC → 车 | 2 | RM-Tuner | 保留。0xFFFF 读全部：C 板每 5 ms 回一个，发完回 ACK |
| 0x0403 | PARAM_VALUE | 车 → PC | 7 | RM-Tuner | 保留 |
| 0x0404 | WAVE_DATA | 车 → PC | 6 + 4n | RM-Tuner | 一帧一个采样，上位机还认，C 板不发，改发 0x0408 |
| 0x0405 | STEP_TEST | PC → 车 | 14 | RM-Tuner | 保留 |
| 0x0406 | SYS_CTRL | PC → 车 | 2 | RM-Tuner | 保留，12-22 加 action 5 调参时云台的使能（arg 0 无力、1 编码器、2 IMU）；去掉 action 4 EMERGENCY_STOP，急停改发 0x0002（2026-11-28 RM-Tuner 已改，见 PC/Tuner_Computer/notes.md；注意原来 arg 是 0 进 1 解，ESTOP 的 active 是 1 进 0 解） |
| 0x0407 | ACK | 车 → PC | 4 | RM-Tuner | 唯一的应答；result 0~4 包含 RM-Link 的 0~2 |
| 0x0408 | WAVE_BATCH | 车 → PC | 8 + 160 | RM-Tuner | 12-22 加：一帧 5 个采样 × 8 通道，隔 2 ms 一个，整帧 177 B，每秒 100 帧。布局见 `PC/Tuner_Computer/README.md` |

删掉：`0x0101` RC_INPUT（暂不做）、`0x0301` PARAM_SET（i32，MAX_SPEED 这类参数暂不做）、`0x0302` ACK（并进 0x0407）。

- 参数 ID（`0x01xx` yaw … `0x06xx` IMU）在 data 里，和 cmd 不是一个空间，数值撞上（比如参数 0x0401 = 底盘速度环 Kp、cmd 0x0401 = PARAM_SET）不冲突。
- `0x04xx` 底盘参数在 F405 上，接 F405 之前 C 板回 UNKNOWN_ID。

- 2026-11-28 C 板这边写好了：`Shared/Link/pc_link`（拆帧、打包）+ Gimbal_test_RS05 的 `App/robot_cmd`，USART1 921600 接车端 ESP32 的 Serial2（GPIO16/17）。收 0x0102、0x0002、0x0001，回 0x0201、0x0407、心跳。细节见 Gimbal_test_RS05/notes.md 最后一节。车端 ESP32 只要把 ESP-NOW 收到的帧原样写串口、串口收到的原样发回去。

## 2026-11-28 第 1 步固件（两种角色编译 0 警告、电脑上验过；没烧）

### 文件
- `main/link_config.h`：`LINK_IS_BRIDGE`（1 桥端 / 0 车端，git 里存的是 1）、信道 1、921600、车端 UART2 引脚（GPIO16 RX、GPIO17 TX）、LED GPIO2、心跳 100 ms、断开 500 ms、LINK_STATUS 200 ms。
- `main/frame.c/.h`：串口拆帧和打包，写法和 C 板 `PcLink_RxByte` 一样：只按已收字节数拆，收齐 5 字节帧头校验 CRC8 和长度，收齐整帧校验 CRC16；CRC8 错从帧头后 4 个字节里的第一个 0xA5 接着收（memmove 到开头），CRC16 错整帧丢。原来是 10 个状态的 enum + 把后 4 个字节重新喂一遍，2026-12-07 两边一起改的，规则没变（见最后一节）。
- `main/main.c`：Wi-Fi STA + ESP-NOW、配对、两个方向转发、桥端 LINK_STATUS、车端日志。
- `sdkconfig.defaults`：`sdkconfig` 被 .gitignore 忽略，手改过的 240 MHz、flash 80 MHz / 4 MB、`FREERTOS_HZ` 1000 记在这里。HZ 是 100 的话链路任务每圈等串口那一下是 10 ms。
- `tools/link_watch.py`：只接两块 ESP32 时看通不通。自动认串口（只试 CP210x / CH34x / FTDI，921600 下拆得出 LINK_STATUS 的是桥端，115200 下有 `link:` 日志的是车端），每秒一行：LINK_STATUS 几帧、车端 ESP32 在不在线、RSSI、这一秒桥端发几包（失败几包）收几包；车端插在同一台电脑上时把它的日志也打出来；退出时给结论（退出码 0 = 通）。`--loop`：车端 GPIO16、GPIO17 短接，每 20 ms 发一个心跳帧走一圈回来，量往返时间和丢帧，这样才验得到 DATA 那条路（LINK_STATUS 只说明链路心跳通）；接着 C 板时回来的是 C 板回的心跳（src 2）。打开串口时 DTR、RTS 先拉成无效，免得把 DevKit 复位；串口被 RM-Tuner、RM-Link、VS Code 监视器占着时打不开。离线测了 47 项：PROTOCOL.md 向量；拆桥端固件仿真写出的字节（前面加一段夹着 0xA5 的上电乱码）；假串口跑整个 main（认串口、排除 DAPLink、回环中位 8.7 ms 对上假设备的 8 ms 延迟、车端没连上 / 没短接 / 没有桥端 / 没插 USB 转串口几种结论）。

### 做法
- 两块板做的事一样：串口收到的字节拆成帧（两个 CRC 都对的才要），一帧装一个空口包发给对面；收到的帧原样写串口。cmd 不看，上位机的心跳由 C 板回（RM-Link、RM-Tuner 都只拿 src=2 的心跳算往返时间）。
- 空口包：`magic(u32，小端存下来是 "RMLK") | type(u8) | 一整帧`，最长 5 + 189 = 194 B。type 1 HEARTBEAT（车 → 桥，每 100 ms，没连上广播、连上了单播），2 PAIR（桥 → 车，每个心跳都回），3 DATA。空口格式再改就换 magic，旧固件的板子连不上。
- 配对（从 Web_test demo 改来）：
  - 车端没连上时只认 PAIR，收到就连上发它的桥端；连上以后只认这个桥端；500 ms 没收到桥端的包回到广播。
  - 桥端收到心跳：是现在这台车就刷新；不是的话，要现在这台已经 500 ms 没包了（或者还没认过车）才换，同信道两台车不来回跳。换的时候 peer 表里删旧加新。
  - 桥端重启（上位机开串口可能把 DevKit 复位）：车端还以为连着、照样单播心跳，桥端收到就直接认回。车端重启：广播心跳，桥端认出是同一台，照样回 PAIR。
  - demo 是“单播连续失败 3 次退回广播”，在发送回调里改状态；这里两边都按 500 ms 没收到对面的包算断开，配对状态只在链路任务里改，发送回调只记数。
- 桥端没认过车时，电脑发来的帧直接丢；认过以后不管在不在线都发，不在线时的失败算进 LINK_STATUS 的失败率。车端没连上时 C 板发来的帧丢掉。
- LINK_STATUS（0x0202，12 B，布局和两个上位机一样）每 200 ms 一帧：rssi（断开 -127）、channel、peer_online（500 ms 内收到过车端的包，说的是车端 ESP32，和 C 板在不在无关）、tx_ok / tx_fail、rx_count、loss_permille（最近 64 次发送的失败率，桥 → 车方向）。
- 车端每秒在 UART0 打一行（115200，串口监视器看）：同样几项（失败率是车 → 桥方向，桥端看不到的那一半），再加这一秒 C 板发来的字节数、帧数和写给 C 板的帧数。有字节拆不出帧：波特率或格式不对；一个字节都没有：C 板 TX 没接上或没在发。
- 桥端的 UART0 就是数据口：`app_main` 第一句把日志全关掉。上电时 ROM、bootloader 和进 `app_main` 之前打的几行（115200）关不掉，上位机拆帧会跳过。
- 链路任务放核 1（Wi-Fi 在核 0），串口驱动在任务里装，串口中断也在核 1：921600 下 128 字节的硬件 FIFO 1.4 ms 就满。每圈 `uart_read_bytes` 最多等 1 个 tick，再处理空口收到的包，两个方向都最多多 1 ms。
- LED（GPIO2）：常亮 = 连着对面，1 Hz 闪 = 没连上。
- 关了 Wi-Fi 省电（`WIFI_PS_NONE`）。手册说 ESP-NOW 默认的接收窗口本来就是一直收，关省电不是为了不漏包。

### 这一步没做的
- link_seq：这一步没地方用（LINK_STATUS 里没有收方向丢包的字段），第 2 步测丢包时再加。
- 发送队列 / 等发送回调再发下一包：现在每秒几十包。到第 4 步调参整表读回时 C 板一下回几十帧，车端一口气 `esp_now_send` 可能返回 `ESP_ERR_ESPNOW_NO_MEM`（手册也建议等上一包的发送回调再发），到时候再看。现在返回错误会记成发送失败。
- 空口速率：默认 1 Mbps，第 2 步实测再定（IDF 6 里用 `esp_now_set_peer_rate_config`，`esp_wifi_config_espnow_rate` 删了）。

### 验证（都在电脑上）
- IDF 6.0.1 编译：工程拷到 `%TEMP%\espnow_check` 两份，一份改成车端，两份都 0 警告（IDF 默认 -Wall -Wextra，大部分警告当错误；第一次编出来 `air_broadcast` 只有车端用，桥端报 unused，挪进车端那组变量）。bin 桥端 764944 B、车端 768592 B。
- frame.c 3053 项：PROTOCOL.md 的两个向量拆出来、打包出来都逐字节一致；假帧头 `A5 06 A5`、前面多个 A5、len 181、CRC16 错、长度 0 / 180；3000 帧夹随机噪声（噪声和数据里都有 0xA5）全拆出来、没有拆出假帧。
- main.c 两种角色：假 IDF 接口（每次 `uart_read_bytes` 走 1 ms，脚本按时刻注入空口包、串口字节，记下发出的包、写串口的内容、LED）各跑一条时间线。
  - 车端 48 项：开机先广播，桥端回 PAIR 后单播；C 板一次发两帧 → 两个 DATA、内容逐字节一样；桥端的 DATA 原样写给 C 板；别的桥端的 DATA、PAIR 不理；不带 0xA5 的噪声不出包；桥端断电 500 ms 后回到广播，这期间不发 DATA；换桥端能连上、peer 表删掉旧的；旧桥端再上电也不换；心跳间隔正好 100 ms；LED。
  - 桥端 99 + 11 项：没认车时丢帧；车 A 广播连上、回 PAIR；单帧、三帧背靠背都转；A 的帧写给电脑；A 在线时第二台车不理；干扰时 14 次里 5 次失败报 357‰；A 被干扰断开后广播，桥端认出是同一台照样回；A 断电 500 ms 后换成第二台、peer 表删掉 A，旧车的 DATA 不理；写给电脑的每一次都是一整帧、CRC 对（没有日志混进去），LINK_STATUS 每 200 ms 一帧、online / rssi / 信道对；桥端重启后靠车端的单播心跳直接认回。
  - 测试在 `%TEMP%\espnow_check\hosttest`，没放进工程。
- 没验：上板；空口实际的丢包、往返时间；DevKit 上 USB 转串口芯片跑 921600 的实际情况。

### 上板步骤（还没做）
1. 烧桥端：`LINK_IS_BRIDGE 1` 编译烧录；改成 0 编译烧车端；烧完改回 1。
2. 只两块 ESP32：两块都插这台电脑，关掉占串口的程序，跑 `python C:/Project/RM_Infantry/Wireless/ESP-NOW/tools/link_watch.py --seconds 10`，应是「车端 ESP32 在线」、每秒桥端收约 10 包（车端心跳）；车端 GPIO16、GPIO17 短接后加 `--loop` 再跑一次，回环发的都回来。两块板蓝灯都常亮。也可以车端插 USB 开串口监视器，看「车端 MAC …」「连上 …」和每秒一行。桥端插电脑开 RM-Tuner：状态栏应是「发射端 · CH1」「车载端」两个都绿、有 RSSI，「主控 没数据」（没接 C 板）；车端断电后不到 1 s 变成「车载端 没连上」（500 ms 超时 + 最多等一帧 200 ms 的 LINK_STATUS）。
3. 接 C 板（Gimbal_test_RS05 现在的固件，USART1 921600）：C 板 PA9（TX）→ 车端 GPIO16，PB7（RX）← GPIO17，共地。不开上位机时 C 板也每 50 ms 回一帧 CAR_STATUS（29 B），车端日志应是「C 板发来 580 B、20 帧」左右。
4. 开 RM-Link：往返时间有数、状态里的云台角跟着动；拔掉桥端 USB，C 板 100 ms 后无力。之后按 Gimbal_test_RS05/notes.md 上车。

### 编译（在 Git Bash 里，以后的对话要编时照这个）
- IDF 在 `C:\esp\v6.0.1\esp-idf`（CMake 里显示成 `E:/Dev/esp/v6.0.1/esp-idf`），工具在 `C:\Espressif\tools`，环境变量照 `C:\Espressif\tools\Microsoft.v6.0.1.PowerShell_profile.ps1`：`IDF_PATH`、`IDF_TOOLS_PATH`、`IDF_PYTHON_ENV_PATH`、`ESP_IDF_VERSION=6.0`，PATH 加 cmake、ninja、xtensa-esp-elf、ccache、venv\Scripts。
- `idf.py` 看到 `MSYSTEM` 只打一行“MSys/Mingw is no longer supported”的警告；没设 `ESP_IDF_VERSION` 会在组件管理器里抛异常，Git Bash 里直接跑时输出被吞掉、看起来像什么都没做。用 venv 的 python 写个小脚本，subprocess 里去掉 `MSYSTEM` 再调 `idf.py -C <工程> -B <工程>\build build`。
- 工程拷到 %TEMP% 再编，不碰工程里的 `build/`、`sdkconfig`（VS Code 插件在用）。第一次全量约 4 分钟，之后增量约 1 分钟。

## 2026-11-28 第一次上板：只接两块 ESP32（链路通；DATA 那条路、C 板还没测）

- 两块板都是 CH340（USB VID:PID 1A86:7523），这台电脑上桥端 COM21、车端 COM19（换 USB 口会变）。烧完车端以后 `link_config.h` 停在 `LINK_IS_BRIDGE 0`，提交前改回 1。
- 两块都插这台电脑、并排放在桌上，`link_watch.py --seconds 10`：认出桥端、车端；桥端 LINK_STATUS 每秒 5 帧，车端 ESP32 一直在线，信道 1；桥端每秒发 10 包（回给车端的 PAIR）、收 10 包（车端心跳），10 s 里失败 0；车端日志里发送失败也是 0、收包每秒约 10 个、C 板发来 0 B（没接）。车端日志的运行时间从 66 s 接着走，脚本开串口没把它复位。
- RSSI 两个方向差约 15 dB：桥端收车端 −40~−44 dBm，车端收桥端 −57~−58 dBm。两块板发射功率都是默认值，包一样大，所以差在板子本身或摆放、天线朝向上，原因没查。近距离没影响；拉远以后桥 → 车这个方向会先变差，到时候先换位置、对调两块板看看是跟着板子还是跟着位置。
- 还没测：DATA 那条路（车端 GPIO16、GPIO17 短接后 `--loop`，或者直接接 C 板）；接 C 板要先做线。


## 2026-11-29 架构与整车链路梳理

- 代码未改动，核对完当前从上位机到 C 板、F405 底盘的端到端链路和责任边界：
  - ESP-NOW 双板只做按帧校验（CRC8 + CRC16）与原样透传，不解析 `cmd_id`、不代回心跳、不发急停帧；无线链路质量由桥端每 200 ms 独立打包 `0x0202 LINK_STATUS` 上报 PC，车端每秒通过 UART0（115200）打印收发与串口拆帧计数。
  - 主控在线判定、RTT 计算（`0x0001` 心跳回显 `src=2`）、100 ms 失控保护、急停锁存（`0x0002`）及 20 Hz `0x0201 CAR_STATUS` 均由云台 C 板（`Shared/Link/pc_link` + `Gimbal_test_RS05/App/robot_cmd`）承担，再经 CAN1 `0x110`（100 Hz）转发底盘指令给 F405。
- 待推进事项不变：先做车端 GPIO16/17 短接 `link_watch.py --loop` 测 DATA 通路往返时间与丢包，做线接 C 板 USART1（PA9/PB7）联调控制链路，再开展空口速率与调参多帧突发压力测试。
- 车端供电与做线备忘（核对 C 板手册与原理图）：
  - ESP32 模组本身仅 3.3 V（GPIO 不耐 5 V），CH340 DevKit 底板带 `5V`（或丝印 `VIN`）脚经板载 LDO 转 3.3 V。
  - C 板丝印 `UART2`（`J30`，STM32 `USART1`）线序为 `1:RXD(PB7) / 2:TXD(PA9) / 3:GND / 4:5V(VCC_5V)`，串口上拉 3.3 V 可直连 GPIO16/17。但 `VCC_5V`（SY8510）整板上限 1 A（供 MCU + CAN 收发器后手册标余量 100 mA），而 ESP32 射频发射峰值达 350~500 mA：插电脑 USB 看车端日志时只接 `TX/RX/GND` 三根线不接 5 V；脱机上车优先从 PWM/DBUS 口的 `VCC_5V_M`（TPS54540，需接 24 V）取 5 V 进 ESP32 的 `5V/VIN`。
  - 实测经典 ESP32 只插 USB 运行时屏蔽罩稳态偏热（约 50 °C 上下、能按住），属 40 nm 射频常开（`WIFI_PS_NONE`）+ 240 MHz + 板载 AMS1117 压降的正常温升；上车固定时铁壳留出散热空间、别用热熔胶或泡棉全包死。

## 2026-12-07 frame.c 拆帧去掉状态枚举，和 C 板 pc_link 一起改（两种角色 IDF 0 警告、电脑上和旧版逐字节对过；没烧）

- 改法和 C 板 `Shared/Link/pc_link.c` 一样（见 Gimbal_test_RS05/notes.md 最后一节）：`Frame_RxByte` 删了 10 个状态的 `Frame_State_e`、`frame_state` 和 `frame_len`，只看 `frame_pos`（已收字节数，0 = 在找帧头）。收齐 5 字节帧头（`FRAME_HEADER_LEN`）时校验 CRC8 和长度，收齐 len + 9 字节时校验 CRC16，对了就返回帧长。`Frame_Resync` 不再把后 4 个字节递归喂回 `Frame_RxByte`，改成在里面找第一个 0xA5、memmove 到开头接着收。
- 返回帧长之前 `frame_pos` 已经清 0，但 `frame_buf` 没动：下一个 0xA5 来之前 `Frame_Get()` 拿到的还是这一帧，`frame.h` 里“下次调之前有效”照旧成立，main.c 不用改。
- 验证：
  - IDF 6.0.1 两种角色 0 警告（工程拷到 %TEMP% 编）。bin 桥端 764944 → 764688 B，车端 768592 → 768320 B；改之前这两个数和 11-28 记的一样。
  - 电脑上（%TEMP%\frame_simplify\test，没放进工程）：把 git 里的旧版和新版编进同一个程序，喂同一串字节，每个字节后比返回值、返回非 0 时的整帧、已收字节数（旧版在 WAIT_SOF 时算 0）、缓冲里已收的内容。
    - 定向 60 项全过：PROTOCOL.md 的两个向量、前面 1~4 个 0xA5、`A5 06 A5`、假 SOF 后 0~3 个字节、长度 0 / 180、CRC8 对但长度 181 / 0xFFFF 的帧头、CRC16 错、data 翻一位、拆完以后下一个 0xA5 之前 `Frame_Get()` 不变。
    - 随机字节流 5 组共约 7.9 亿字节、约 660 万帧，两版一致。
    - 9 种故意改坏的版本都在前 434 个字节内报不一致。
    - MinGW `-Wall -Wextra -Wconversion` 0 警告。
- 两块板上还是旧固件，拆帧结果一样，不用为这个重烧；以后因为别的改动重烧时会一起带上。

## 2026-12-20 目录迁移后的编译与烧录环境修复

- 工程从 `C:\Project\RM_Infantry\ESP-NOW` 迁到 `C:\Project\RM_Infantry\Wireless\ESP-NOW` 后，`build/CMakeCache.txt` 残留旧路径导致 `idf.py` 拒绝编译和烧录；同时 `.vscode/settings.json` 中的 `idf.port` 仍为 `COM19`、`clangd.arguments` 仍指向旧 `build` 目录。
- 已更新 `.vscode/settings.json`：`idf.port` 改为当前 CH340 所在端口 `COM11`（`esptool` 只读握手正常，芯片 `ESP32-D0WD-V3 rev3.1`，MAC `e0:8c:fe:59:1b:d0`），`--compile-commands-dir` 改为 `c:\Project\RM_Infantry\Wireless\ESP-NOW\build`。
- 已执行 `idf.py fullclean` 并完成新路径下的全量编译（当前 `LINK_IS_BRIDGE 1` 桥端，`ESP-NOW.bin` 为 `0xbab10` / 764688 B）；本次未执行烧录。烧录前按目标板确认 `main/link_config.h` 中的 `LINK_IS_BRIDGE`，换 USB 口时需重新确认端口号。

## 2026-12-22 调参也走这一对板子（两块 ESP32 的代码没改；上板通了，但车端信号弱、丢帧，原因没定）

- C 板（`Gimbal_test_JM` 的 `App/tuner`）和 RM-Tuner 都写好了，电脑上对打过。两块 ESP32 只按帧转发，cmd 不看，新加的 `0x0408` 照样过：data 168 B，没超 180 B 的上限。
- 开着波形时车 → 桥每秒约 100 帧波形（177 B）、20 帧状态、10 帧心跳；连上那一下还有 31 个参数值，隔 5 ms 一个。桥 → 车每秒 10 帧心跳加零星几帧。
- 空口占用只估过：1 Mbps 下一帧波形的包 182 B，加 MAC 头、前导、应答、退避约 2.7 ms，100 帧约 27%；别的加起来约 8%。所以上板先看 RM-Tuner 顶栏的丢帧率。车端日志里的发送失败也看一眼：`esp_now_send` 还是来一帧发一帧、没有排队，返回错误会记在里面。
- 丢帧多的办法，按省事排：C 板 `tuner.c` 的 `TUNER_WAVE_PERIOD` 2 → 4（波形 250 Hz，占用减半，只重烧 C 板）；两块 ESP32 用 `esp_now_set_peer_rate_config` 提速率（第 2 步，要测距离）。
- 一次只开一个上位机。RM-Link 的控制帧一到 C 板，调参就退出、波形停。

### 上板：车端信号弱、丢帧多，原因没定

波形 500 Hz，从 RM-Tuner 服务旁边录的，除了最后一行都是云台无力；桥端没换过、没重烧。两块板离多远、中间隔什么还没记：

| 车端 | 时间（12-22） | 桥端看到的 RSSI（dBm） | 丢帧 | 断开 |
|---|---|---|---|---|
| 旧板（MAC 尾号 31:68） | 18:17 以后，两段各 60 s | 在 −60 稳十几秒，用 6~8 s 滑到 −91，0.3 s 内跳回，22~24 s 一轮 | 10% | 两次，各约 0.3 s |
| 旧板，发射功率上限 8.5 dBm | 18:56，60 s | 照样滑下去再跳回，17~20 s 一轮 | 26% | 每轮 3~4 s |
| 新板（de:20，同型号，不限功率） | 19:12，75 s | −68~−85，中位 −74 | 0.87% | 没有 |
| 新板 | 19:15，60 s | 前 14 s −77，20 s 以后 −82~−85 | 16% | 没有 |
| 新板，桥端拿近（距离没记） | 19:25，187 s | −56~−84，中位 −63 | 界面上最大 0.0% | 没有 |
| 新板，桥端拿近 | 19:31 以后，使能着调了约十分钟 | 开头 5 s 录到 −57~−64，后来界面上看是 −63 | 界面上 0.0% | 没发现 |

- 新板没有旧板那种周期性的滑落，但信号弱，几分钟里在 −74 和 −85 之间慢慢变，弱的时候往返 200~600 ms。只录 75 s 就当成换板解决了，是错的。
- 已经排除的：
  - 桥端越跑越差：用 RTS 把桥端复位，前后 RSSI −75 → −76，没变。
  - 车端越跑越差：按车端 EN 复位，前后 RSSI 没有台阶，都在 −80 上下。
  - 发射负载：停掉波形 40 s（车端每秒 135 包 → 30 包），RSSI 还是 −79~−83。
  - 限发射功率：依据是 ESP-IDF 的 issue #19621（https://github.com/espressif/esp-idf/issues/19621 ，同样是 ESP32 rev3.1，信号慢慢掉再跳回，压到 8.5 dBm 就好，官方没回复原因），旧板上加 `esp_wifi_set_max_tx_power(34)` 试了没用，已撤掉。
  - 空口带宽、串口：信号好的时候 500 Hz 丢 0~0.1%，串口校验错一直是 0。
- 旧板断开的那几秒桥 → 车还是通的：跳回以后补到了断开期间采的波形，而 C 板 500 ms 没有电脑心跳就停波形，车端 500 ms 没听到桥端就不转发。新板这几段桥 → 车也几乎没有失败。电脑发给车的急停走的就是这个方向。
- 桥端拿近就好用：信号从 −80 到 −63 左右，三分钟一帧没丢，往返中位 10 ms、最大 43 ms。要是当时在半米以内，−63 就偏弱，说明板子或天线本身弱，离远一点就不够。
- 还没试的：换一块板当桥端，放在同一个位置比 RSSI；车端换一路 5 V；看模组是板载天线还是要外接天线的 IPEX 座。11-28 两块板并排放着，RSSI 也只有 −40~−44 和 −57~−58，比一般并排的 ESP32 弱不少，当时就没查。
- 信号弱下去以后包反复重发，在车端排队，波形最多晚到 2.8 s，排不下就丢。这时候别使能云台：看到的波形是旧的，上位机的振荡保护也跟着晚。
- 旧板上现在是限功率那版固件。它之前跑的是一份 12-20 编的串口排查版，每秒多打一行 `raw: total=… break=…`，源码不在仓库里。
