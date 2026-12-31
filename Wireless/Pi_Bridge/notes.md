# Pi_Bridge：树莓派当无线桥

> 记进度和注意事项。一步一个对话：开工前先看「当前进度」「开发流程」和这一步的条目；做完把结果记在这一步下面，再改「当前进度」。

## 当前进度（2026-12-31）

- 第 0 步做完：电脑上改、`git push -f board HEAD:main` 推到板子、`ssh k1` 编译运行的流程走通；CMake + 只打一行字的 main.c 在板子上 0 警告；CH340 接 C 板 J30，Pi 上是 `/dev/ttyUSB0`，921600 下 C 板 → Pi 通了（3 s 60 帧 CAR_STATUS，字节数正好对上）。细节见第 0 步下面的记录。
- 直接在 main 上做，不开分支（见「开发流程」）。
- 第 1 步（串口这半边）做完：拆帧直接编 ESP-NOW 的 frame.c，文件和主循环的安排定了，分 1a~1d 四小步（见第 1 步「架构和分步」）。1a 做完：第一版跑通（287b962），按评审改完（0954811），每秒还是 580 B，串口挂断能打印退出（pty 上实测）。1b 做完（9a9b99b）：接 C 板每秒 580 B 全部成帧、20 帧 CAR_STATUS，转 C 板角度跟着变、大小对得上（随手转的，方向没核对，不用查）。1c 第一版上板通了（07717a1）：每 100 ms 发一帧心跳，61 s 609 帧全回，往返 1~4 ms、平均 2.75 ms（第 3 步的基准）；Pi → C 板方向、C 板 12-07 新拆帧的收帧都验了。评审出的 send_heartbeat 几处 bff7f20 改完，复测和改前一样（见第 1 步记录「1c 第一版评审」）。1c 做完。1d 做完（12-09，没改代码，用 strace 看系统调用）：C 板断电程序照跑、每秒收 0 B，上电自己恢复（C 板 seq 从 0 重来）；拔 CH340 时 ppoll 的 revents 是 POLLIN|POLLERR|POLLHUP、read 返回 0，打“串口被挂断”、退出码 1，插回去还是 ttyUSB0；开串口第一秒偶尔多出来的旧帧是 CH340 芯片里存的（关串口后最先收到的 61 B），tcflush 偶尔漏一包，不改；可选的 stdin 发急停没做。细节见第 1 步记录「1d」。下一步第 2 步（UDP 这半边）。
- 第 2 步（UDP 这半边）做完（12-10）：
  - Wi-Fi 这一段：先拿自己在板子上练手写的 C 回环 `~/study/udp/udp_echo.c`（bind 9000，不进仓库）量，电脑的 `tools/udp_probe.py` 50 Hz 两次共 9000 包 0 丢，平常往返中位约 10 ms。但手机热点每隔一阵有几秒一段的卡顿：约 0.4 s 停一次、每次 60~100 ms，最长 235 ms，相邻回包间隔超过 100 ms（C 板的超时）每段 7~11 回。三路同时量，电脑→手机、Pi→手机同一时刻一起停，所以主要是手机热点自己，不是 Pi 的省电，省电先不关。网络打算换成：手机 USB 共享上网给新买的小主机，小主机开 Wi-Fi 当路由器，电脑、Pi 都连它，换好再量一次。
  - pi_bridge 加了 UDP 回环，拆法和分步见第 2 步「架构和分步」。第一版 b0c7347（`udp.h` / `udp.c` 和 run 里 UDP 那段是我写的，评审里必须改的三处我改了），评审剩下的 agent 改完（4fc26e7）。
  - 2a 上板：C 板接着，电脑 50 Hz 60 s 发 3000 收 3000、0 丢，往返中位 10.4 ms（和 udp_echo 一样）；pi_bridge 每秒收 = 发，串口照旧每秒 730 B 全部成帧、心跳往返 1~4 ms。中间又碰上一段热点卡顿（往返最大 103 ms，回包间隔超过 100 ms 11 次），串口那边不受影响。
  - 2b：端口被占时 bind 报 `Address already in use`、退出码 1；经 Wi-Fi 发 0 字节的包回 0 字节，300 B、2000 B 的包回 200 B（缓冲区大小）。
  - 顺带发现：经 Wi-Fi 时电脑收不到 Pi 回的 ICMP 端口不可达，Pi 上程序没开时电脑看着就是全丢（第 4 步 RM-Link 要知道）。
  - 细节见第 2 步记录。下一步第 3 步（接成桥）。
- 第 3 步（接成桥）开工（12-10）：
  - 电脑这边 `tools/udp_probe.py --mode hb` 写好（agent 写）：发心跳帧、收 C 板回的算全程往返、数 CAR_STATUS。打包和 PROTOCOL.md 的心跳向量、RM-Link 的 `protocol.js` 逐字节对过；本机假 Pi 上各项计数都对，echo 模式回归过。
  - 顺带查到：从后台起的 Python 调了 `timeBeginPeriod(1)`，约 3 s 后 Windows 11 又按 15.6 ms 取整，探针已经加了 `SetProcessInformation` 关掉；第 2 步“回包最大间隔 33~35 ms”多半就是这个。
  - pi_bridge 的转发：架构和分步定了（UDP → 串口按长度把关、不验 CRC；只改 main.c），见第 3 步「架构和分步」。
  - 3a 做完：第一版 ab57d58（两个方向的转发、对端、长度检查是我写的，评审里必须改的两处我改了），评审剩下的和每秒那行、UDP 间隔统计 agent 改完（9078fe5）；本机 WSL 用 pty 当串口、python 假 C 板测过坏包和 9 B / 189 B 边界帧。上板 60 s：电脑 ⇄ Pi 两个方向 0 丢，Pi 每秒那行和预计的一样，全程往返中位 15.2 ms（同时段 echo 10.7 ms）；“没回”的都是 C 板合并了成串到的心跳。热点卡顿那几秒，Pi 收包间隔有 5 秒超过 100 ms（C 板的超时）。细节见第 3 步记录「3a」。下一步 3b（边界包在板上再跑一遍；探针关了以后 sendto 报不报错，在板子回环上看）。
  - 拆文件（3a 之后，agent 拆，162551f）：两个方向的转发、对端、每秒的计数和那一行从 main.c 搬进 `bridge.c` / `bridge.h`，对外三个函数（`bridge_serial_to_udp`、`bridge_udp_to_serial`、`bridge_print_stats`）；main.c 只剩参数、打开、poll 循环和定时。行为不变：WSL 假 C 板复测、板上 20 s 都和拆之前一样。见第 3 步记录「拆文件」。
- 换网（12-18）：电脑、Pi 都改连小主机开的 FeixueAP（2.4 GHz 信道 1，10.42.0.0/24；Pi 10.42.0.131，电脑 WLAN 10.42.0.231），短名 `k1` 照样能用。udp_probe echo 打 udp_echo 50 Hz 60 s：0 丢，往返中位 2.3、最大 31.4 ms，回包间隔没有超过 100 ms 的（手机热点是中位 10.4 ms、每分钟几次超过 100 ms）。长时间的看 3c 的 10 分钟。板子仓库推到 939e5b3，在 `Wireless/Pi_Bridge` 下重编 0 警告，旧路径的 build 删了。Pi 的系统时间停在 12-10（NTP 没对上），不影响 pi_bridge。见第 2 步记录「换网」。
- 3b 做完（12-18，C 板 Gimbal_test_JM，没改代码）：电脑开两个端口冒充两台电脑。8 个该挡的包全记“长度不对”、一个字节没写进串口、对端不换；9 B、189 B、CRC16 错的帧原样转，C 板只丢了 CRC16 错的那帧；回包跟着最后一个发来有效包的走。对端关了以后 Pi 照发、发失败 0；板子回环上内核每帧都回了 ICMP 端口不可达，sendto 照样不报错（没 connect 的 UDP socket 不收这类错误）。电脑经 Wi-Fi 不回 ICMP。见第 3 步记录「3b」。
- 3c 做完（12-18）：hb 10 分钟，电脑 ⇄ Pi 两个方向 0 丢（Pi 收 30000；C 板回 29953 个，电脑收到 29953 个），没回的 47 个全是 C 板合并了成串到的心跳；丢弃计数全程 0；Pi 收包间隔最大 67 ms，没有超过 100 ms 的；全程往返中位 5.1 ms（≈ Wi-Fi 2.3 + 串口 2.75）。见第 3 步记录「3c」。
- **第 3 步做完。下一步第 4 步：RM-Link 加「UDP → Muse Pi」**（不是 Linux C 主线，agent 写、我审）。
- 换树莓派 5（12-24 开始，代替 Muse Pi）：网线插在小主机板载口 `lanboard0`（100 Mbps）。
  - 原来小主机这个口是 DHCP 客户端，等不到地址，试 4 次 × 45 s 就断开（链路本地地址也撤了）、过 5 分钟再试，只有每轮那 3 分钟连得上。12-24 把小主机的 `Wired connection 4` 改成 `ipv4.method shared`、`10.43.0.1/24`（改回去：`ipv4.method auto ipv4.addresses ''`），现在一直在线。
  - 树莓派 `eth0` 是固定地址（连接 `h-vision-direct`：192.168.137.2/24，另有到 192.168.31.200 的路由，是别的项目的配置，不动），不会来要地址。经网线登录走链路本地地址：`ssh -J feixue -o HostKeyAlias=pi5 ywt@fe80::b64c:6fe5:f8a0:1eec%lanboard0`（主机密钥 `SHA256:VMy+MBUqTWxc2z2+iuj1pMXRPD9Ibh0bdONFZiRMTO8`），电脑公钥已装。
  - 现状（12-24 读的）：Pi 5 Model B Rev 1.0，4 GB，Ubuntu 24.04.4（aarch64，内核 6.8.0-1060-raspi），glibc 2.39（和 Muse Pi 一样）；主机名 `ywt-desktop`，账号 `ywt`（在 dialout、sudo 组，sudo 要密码）；git、cmake、gcc、gdb、strace 都有，装了 ModemManager、没装 brltty，NTP 没对上。
  - 仓库推到 `~/RM_Infantry`（推送时更新工作区，和 Muse Pi 一样），1589cf7 的 `pi_bridge` 编译 0 警告。
  - 连上 FeixueAP：`wlan0` 10.42.0.10，默认路由走它；树莓派时钟慢约 2 分钟（和别的机器对日志时间要扣掉）。电脑加了 ssh 别名 `pi5`（HostName `ywt-desktop`，电脑要连着 FeixueAP）和 git 远程 `pi5`（`git push pi5 HEAD:main`，和 `board` 一个用法）。
  - 短名解析（12-24）：问两个网口的 DNS（`10.42.0.1`、网线那头的 `192.168.10.1`），`ywt-desktop` 都回 `198.18.5.75`（代理软件常用的假 IP 段），电脑是靠局域网组播（LLMNR / mDNS）找到 Pi 的。出过一次 `ssh pi5` 报“请求的名称有效，但是找不到请求的类型的数据”，过一会儿再连就好了（Windows 的 ssh 连 8 次全通，每次 0.3 s），原因没定。解析不了时按 IP 连：`ssh -o HostName=10.42.0.10 pi5`（`pi5` 配了 `HostKeyAlias pi5`，主机密钥照样对得上）；RM-Link 主机名直接填 `10.42.0.10`。IP 是 DHCP 分的，可能变。
  - 上位机显示“车辆离线”时分段查（不碰车）：树莓派上 `pgrep -a -x pi_bridge` 看它在不在跑；没在跑时，隔几秒读两次 `/proc/net/snmp` 的 `Udp:` 行，NoPorts 每秒涨约 55 说明电脑的包到了树莓派；再 `timeout 3 ~/RM_Infantry/Wireless/Pi_Bridge/build/pi_bridge /dev/ttyUSB0 921600 9001`（换个端口，上位机的包进不来，串口一个字节也不写），打出“状态 20 帧”说明 C 板在回。
  - 链路老断（12-24）：`pi_bridge` 打“串口被挂断”退出，内核日志里是 CH340 从 USB 上掉线又重新识别，16:14 开机后到 17:03 掉了 15 次（多数在 17:00~17:02，一次 `device descriptor read/64, error -71`）；`pi_bridge` 没开、车不动时也掉。Wi-Fi 从开机起没断过。加固接线后不掉了，应是接触不良：17:05 起 `pi_bridge` 连续跑了 19 分钟，内核没有新的掉线记录；抽看最后 150 s，每秒都是 20 帧状态，收包最大间隔多数 14~37 ms，有一次 114 ms（超过 C 板 100 ms 的门限）。再掉就边晃线边看：`journalctl -kf -n 0 | grep --line-buffered -E 'disconnect|attached'`（`ywt` 在 adm 组，不用 sudo）。另有一次 CH340 没掉、C 板约 23 s 一个字节没发（“状态 0 帧”），之后自己好了，没查。
  - 开调参波形时串口坏数据（12-25，原因见下一条，CH340 直插树莓派这条路不再试）：只有状态帧（580 B/s）时一个字节不坏；RM-Tuner 一开波形（C 板多发约 9 KB/s），`pi_bridge` 每秒收 7.5~9.6 KB、成帧只有 0.4~1.6 KB、状态 5~14 帧，波形帧基本全坏；调参断开立刻恢复。跟着数据量走。开着波形那阵 CH340 还掉过两次 USB，原因没查。同一个 CH340、同样的线换插电脑量过（脚本直接读串口，只发心跳和开 yaw 波形，不使能）：不开波形 580 B/s，开波形 9551 B/s，全部成帧、CRC 错 0、按 seq 丢 0 帧（6 s 波形帧 299 个）。C 板发送端、J30 接线、CH340 模块这次都没问题。插回树莓派换了个 USB 口（原来 `2-2`，现在 `4-1`）、不经 `pi_bridge` 直接读：不开波形 578 B/s 全好，开波形只收到 8012 B/s（少约 16%，是丢字节）、波形帧 0 个、CRC16 错 299，和 `pi_bridge`、USB 口无关。推断是树莓派上的 `ch341` 驱动收得不够快：主线源码没设 `bulk_in_size`，读请求只有 2 个、各一包 32 B（921600 下合起来不到 0.7 ms），状态帧 29 B 装得下，连着 177 B 的波形帧装不下。同样的现象有人在 Pi 5 上遇到过，换 CP2102N 就不丢（树莓派论坛 t=369231，没有结论）。改好的驱动（只加 `.bulk_in_size = 512`，源码取 kernel.org 的 v6.8.12，内核头文件解压在同目录、没装系统包）编在树莓派 `~/ch341_fix/`：`sudo bash ~/ch341_fix/install.sh` 装、同目录 `uninstall.sh` 撤，换内核要重编。装上量过（`/sys/module/ch341/taint` 是 `OE`，确实换上了），没用：开波形仍只收 7.6 KB/s、波形帧 0 个。开波形时 USB 传输约 230 次/s（读 `/sys/bus/usb/devices/4-1/urbnum`），一个 177 B 波形帧分成约 4 次，是芯片在连续数据中间发短包、每个短包结束一次请求，缓冲开大不起作用；主线驱动同时只排 2 个请求（usb-serial 核心定的）。沁恒官方驱动（GitHub `WCHSoftGroup/ch341ser_linux` 的 V1.9，只把读请求数 `CH341_NR` 4 改成 16，设备名变 `/dev/ttyCH341USB0`）编在 `~/ch341_fix/wch/`，装撤脚本同目录，装上量过：一样丢（约 430 次传输/s，仍只收 7.7 KB/s、波形帧 0 个），不是驱动排队的事，毛病在 CH340 和树莓派 USB 之间。CH340 经 USB 集线器（电脑上量好的那次就在集线器后面）没试。改走排针硬件串口（`dtoverlay=uart0-pi5`，开机后 `/dev/ttyAMA0`，J30 1←8 脚、2→10 脚、3—6 脚）：`~/ch341_fix/uart.sh` 加 overlay、撤掉改过的 `ch341`、关机，还没跑。沁恒驱动已经撤了，现在是内核自带的 `ch341`、`/dev/ttyUSB0`。看波形先走 ESP32。
  - 丢字节的原因（12-25）：Pi 5 的 USB 控制器（RP1 里的 DWC3）对直插的全速设备，每个 1 ms 帧只排几次批量读，设备回 NAK（暂时没数据）把次数用完，就要等下一帧才再问。921600 波特 1 ms 来 92 字节，CH340 的缓冲装不下就溢出，所以换驱动、多排读请求都没用；29 字节的状态帧装得下，所以不开波形没事。出处是树莓派官方内核的两个提交（2024-11-06）：bb53ca75f9e3 加了 `snps,enhanced-nak-fs-quirk`（GUCTL1 的 bit 19，一帧里多问很多次），803757627b48 给 RP1 的两个控制器默认打开。这块板的 Ubuntu 6.8.0-1060-raspi，驱动和设备树里都没有这一项。
    - 上板试过，方向对但不够（12-25）：用 `busybox devmem` 把两个控制器的 GUCTL1（`0x1f0020c11c`、`0x1f0030c11c`）从 0x8107998A 写成 0x810F998A，复测开波形 9134 B/s、波形帧 88 / 300、按 seq 丢 209 帧；不置位时是 7.9 KB/s、0 / 300、丢 297 帧，满的应是约 9551 B/s。丢的字节从约 17% 降到约 4%。之前换驱动、多排读请求，波形帧一直是 0，所以确实是控制器问得太稀，但官方这一项也做不到一个不丢。已经还原，没装开机服务，脚本删了。
    - 排针硬件串口这条没走（排针在壳里，要拆壳）。以后要走的话：这块板的设备树给 uart0 配了 DMA，树莓派官方因为丢数据、攒成大块才交上来把它去掉了（cc63d552b9aa、cd231d4775b1），所以别用现成的 `uart0-pi5`，也别跑 `~/ch341_fix/uart.sh`；`tools/pi5_uart.sh` 装的是不带 DMA 的 `car-uart0`（用 `fdtoverlay` 在这块板的 dtb 上套过，没真装过）。
  - 偶发 ping 超时（12-25，没解决）：电脑 `ping -t` 树莓派偶尔超时，最长连着 7 个（Windows 超时默认等 4 s，那次是将近 30 s）。三段同时量 120 s（电脑、树莓派各对 10.42.0.1 每 200 ms 发一个 DNS 查询，电脑同时每秒 ping 树莓派）：电脑 ⇄ 热点 600 个 0 丢、往返中位 1.9 ms；树莓派 ⇄ 热点丢 18 个，一阵一阵的，一次 0.4~1.8 s、没有固定周期；ping 丢的 2 个正好落在这些时刻。问题在树莓派这一跳。树莓派开机后没掉线重连过（两边日志都没有），信号 −45~−55 dBm，省电、蓝牙都关着，USB 上只有 CH340，周围没有金属遮挡。RM-Link 控车看着正常，但 `pi_bridge` 每秒那行里，约 130 s 有 12 秒收包间隔超过 C 板的 100 ms、最长 1.1 s，C 板两次掉到 mode 0（3c 那次 10 分钟一次都没超过）。原因没定。热点换到信道 6 对比（同一天）：电脑 ping 树莓派丢 0/120、树莓派 ⇄ 热点丢 3，但电脑、树莓派到热点两段往返最大都到 0.7 s（信道 1 那次最大 52 ms）；RM-Link 控车记录里超过 100 ms 的间隔更密，87 s 里 21 次、最长 226 ms。树莓派扫到信道 6 上有个比 FeixueAP 还强的手机热点，信道 1 上扫不到别的网络，改回 1。电脑默认路由走网线，WLAN 空得出来，下一步试电脑开 5 GHz 移动热点（AX203 支持 5 GHz GO）直连树莓派：少一跳，避开 2.4 GHz。
  - 电脑开 5 GHz 移动热点（`RM-PC`）直连（12-25）：树莓派能认证连上，但热点没给它分 IP（电脑上 UDP 67、53 没人监听；热点网卡收得到广播、一个单播都没发），树莓派 45 s 拿不到地址就断开重连，Windows 的 WLAN-AutoConfig 事件里每分钟连一次、断一次。热点关开一次以后 67、53 还是没人监听。树莓派失败几次后自己退回 FeixueAP，之后不会再回热点，要重启。静态地址没有试，这条路放下，回 FeixueAP（小主机热点信道 1）。树莓派上的 `pc-hotspot` 连接不删的话，电脑一开热点它就优先连过去（`sudo nmcli connection delete pc-hotspot` 删掉）。超时和停顿的原因仍然没定；要接着查，可以换一个 5 GHz 路由器对比。另外小主机自己（和电脑走网线经它转）连不上 FeixueAP 上的树莓派，ping、22 端口都不通，原因没查；要 ssh 得让电脑的 WLAN 连着 FeixueAP。
  - 停顿出在哪一段（12-25，电脑和树莓派各 50 Hz 对发，每个包记到达时刻）：只有热点 → 树莓派这个方向丢。120 s 里树莓派 → 电脑 6000 个全到；电脑 → 树莓派丢 99 个，最长一段连丢 22 个（0.42 s），到达间隔最大 838 ms，这些时刻树莓派发出去的包照常到。小主机上 `/usr/sbin/iw dev wlp2s0 station dump` 的 tx failed：对发 20 s，发给树莓派的涨 21，发给电脑的涨 0；同一段树莓派少收 22 个，对得上。排除了欠压（`get_throttled` 是 0）、后台扫描（NetworkManager 的 LastScan 停在开机 4 分钟）、信号（−38 dBm）、HDMI（没接）。热点的网卡是 Intel 7260，12-24 21:52 固件崩过一次（发送队列卡住 10 s）。是热点这张卡的事，还是树莓派 2.4 GHz 收不好，还没分开。
    - 下一步 `tools/pi5_hotspot.sh`（`sudo bash ~/pi5/pi5_hotspot.sh`）：树莓派自己开 5 GHz 热点 `RM-PI5`（信道 149，树莓派固定 10.44.0.1），电脑的 WLAN 直接连它，上面两种可能都绕开。3 分钟内没有设备连上就自动退回原来的 Wi-Fi；量过没问题再 `keep` 设成开机自动开。跑通了，实测在下面 USB 直连那节。
  - 链路（假 C 板顶替串口，电脑、树莓派都在 FeixueAP）：`pi_bridge` 接伪终端 + python 假 C 板（树莓派 `/tmp/fake_cboard.py`，不进仓库，重启就没），`udp_probe.py --mode hb --host ywt-desktop` 60 s 发 3000 收 2995、`CAR_STATUS` 每秒 20、坏包 0。但往返中位 17.9 ms，回包间隔超过 100 ms 4 次（约 1.1 s），正好每 15 s 一次。电脑、树莓派同时对 10.42.0.1 每 100 ms 发一个 DNS 查询、各 60 s：电脑 0 次超过 300 ms（中位 2.1 ms），树莓派 4 次约 1 s、间隔 15 s（中位 11.1 ms），问题在树莓派这头。NetworkManager 没记到扫描、蓝牙没在搜索；原因是无线省电：原来开着（内核 `brcmf_cfg80211_set_power_mgmt: power save enabled`），`nmcli connection modify FeixueAP 802-11-wireless.powersave 2` 关掉、重连以后 15 s 一次的卡顿消失。同样的 hb 60 s：发 3000 收 2987，往返中位 15.9、最大 114 ms；`pi_bridge` 每秒收包最大间隔中位 59 ms、没有超过 100 ms 的，回程有 3 次回包间隔 110~131 ms。DNS 对打：电脑中位 2.0 ms、树莓派 8.7 ms，都没有超过 100 ms 的。
  - 蓝牙对比（紧挨着各 60 s，条件同上）：关蓝牙（`bluetoothctl power off`，不用 sudo）发 3000 收 3000，往返中位 2.0、最大 47.8 ms，`pi_bridge` 每秒收包最大间隔中位 28 ms；开着时发 3000 收 2991，中位 9.1、最大 56.8 ms，收包间隔中位 58 ms。两次都没有超过 100 ms 的。树莓派 5 的蓝牙和 Wi-Fi 共用天线，跑 `pi_bridge` 前关掉。没设成开机就关（这块板像是别人的环境），以后做开机自启时放进服务里。
  - CH340 挪到树莓派 5、接上 C 板（12-24）。C 板这头走串口（J30 + CH340），不走 C 板的 USB：固件不用改；C 板复位、烧录时 `/dev/ttyUSB0` 还在（USB CDC 会掉线重新枚举，`pi_bridge` 碰到挂断就退出）；USB 口留给波形。
    - 只过串口（树莓派本机 `udp_probe.py --mode hb --host 127.0.0.1`，20 s）：发 1000 收 1000，往返 2.0~5.0、中位 3.6 ms。
    - 电脑经 FeixueAP 全程 20 s（蓝牙开着，重启后会自己打开）：1000 个心跳全到了 Pi、全写进串口，C 板回了 721 个，这 721 个全到了电脑。少的 279 个是 Wi-Fi 让心跳成串到达、C 板一次只回最后一个（Pi 收包最大间隔每秒 58~71 ms，本机是 20 ms）。往返中位 17.9、最大 64.6 ms，回包间隔超过 100 ms 1 次。`CAR_STATUS` 每秒 20。
    - 单独的充电宝供电，内核日志里没有欠压告警（只是轻负载）。
    - 关蓝牙（`bluetoothctl power off`，不用 sudo）以后全程 60 s：3000 个心跳全到 Pi、全写进串口，C 板回 2997 个（少的 3 个是合并的），往返 2.9~32.3、中位 6.4 ms，回包间隔最大 51.3 ms、超过 100 ms 0 次；Pi 每秒收包最大间隔中位 28、最大 49 ms。**全程验通。** 重启以后蓝牙会自己打开，跑 `pi_bridge` 前要再关。
    - 下一步是第 4 步（RM-Link 加 UDP）。用树莓派时主机名是 `ywt-desktop`，不是 Muse Pi 的 `k1`。
- **第 4 步做完（12-24）：RM-Link 桌面版多了「UDP → 树莓派」**，经 Pi 连真 C 板显示在线、往返时间和 C 板状态（没使能），见第 4 步记录。当晚经 UDP 发过使能的模式（`pi_bridge` 打印 mode 2、3，flags 0x01），车上的动作没记。下一步第 5 步（联调 + 失控保护）。
- **现在的接法（12-25）**：树莓派 5 用 USB 线直连 C 板的 micro USB（不用 CH340 了），`pi_bridge` 和 5 GHz 热点 `RM-PI5` 都开机自启，树莓派上电后电脑连 `RM-PI5`，就能用 RM-Link / RM-Tuner 连。用法和实测见下面「改成 C 板 USB 直连树莓派」。
- **开车一卡一卡的原因（12-30 晚上开的车，12-31 查的）**：两件事叠在一起，都不是树莓派丢包。第 ① 件找到办法了：打开无线网卡的流媒体模式（见下面「扫描怎么压住」），做进了 RM-Link 1.2.1，真车开过 7 分钟没再无力；第 ② 件没解决。数据是 12-30 20:20~23:49 那次开机（先后两台电脑控车，使能约 146 分钟）和 23:57 起的这次。
  - 查法：桥服务的日志每秒一行，`ssh pi5 "journalctl --user -u pi-bridge -b -1 -o short-monotonic"`（`-b 0` 是这次开机），看「最大间隔」和「串口被挂断」；USB 断开看 `journalctl -k -b -1 | grep "USB disconnect"`；哪台电脑连着看 `journalctl -b -1 -t wpa_supplicant -t dnsmasq-dhcp`。树莓派开着热点时对不上 NTP，钟差几天，和电脑对时刻用热点上“电脑连上”的那条记录换算。
  - ① **电脑的无线网卡做全频段扫描**。扫描时网卡离开 149 信道，一次停约 0.1 s，包压着一起到。样子是连着几秒、一秒停好几次。
    - 本机（AX203）实测，100 Hz、25 B 的包打 UDP 回环：平时往返中位 0.9、最大 3.2 ms，5500 个包 0 丢。调 `WlanScan` 触发一次扫描：2.2 s 里停 14 次，最长 131 ms；控制帧间隔超过 C 板的 100 ms 有 10 次（120~140 ms），每次整车无力 20~40 ms。同一时刻 `pi_bridge` 每秒的最大间隔是 123 / 139 / 127 ms，和开车时的几段（126~150 ms、一段 3~6 s）一样。
    - 不是所有扫描都卡：只监听不触发 5 分钟，系统自己每 60 s 扫一次（5 次，间隔很准），这种一次都没卡，29878 个包 0 丢、往返最大 3.8 ms。
    - RM-Link 显示的延迟是平滑过的（旧 0.7 + 新 0.3），用这次的数据推算，一次全频段扫描最高让它跳到 100 ms 左右，三四秒才回落。
    - 另一台电脑每段 9~11 s、每次停约 90 ms，起点隔 325 s 或 1809 s，很准，像定时触发的全频段扫描；中间有一段连着停了约 4 分半，停完它就从热点上断开了。这台没法实测，是照样子推断的。
  - ② **C 板到树莓派的 USB 会断**，多半是接触不良。12-30 那次开机内核记了 16 次断开，其中 12 次 0.2~0.6 s 就回来，全在使能时；另外 4 次断了 5 s 左右。每断一次，桥要约 1 s 才重新接上（`pi_bridge_usb.sh` 里的 `sleep 1`），这 1 s 整车无力。
    - 不是 C 板复位：有 7 次断开后 2 s 内模式就回到原来的，而复位后 IMU 要标定约 5 s 才让动。没有欠压、过流记录。
    - 21:54、21:56 各断过 5 s 左右（像是重新插过线，没核实）。之前使能 62 分钟断 11 次，之后使能 83 分钟只断 1 次。
    - 这两次开机插的口和以前不是同一个：现在是 `2-1`，在控制器 xhci-hcd.0 上；再往前 7 次开机都在 xhci-hcd.1 的 1 号口（`4-1`，有一次开机编成 `3-1`）。总线号每次开机可能不一样，认口要看它属于哪个控制器：`journalctl -k -b | grep "assigned bus number"`。那 7 次桥一共开了约 166 分钟、使能 29 分钟，只断过 1 次（5 s，车无力时）。照 21:54 以前的频率，29 分钟该断约 5 次，所以是这次的口或者插头没插好，分不清是哪个。
  - 以前没觉得卡，是因为开得少：12-30 以前那 7 次开机一共收了 76 分钟控制帧，12-30 一晚上光使能就约 146 分钟。扫描的卡顿以前就有：5 段，每段 3~4 s，最长 146 ms，其中 3 段碰上使能。另一台电脑是 12-30 晚上第一次连这个热点，一段卡 9~11 s，比本机（3~6 s）长。
  - **1.2.0 第一次开车（12-31 01:09~01:20，本机，使能 11 分钟）**：
    - USB 没断过：这次开机到 01:21 共 84 分钟，一直在 `2-1`。
    - 每秒约 105 包，每秒最大间隔的中位数 16 ms。超过 100 ms 的有 4 处共 7 秒（113~143 ms），包一个没少，是压着一起到的。
    - 其中 2 处各 1 秒（113、114 ms）正好是电脑认出手柄的时刻（事件日志 Kernel-PnP/Configuration，01:16:17、01:18:22；01:16:10 第一次认出来时也停了 69 ms）。原因没查，开车前先把手柄插好。
    - 另外 2 处（01:15:56 连着 2 秒、01:18:34 连着 3 秒，每秒停 128~143 ms）样子和全频段扫描一样，而自动配置一直是关的。Windows 事件日志里没有对得上的；关着时 `WlanGetNetworkBssList` 也返回 50，不能靠 AP 最后出现的时刻判断扫没扫。猜是驱动自己的漫游扫描（网卡属性「漫游主动性」现在是「3. 中间」）或者 Wi-Fi 直连在搜设备，没验。
  - **1.2.1 第一次开车（12-31 12:09~12:16，本机，使能 7 分钟，一直是不跟随）**：每秒最大间隔中位 16、最大 69 ms，超过 100 ms 的 0 秒（1.2.0 那次 11 分钟里有 7 秒，最长 143 ms）。途中网卡照样扫了两阵，连上热点后第 482~492 s、651~658 s，每秒停 49~69 ms，车没无力。USB 没断。RM-Link 是连上热点 449 s 以后才开的，没碰上第 180 s 那次。
  - **本机每次连上热点后第 180 s 必卡一次**，连着 3~5 秒、每秒停 120~150 ms：日志里连上后第 180 s 正在控车的 8 次都有，12-31 又专门测了 5 次也都有（13/13），前提是网卡启动以后没开过流媒体模式。验一个办法管不管用就看这一下：连上后放 4 分钟，看 `AP-STA-CONNECTED` 之后第 180 s 那几行的「最大间隔」。
    - **关自动配置挡不住**（12-31 01:30 验的，连上 16 s 后关掉，车无力）：第 181~183 s 照样停 128、143、129 ms。
    - 是电脑网卡在扫，不是树莓派：另一台电脑 12-30 开机秒 3486.8 连上，3667 起也开始卡，时刻一样、样子不同（每次停 90 ms 左右、时间更长）；树莓派日志那几秒没有相关的动静。
    - 推断是驱动自己的后台扫描：全程录 WLAN 服务的 RPC，第 180 s 那次没有任何进程请求扫描；本机驱动 `Netwtw14.sys`（24.80.0.2）里有 `BG_SCAN_DENY_REASON_*`、`BgScanShortTimeout`、`BgScanLongTimeout`、`BgScanGlobalBlocking` 这些字符串，`BgScanGlobalBlocking` 和 `RoamAggressiveness` 在同一张表里。
    - 驱动的 `BgScanGlobalBlocking` 不管用（12-31）：在 `HKLM\SYSTEM\CurrentControlSet\Control\Class\{4d36e972-e325-11ce-bfc1-08002be10318}\0002`（本机 AX203 的设置）加字符串值 `2`、重启网卡，第 180 s 照样停 128~137 ms。值已经删掉。它不在 `Ndi\Params` 里，`Remove-NetAdapterAdvancedProperty` 找不到，要用 `Remove-ItemProperty`。办法出自 https://dev.moe/en/3183 ，那边是 AX201。
    - 另一个扫描来源是 Windows 的定位服务（`lfsvc`，跟踪 WLAN 服务看到的），不定时请求一次，约 3.5 s。
  - 没定的：另一台电脑还有 10 次孤立的 0.1~0.4 s 停顿，23:05 以后有些时段平时的间隔也常到 50 ms，都没查。
  - 打算：USB 换回以前那个口（xhci-hcd.1 的 1 号口，一般编成 `4-1`）、把插头固定住，再断就换线；桥的重连缩短到 0.3 s 左右；另一台电脑换上新版，看还卡不卡。
  - 扫描怎么压住：
    - **打开流媒体模式（管用，12-31 台架，本机）**：`WlanSetInterface` 把第 2 项（后台扫描）设成 FALSE、第 3 项（流媒体模式）设成 TRUE，普通权限就能改，不动系统设置。第 180 s 那次不来了；偶尔还会扫一阵，但每次离开信道从约 120 ms 缩到约 50 ms，够不着 C 板的 100 ms。测法：100 Hz、25 B 的包发到树莓派，按到达时刻算每秒最大间隔。

      | 网卡状态 | 第 180 s | 全程最大 |
      |---|---|---|
      | 重启网卡后，不开 | 131~139 ms | 139 ms |
      | 断开重连，不开 | 128~139 ms | 139 ms |
      | 断开重连，开着 | 11 ms | 18 ms |
      | 连着开 20 分钟 | 11~13 ms | 66 ms，12 万个包 0 丢 |
      | 开过又关掉，断开重连（两次） | 54~58 ms | 66 ms |

    - 开着一共测了约 37 分钟，经过第 180 s 7 次，没有一秒超过 100 ms。
    - 设它的进程要一直拿着 `WlanOpenHandle` 的句柄，关掉句柄就恢复，Wi-Fi 不会断。**Wi-Fi 一断开这个设置就没了**，重连后要重新设（没连上时设返回 5023）；台架上每 2 s 读一次、掉了就重设，连上后约 1 s 恢复。
    - 做对照要先重启网卡：开过一次以后，就算关掉、断开重连，扫描停顿也还是短的，重启网卡才回到 120 ms 以上。
    - 为什么管用（推断）：Linux 的 Intel 驱动给扫描定了几档节奏（`iwlwifi/mvm/scan.c` 的 `scan_timing`，离开 / 回来，单位约 1 ms）：平时 120 / 30，低延迟 44 / 95，另一档 37 / 30。本机量到的也是这三种：没开时每次停约 120 ms；开着时约 50 ms、隔约 140 ms 一次；还有一种约 50 ms、隔 70 ms 一次。多半是同一套固件参数。
    - RM-Link 1.2.1 连树莓派时自动开，用打包好的 exe 验过第 180 s（1.1.0 停 127~143 ms，1.2.1 是 13~28 ms），做法见 `PC/Upper_Computer/notes.md`「2026-12-31」。
    - 没验的：另一台电脑（网卡得支持这个模式）。GitHub 上 FerdinandoConte/vetro 的 PR 206 说它停不住约 5 分钟一次的全频段扫描，和这里看到的一致：扫描还在，只是每次停得短。
    - **关掉 WLAN 的自动配置能挡住 `WlanScan`**（要管理员），挡不住网卡自己的后台扫描，见上面「第 180 s」。RM-Link 1.2.0 用过，1.2.1 换成了流媒体模式。手动的话先连上 `RM-PI5`，再 `netsh wlan set autoconfig enabled=no interface="WLAN"`，开完车改回 `enabled=yes`。本机试过（12-31，车无力）：关着的 71 s 里触发扫描直接被拒（`WlanScan` 返回 50，不支持），每 60 s 一次的小扫描也没了；100 Hz 发 66 s，6600 个包 0 丢，一次没停，往返中位 1.0、最大 12 ms。没关时同样触发一次要停 14 次。只测了一分钟，另一台电脑没试。
      - 改回 `enabled=yes` 的那一刻 `RM-PI5` 会断开（事件日志写“网络被用户断开”），它是手动连接，不会自己连回来，所以开完车再恢复。`netsh wlan connect name="RM-PI5" interface="WLAN"` 约 1 s 连上，RM-Link 不用重连，自己接着发。
      - 关着时 Wi-Fi 掉了不会自动重连，也搜不到、换不了别的网络（`netsh wlan disconnect` 也不起作用）；设置是存盘的，忘了恢复的话平时上网会受影响。
    - 不想每次关，就让电脑插网线接一个 5 GHz 路由器、树莓派连路由器：电脑的无线网卡不在这条路上，哪台电脑都一样。
    - 垫底的办法：C 板 `PC_LINK_TIMEOUT_MS` 从 100 放宽到 200 ms，盖得住扫描的停顿（最长 140 ms），扫描时不会再无力；代价是真断线时车多跑 0.1 s。没定。

## 要做成什么样

RM-Link 多一种传输方式：桥可以用两块 ESP32，也可以换成树莓派。

```
现有（不动）：RM-Link ─USB 串口 921600─ 桥端 ESP32 ═ESP-NOW═ 车端 ESP32 ─UART 921600─ C 板 USART1
新加：        RM-Link ═UDP（Wi-Fi，现在是小主机开的 FeixueAP）═ 树莓派上的 pi_bridge ─CH340 921600─ C 板 USART1
```

- RM-Link 的「传输方式」下拉框加一项「UDP → 树莓派」，填主机名（默认短名 `ywt-desktop`）和端口（默认 9000）；「串口 → ESP32 发射端」「模拟车」不动。
- C 板固件不改。两种桥到 C 板都是 J30（外壳丝印 UART2，即 USART1）这一个口、同样的帧，一次只能接一样：车端 ESP32，或者 Pi 的 CH340。
- pi_bridge 做的事就是两块 ESP32 加起来做的事（见 Wireless/ESP-NOW/notes.md「做法」）：
  - UDP → 串口：一个 UDP 包就是一整帧，原样写串口，记下发包的地址。
  - 串口 → UDP：字节过拆帧（CRC8、CRC16 都对才要），一帧一个 UDP 包，发给最近一次来包的地址；还没来过包就丢。
  - cmd 不看。

- **改成 C 板 USB 直连树莓派（12-25，上板通过）**：CH340 直插 Pi 5 丢字节治不好（见上面），改用 C 板自己的 micro USB 接树莓派 USB-A，线要能传数据。
  - 固件（Gimbal_test_JM）：`Shared/Link/pc_link_usb.c/.h`。收：`CDC_Receive_FS` 只把一包交给主循环，处理完才放行下一包，没处理完时对面排队等；发：两块 512 B 轮流攒。`pc_link` 改成每条路一份拆帧状态，串口（ESP32）和 USB 两条路同时收、回帧两边都发（两边都接着电脑时，各自会收到对方心跳的回显）。USB 上原来的 VOFA 陀螺仪输出停了（只有一个虚拟串口）。
  - 树莓派：用 `tools/pi_bridge_usb.sh`（现拷在 `~/pi5/`）代替手敲 `pi_bridge`：按 `/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_*` 找串口，C 板复位、烧录时 `pi_bridge` 读到挂断退出，它等串口回来再起一次。
  - 用法：① 烧 Gimbal_test_JM；② 用能传数据的 micro USB 线接树莓派 USB-A 和 C 板（只插 USB 板子就能跑，IMU 加热要 24 V）；③ 要查链路就跑 `ssh pi5 "python3 ~/pi5/serial_probe.py"`（只发心跳和开 IMU 波形，不使能）：波形帧约 600（500 Hz 固件；`~/pi5/` 里的旧脚本写着应约 300，要重新拷）、seq 丢 0、心跳回得全、IMU 在更新才算过，刚上电要等 IMU 升温、标定完；④ `ssh -t pi5 "sh ~/pi5/pi_bridge_usb.sh"`，接 RM-Tuner / RM-Link。
  - 上板结果（12-25）：
    - 枚举成 `0483:5740`、`/dev/ttyACM0`。ModemManager 只记了一条 `not supported by any plugin`，没占这个口。
    - 树莓派直连 C 板，开 IMU 波形 60 s：收 2998 帧（应约 3000）、坏 0、seq 丢 0；心跳 596 发 596 回，往返最大 4 ms。IMU 在更新只用探针查过 6 s（以前插 USB 弄停过 BMI088 采样：Gimbal_test_RS05、OTG_FS 优先级 0；本工程是 6）。
    - 经 pi_bridge 从电脑走全程：心跳 20 Hz 30 s，600 发 599 回，往返中位 20 ms、最大 169 ms。开波形那次收了 319 帧、seq 丢 0，约 6.6 s 后停了：电脑 → 树莓派方向卡了 0.73 s，超过固件的 `TUNER_PC_TIMEOUT_MS`（500 ms），固件按超时停波形。是上面记的 Wi-Fi 停顿，不在 USB 这段。
    - 蓝牙开 / 关复测（经 pi_bridge，电脑在 FeixueAP）。开着（上一条那次，测完查到是开的）：往返中位 20 ms、30 s 里回包间隔超过 100 ms 10 次，波形停过一次。关掉（心跳 50 Hz 60 s、波形 20 s）：3000 发 2998 回，往返中位 3.8 ms、最大 208 ms，回包间隔超过 100 ms 1 次；波形 999 帧、seq 丢 0、没停过、最大间隔 44 ms；树莓派收电脑的包每秒最大间隔中位 28 ms、超过 100 ms 的 1 秒。0.4~1.8 s 的长停顿这次没碰到（偶发的，不能算解决）。`pi_bridge_usb.sh` 起桥前自己关蓝牙。
    - 实际使用（12-25，蓝牙关，看 `pi_bridge` 每秒那行）：控车（RM-Link）约 1.5 分钟，虚拟串口没掉、没有坏帧和发送失败，电脑发来的包每秒最大间隔大多在 60 ms 以内，只有一次 149 ms 超过 C 板的 100 ms。之后看波形约 3 分钟（约 9.5 KB/s）没停过，心跳本来 100 ms 一帧，间隔最大 217 ms。0.4~1.8 s 的长停顿这几分钟没出现。
    - 树莓派自己开 5 GHz 热点（`tools/pi5_hotspot.sh`，`RM-PI5`、信道 149，树莓派固定 10.44.0.1；无线国家码没设（00）也开得起来；电脑 WLAN 连它，上网走网线）：心跳 50 Hz 60 s，3000 发 3000 回，往返中位 2.4 ms、最大 9.7 ms，没有超过 100 ms 的间隔；波形 20 s 999 帧、seq 丢 0、最大间隔 22 ms。开着热点时树莓派不上外网。
    - 热点设了开机自启（`sudo bash ~/pi5/pi5_hotspot.sh keep`，自动连接、优先级 100，高过 `pc-hotspot` 的 10；起不来时 NetworkManager 还能去连别的）。重启实测（12-25）：掉线后约 50 s 在热点上连到树莓派，桥服务自己起来、蓝牙关着；信道 149、802.11ac、电脑侧信号 86%；心跳 50 Hz 30 s，1500 发 1498 回，往返中位 2.5、最大 9.3 ms，没有超过 100 ms 的间隔。
    - 热点上按名字 `ywt-desktop` 能解析到 10.44.0.1，RM-Link / RM-Tuner 的默认主机名和 `ssh pi5` 照用；别用 `ywt-desktop.local`，它解析到树莓派的 docker0（172.17.0.1）。树莓派要上网（git pull、apt）时临时 `sudo nmcli connection up FeixueAP`（没试过；ssh 会断，电脑改连 FeixueAP），重启后回热点。重新跑脚本建热点（改密码）会把自启清掉，要再 `keep`。
    - 电脑上 `RM-PI5` 是手动连接，电脑重启或掉线后不会自己连。
    - 换网或 Wi-Fi 掉线后旧的 ssh 会话没收尾，旧脚本和 `pi_bridge` 还占着串口和 9000，新起的一直报 `bind: Address already in use`；`pi_bridge_usb.sh` 起桥前先把旧的停掉。经这种旧桥测的结果也不准：同一热点 30 s 里有 8 次超过 100 ms（最长 141 ms），停掉换新的以后一次都没有（推断是它往断掉的会话打每秒那行时偶尔卡住）。
    - 连不上先看电脑的 Wi-Fi 还连着没有：这台电脑的无线网卡出现过被驱动断开、之后不自己重连（事件查看器 WLAN-AutoConfig 8003）。
    - 开机自启：`sh ~/pi5/pi_bridge_usb.sh install`（取消 `remove`），装成 systemd 用户服务 `pi-bridge` 并 `loginctl enable-linger`。这台 Pi 是 Ubuntu（systemd 255），给自己开 linger 不用密码，整个过程不用 sudo。装好以后不带参数跑脚本是看它的日志（`journalctl --user -u pi-bridge -f`），停 / 起 / 重启是 `systemctl --user stop|start|restart pi-bridge`；直连串口查链路（`serial_probe.py`）要先停它。服务指向装时用的那个脚本文件，脚本换了位置要重装一次。
    - 重启实测（12-25）：开机后服务自己起来、当场接上 C 板、蓝牙 `Powered: no`、Wi-Fi 回 FeixueAP。刚开机就从电脑发 10 s 心跳：500 发 491 回、回包间隔超过 100 ms 2 次（最长 106 ms）；约 1 分钟后再发 30 s：1500 发 1498 回，往返中位 4.3、最大 96 ms，没有超过 100 ms 的。前一次的抖动只碰到这一回，像是刚开机系统忙，没查。
    - journald 给转眼就退出的进程记不上单元名：脚本里关蓝牙的子进程打完那行要多活 1 s，`journalctl -u` 才查得到。
  - 认不到时先怀疑线：只能充电的线、插头没插到底、口坏，表现一样——电脑和树莓派都没有任何枚举记录，连报错都没有。DAPLink 读 GPIOA_IDR（0x40020010）的 bit 11（PA11 = D-）能分清：主机接着时 D- 被主机下拉、基本是 0，一直是 1 就是数据线没通到主机（同时 OTG_FS 的 DSTS 里帧号 FNSOF 一直是 0）。这次换了一根线就认到了。
  - 电脑上验过：`test_firmware.py` 42 项（两条路各跑一遍，另测拔插、没人读、两条路的字节不串、成批请求），RM-Link、RM-Tuner 其余测试通过，Gimbal_test_JM、Gimbal_F405_JM ARM Debug 0 警告。

## 定下来的（2026-12-07）

- 代码放 `RM_Infantry/Wireless/Pi_Bridge/`，和 `ESP-NOW/` 并列（2026-12-14 目录整理以前两个都在仓库根目录下）。命令码和 data 布局直接 include `Shared/Link/pc_link.h`（只依赖 `stdint.h`，Linux 的 gcc 能直接编），协议只存一份。板子上的 `~/study/gimbal_comm`（tag v1）留作存档，不再往里写。
- **Pi 不生成任何帧**：不发控制帧、不替电脑续命、不发自己的心跳。电脑、RM-Link、Wi-Fi、pi_bridge 哪一环断了，C 板都收不到控制帧，100 ms（`PC_LINK_TIMEOUT_MS`）后整车无力，和 ESP-NOW 那条一样。心跳由 RM-Link 发、C 板回，量的是电脑 ⇄ C 板全程。
  - 第 1 步为了单独测串口，Pi 会自己发心跳；第 3 步接成桥时一定要删掉。C 板只看 src，Pi 的心跳它也会回一份，转到 RM-Link 后，RM-Link 拿 Pi 的时间戳和自己的时钟相减，往返时间就乱了。
- 用 UDP 不用 TCP：控制帧过时就没用，不要重传造成的卡顿；帧自带 CRC 和 seq。
- 1 个 UDP 包 = 1 帧：RM-Link `app.js` 的 `tx()` 每次编码一帧、调一次 `transport.write`，UDP 传输层一次 write 发一个包就成立。所以 UDP 那边不用拆帧，只有串口这边要拆。
- RM-Link 的 UDP 放 Electron 主进程（Node 的 `dgram`），经 preload + IPC 给页面用。网页里发不了 UDP，所以只有桌面版有这个选项，网页版（Chrome / Edge 打开的）没有。
- pi_bridge 单线程 `poll`：同时等串口 fd、UDP socket 和定时（每秒一行统计）。
- 串口设备、波特率、UDP 端口都从命令行给，不写死（以后换 Jetson 这类小电脑也能直接用），定成 `pi_bridge /dev/ttyUSB0 921600 9000`（12-10 定）：UDP 端口 9000，第 4 步 RM-Link 的默认值跟它。C 板这一路是 921600 8N1。

## 先不做的

- LINK_STATUS（0x0202）：ESP32 桥端自己生成，Pi 先不发。RM-Link 的 RSSI、丢包率会显示 `--`；「在线」看的是 CAR_STATUS，往返时间看 C 板回的心跳，这两个照常。
- RM-Tuner 走 UDP：要用 Pi 调参时再加。
- 视觉命令码（0x03xx）、多线程、gdb：视觉阶段、用到再说。
- 比赛时控制一般走官方链路，这个桥是平时练习、调试用的（规则手册还没看）。

## 开发流程

源码只在电脑上的 `C:\Project\RM_Infantry` 改；板子上的 `~/RM_Infantry` 只用来编译、运行，不在上面改。和烧 STM32 一样：电脑上改完，“推”到板子上跑。

- 不在板子上（SSH FS）直接改：两份会对不上；SSH FS 新建的文件是 CRLF。走 git 推过去，板子上检出的是 LF（电脑 `core.autocrlf=true`，仓库里存的是 LF）。
- 在 CLion 里写（打开 `Pi_Bridge` 目录），工具链用 WSL：
  - CLion 默认工具链的 C 编译器是 PATH 里的 `arm-none-eabi-gcc`，拿它编 Linux 程序，CMake 的编译器检查都过不了（“is not able to compile a simple test program”），整个工程加载失败，到处是红线。
  - 设置 → 构建、执行、部署 → 工具链，`+` 加 WSL（Ubuntu 26.04，gcc 15.2、cmake 4.2.3、make、gdb 都装了）。不要把它挪到第一个：STM32 工程用的是排第一的默认工具链。再到「CMake」里把 Debug 配置的工具链选成 WSL。CMake 报缓存是别的编译器 / 别的路径建的，就点「工具 → CMake → 重置缓存并重新加载项目」。
  - WSL 里只用来看代码、编一下看报错（Ctrl+F9 编的是 x86 程序，不拿来跑），结果以板子上的 `cmake --build` 和运行为准。两边 glibc 不一样：WSL 是 2.43，`B921600` 就等于 921600，`cfsetospeed(921600)` 也成功；板子是 2.39，`B921600` = 4103，`cfsetospeed(921600)` 返回 -1（EINVAL）。gcc 也不一样（WSL 15 默认 gnu23，板子 13 默认 gnu17），CMake 里定成 C17。`CMAKE_C_STANDARD 17` 实际给的是 `-std=gnu17`（`CMAKE_C_EXTENSIONS` 默认开，flags.make 里能看到）；手动用 `-std=c17` 编，`clock_gettime`、`cfmakeraw`、`CRTSCTS`、`cfsetspeed` 全报未声明：严格 ISO 模式下 glibc 不给 POSIX / BSD 扩展。所以不要加 `CMAKE_C_EXTENSIONS OFF`，要加就同时定义 `_DEFAULT_SOURCE`；在 WSL 里手动编也用 `-std=gnu17`。
- 写完的代码要提交、`git push -f board HEAD:main` 以后才会出现在板子上（见下面「每次改完」）。
- 直接在 main 上做，不开分支（原来定的 `pi-bridge` 分支不用了）：本机各个对话共用这一个工作区，这里切到别的分支，别的对话开工时也在那个分支上，提交会落到那里。Pi_Bridge 是新目录，别的工程都不编它，没验收的代码放 main 上不影响别人，验没验收看这份笔记。别的对话推 GitHub（origin）时 Pi_Bridge 会一起上去。

第 0 步搭好的（换电脑、板子重刷系统时照这个重搭）：

- 电脑 `~/.ssh/config` 加别名。板子 IP 是手机热点 DHCP 分的（`ip addr` 里带 `dynamic`），会变，所以用名字不用 IP；名字用短名 `k1`，不用 `k1.local`（原因见下）：

  ```
  Host k1
    HostName k1
    HostKeyAlias k1.local
    User feixue
  ```

  主机密钥按 `k1.local` 记着：第一次连要认主机密钥，agent 的 BatchMode 答不了这个提示，所以第一次我自己在 PowerShell 里 `ssh k1` 连了一次（那时 HostName 还是 k1.local），指纹对上 `SHA256:xRq1Kz6mB4h33TnhSATwddwN218klBhlj5SLMCbe/rw` 输 yes。`HostKeyAlias k1.local` 让短名也按这条核对，不用再认一次。PowerShell 用的是 Windows 的 OpenSSH，git 推送用的是 Git 自带的 ssh，两个读同一份 `C:\Users\Lenovo\.ssh\config` 和 `known_hosts`，认一次两边都能用。

  为什么用短名（2026-12-08 实测）：HostName 写 `k1.local` 时，`ssh k1` 每次 33~34 s 才连上（两个 ssh 一样），时间全花在解析上。Windows 先问 DNS，手机热点的 DNS（10.224.43.153）不回答 k1.local，问一次 11 s 超时，等完才走 mDNS；代理网卡 Bettbox 的 DNS（198.18.0.1）0.3 s 就回“不存在”，不是它拖的。在 PowerShell 里敲 `ssh -t k1 …` 前 30 多秒什么都不显示，看着像卡死。不带点的短名 Windows 不去等 DNS，直接在局域网里问：解析第一次 2.7 s，之后有缓存。改成短名以后 `ssh k1` 第一次 3.3 s、之后 0.6 s 左右，`git ls-remote board` 0.65 s，和直接用 IP 一样。

  板子上不写死 IP：热点的网段是手机定的（10.224.43.0/24，手机自己是 .153），换了网段，写死 IP 的板子就上不了网，只能接屏幕或网线去改；DHCP 下 12-07、12-08 两天都是 10.224.43.12；12-18 换到小主机的 FeixueAP，网段变成 10.42.0.0/24，板子 10.42.0.131。急用时也可以直接用 IP：`ssh -o HostKeyAlias=k1.local feixue@10.42.0.131`（known_hosts 里没有这个 IP，借 k1.local 那条核主机密钥）；config 里的 `Host 10.224.43.12` 是手机热点时的，现在用不上。
- 板子上建空仓库，允许推送时直接更新工作区：

  ```
  git init -b main ~/RM_Infantry
  git -C ~/RM_Infantry config receive.denyCurrentBranch updateInstead
  ```

- 电脑上 `git remote add board k1:RM_Infantry`，第一次 `git push board HEAD:main` 把整个历史推过去（`.git` 约 52 MB，热点上 13 s）。往空仓库推也直接检出了工作区，不用 `reset --hard`。

每次改完（agent 照这个做）：

1. 电脑上改，`git commit`。我自己写的部分我直接在电脑上改文件，agent 负责提交、推、编译、运行、看报错。
2. `git push -f board HEAD:main`：把电脑当前的提交推成板子上的 main，工作区跟着更新。板子上那份只是部署目标，所以可以 `-f`（改了提交、换了分支都能推）。板子工作区有没提交的改动时推送会被拒，说明有人在板子上改了，先查。板子上的 main 是电脑 main 的祖先时（平常都是），不带 `-f` 的 `git push board HEAD:main` 就是快进，效果一样；agent 在自动模式下 `-f` 会被拦（1c 碰到过），就用不带的，真要强推（改了已推过去的提交）时我自己敲。
3. 编译：`ssh k1 "cd ~/RM_Infantry/Wireless/Pi_Bridge && cmake -B build && cmake --build build"`。
4. 运行一律加 `timeout`，防止死循环卡住：`ssh k1 "timeout 10 ~/RM_Infantry/Wireless/Pi_Bridge/build/pi_bridge …"`。
5. 不用 sudo：agent 输不了密码。feixue 在 dialout 组，开串口本来就不用 sudo。要 sudo 的（关 Wi-Fi 省电、`apt install`、systemd 系统服务）写出命令，我自己敲。
6. 板子的登录 shell 是 zsh：通配符匹配不到文件时直接报 `no matches found`，整条命令不执行。多行命令用 `ssh k1 bash -s <<'EOF' … EOF` 交给 bash。
7. ssh 加 `-o BatchMode=yes`：密钥不行直接报错，不会卡在密码提示上。
8. 电脑这边的测试脚本放 `Wireless/Pi_Bridge/tools/`，在电脑上用 Python 跑（电脑有 Python 3.14）。

分工（这个目录是学 Linux C 的主线）：

- 每一步开工前，我先说打算怎么写（文件怎么拆、主循环怎么安排），再动手。
- pi_bridge 的关键逻辑我自己写：串口配置、poll 主循环、拆帧怎么接进来、UDP 收发、转发规则。样板（CMake、命令行参数、打印）可以让 agent 写，但我要说得出关键逻辑、自己设计测试、找出至少一个潜在问题。
- agent 负责讲 Linux 和 STM32 的差异、看编译报错、查越界和边界情况。电脑上的测试脚本和 RM-Link（Electron）的改动不是主线，agent 可以直接写，我审。
- 代码先给最小版本，一步只加一点，先跑通再解释。

## 分步

### 第 0 步：开发流程 + 接线

- 按「开发流程」搭好 ssh 别名、板子上的仓库、`board` 远程。建 `Wireless/Pi_Bridge/CMakeLists.txt` 和一个只打一行字的 `main.c`，走一遍「改 → 提交 → 推 → 编 → 跑」。
- CMake：`-Wall -Wextra`；include 路径加 `../Shared/Link`。拆帧要是用 ESP-NOW 那份，源文件加 `../ESP-NOW/main/frame.c`、include 加 `../ESP-NOW/main`（第 1 步定）。根目录 `.gitignore` 已经忽略 `build/`。
- 接线（断电接）：CH340 插 Pi 的 USB-A，另一头接 C 板 J30。J30 线序 `1 RXD(PB7) / 2 TXD(PA9) / 3 GND / 4 5V`：
  - CH340 TX → 1，CH340 RX ← 2，GND ↔ 3；**4（5V）不接**。
  - CH340 模块有 3.3 V / 5 V 跳线的选 3.3 V。
  - C 板照平时那样供电，不从 CH340 取电。
  - CH340 只有一个，插在 Pi 上时电脑就不能用它看串口了。
- 验收：推完板子上是新代码；`cmake --build` 0 警告；`ls -l /dev/ttyUSB0`、`ls /dev/serial/by-id/` 能看到 CH340（`dmesg` 要 sudo，用这两个代替）。

记录（2026-12-07）：

- 电脑 `~/.ssh/config` 加了 `Host k1`（`ssh -G k1` 解析出 k1.local / feixue；12-08 改成短名 k1，见「开发流程」）；`git remote add board k1:RM_Infantry`。
- 板子上 `git init -b main ~/RM_Infantry`、`receive.denyCurrentBranch updateInstead`。板子没装 ninja，有 make，CMake 用 Unix Makefiles。
- 第一次推送：k1.local 的主机密钥还没认，先走旧 IP：`git push 10.224.43.12:RM_Infantry HEAD:main`，约 52 MB、13 s。往空仓库推也直接检出了工作区，不用 `reset --hard`；板子 HEAD 和电脑一样，`git status` 干净，文件是 LF。
- 编译：0 警告（`build/CMakeFiles/pi_bridge.dir/flags.make` 里确认是 `-Wall -Wextra`、`-I…/Shared/Link`），`pc_link.h` 在板子的 gcc 13.2 上直接能编；运行打出 `pi_bridge: PC_LINK_TIMEOUT_MS = 100`。编完板子 `git status` 还是干净的（`build/` 被忽略），以后推送不会因为编译产物被拒。
- 认了 k1 的主机密钥以后，`ssh -o BatchMode=yes k1` 能免密登录。
- CH340 插上是 `/dev/ttyUSB0`（`crw-rw---- root dialout`），by-id 名 `usb-1a86_USB_Serial-if00-port0`，USB 全速 12M。ModemManager 开着，`mmcli -L` 没把它当 modem；brltty 没开。
- 读原始字节：`stty -F /dev/ttyUSB0 921600 raw -echo` 后 `timeout 3 cat /dev/ttyUSB0`。`-echo` 不能漏：tty 默认把收到的字节回显，会从 TX 发回 C 板。
  - 第一次 3 s 0 字节，原因是 C 板烧错了固件。当时 Pi 这边查过：读完波特率还是 921600；插上 3 分钟后读的，ModemManager 早探测完了，也没占这个口。波特率不对也会收到乱码，0 字节就是 CH340 的 RX 脚上没有跳变，以后再碰到先查 C 板在不在发、TX / RX 接反没有。
  - 重烧以后 3 s 收到 1740 B，正好 60 帧 × 29 B：每帧 `a5 14 00` 开头、cmd 是 `01 02`（CAR_STATUS），帧之间没有多余字节，60 帧 seq 连续。C 板 → Pi 在 921600 下通了；Pi → C 板第 1 步发心跳时验。C 板重烧的是当时 main 上编的 Gimbal_test_RS05（Gimbal_test_RS05、Shared 和 fce611a 一样），带 12-07 改的 pc_link.c 拆帧，所以第 1 步的心跳往返也是新拆帧第一次在板子上收帧：往返不通时，C 板的拆帧也要怀疑。
- 第二次推送经 `board`（k1）：`git push -f board HEAD:main` 快进到新提交，板子工作区跟着更新、`git status` 干净；再按「每次改完」第 3、4 条的命令编译、运行，照样打出那一行。日常流程走通了（非快进的强推还没碰到过）。

### 第 1 步：串口这半边——读 C 板的帧，测心跳往返

不接 Wi-Fi、不接 RM-Link，只用 Pi 和 C 板，验证 921600 下两个方向都通，把 poll 主循环搭起来。

- `serial_open(dev, baud)`：沿用 gimbal_comm 的写法（open + `cfmakeraw` + `tcsetattr` + `tcflush`），波特率从参数来（921600 → `B921600`）。读之前 poll 已经说有数据了，VMIN / VTIME 该怎么设要想一下。
- 拆帧直接编 `Wireless/ESP-NOW/main/frame.c`（定了，CMake 已加）：`Frame_RxByte` 收齐一帧返回帧长、`Frame_Get` 取帧、`Frame_Pack` 打包，只依赖 `string.h`。ESP32 桥就用它，规则和 C 板 `pc_link.c` 一样，电脑上对过 PROTOCOL.md 的向量，也和旧版喂过几亿字节的随机流。Pi 做的事和 ESP32 桥一样，拆帧只存一份。“不看参考重写拆帧”另外当练习做，不进仓库。板子的 gcc 13.2 加 `-Wall -Wextra` 编它 0 警告。
  - frame.c 的状态是 static 全局，只能拆一路字节流。这里只有串口要拆（UDP 那边一个包就是一帧），够用。
- 主循环：`poll` 等串口 fd，超时算到下一个定时点（`clock_gettime(CLOCK_MONOTONIC)`，相当于 STM32 的 `HAL_GetTick`）。
  - 每 200 ms 打包一个心跳（`PC_LINK_CMD_HEARTBEAT`，src 0）写串口；收到 src 2 的心跳算往返时间。
  - 每秒打一行：收了多少字节、拆出几帧（CAR_STATUS、心跳各几帧）、最新 CAR_STATUS 的 mode / flags / 云台角。
- 不发控制帧，尤其不带 ENABLE：验证链路用不着，电机上着电时云台会动。
- 验收（C 板现在的固件：不开上位机也每 50 ms 发一帧 29 B 的 CAR_STATUS；每个控制周期都会回心跳）：
  - 每秒约 20 帧 CAR_STATUS + 5 帧心跳回复，字节数和帧数对得上（20 × 29 + 5 × 15 = 655 B/s）。字节多出来，说明有拆不出帧的东西（波特率、接线）。
  - 心跳往返时间有数：C 板约 1 ms 一个周期，加上 CH340 的 USB 延迟，应该在几毫秒。跑 1 分钟不断档，往返时间记下来，第 3 步当基准。
  - 可选：发 ESTOP active=1 → 收到 0x0407 ACK，CAR_STATUS 的 flags 带 ESTOP；再发 active=0 解开。
  - 拔 CH340、C 板断电时 poll / read 返回什么、程序怎么表现，记下来。
- 学的：termios 的波特率常量、poll、单调时钟、`write` 没写完（返回值小于长度）、小端 + packed 结构体 memcpy。

架构和分步（2026-12-07 定）：

- 文件：
  - `serial.h` / `serial.c`：`int serial_open(const char *dev, uint32_t baud)`，配成 raw、8N1、无流控，清掉打开前的旧字节；read 没数据时立刻返回（等数据靠 poll）。失败打印原因，返回 -1。第 2 步的 UDP 照这样另开 `udp.c` / `udp.h`。
  - `main.c`：参数 → `serial_open` → `run(fd)`。`run` 就是主循环，只在串口出错或挂断时返回（打印原因，`main` 返回 1，第 6 步 systemd 按 on-failure 重启）。
  - `../ESP-NOW/main/frame.c`：不改，CMake 直接编。
- 谁写：
  - 我写：`serial_open`、`now_ms()`、`run()`；1b 起 `on_frame()`；1c 起 `send_heartbeat()`。
  - agent 写：CMake、`main()` 的参数、`print_stats()`（打一行、计数清零），每一小步要打的东西由它加。
- `run(fd)` 的安排：

  ```
  next_print = now + 1 s            （1c 起加 next_hb = now + 200 ms）
  循环：
      now = now_ms()
      到点的先做：心跳（1c 起）、print_stats；做完 next = now + 周期
      poll(串口 POLLIN，超时 = 最近的定时点 - now)
      poll 出错 → 打印原因，返回（第 6 步装了信号处理以后，EINTR 要 continue）
      revents 有任何一位（不只看 POLLIN）→ read 一块：
          > 0 → rx_bytes += n → 逐字节喂 Frame_RxByte，返回非 0 就 on_frame(Frame_Get(), 帧长)
          0 → 挂断，打印，返回；-1 且 EAGAIN → 这次没数据，跳过；其他 -1 → perror，返回
  ```

- 定下来的细节：
  - 时间只有一个 `now_ms()`（`CLOCK_MONOTONIC`，uint64 ms），定时、往返都用它。
  - 下一次 = now + 周期（同 STM32 上的 `last = now`）：每次晚一点点，会慢慢往后漂，这一步无所谓；好处是卡住一阵以后不会连着补发。
  - 先做到点的定时、再算超时：这时两个定时点都在 now 之后，`next - now` 不会减成负数（uint64 减成负数是一个很大的数）。
  - 超时直接用 `next - now`：`now_ms()` 是向下取整的，poll 至少睡够超时才返回，醒来再读时钟一定 ≥ next，不会在到点前醒、接着以超时 0 空转。
  - 没数据时，能把循环叫回开头去判断定时的只有 poll 的超时：写成 −1，C 板断电以后就再也不打印；写成 0，循环空转，占满一个核。pty 上不写数据跑 3.5 s 实测：`next - now` 打 3 行、CPU 0.00 s；−1 打 0 行；0 打 3 行、CPU 3.50 s。
  - 心跳的 timestamp 填 ms（`(uint32_t)now_ms()`），和协议的字段名、RM-Link、C 板的 tick 一样；u32 的 ms 49.7 天回绕一次，无符号相减照样对。往返只有一两 ms，单次读数只有整数（真值 1.6 ms 读成 1 或 2），但发心跳的时刻落在 1 ms 里哪个位置是随机的，读成 1、2 的比例正好是 4 : 6，平均下来还是 1.6，所以看平均值（记 1 分钟的平均），min / max 只有整数（1c 实测这个位置并不随机，几十秒才变，1 分钟的平均不稳，见 1c 上板记录）。RM-Link 的往返也是整数 ms（`performance.now()` 截成整数，平滑后显示整数）。原来打算填 µs 是想看清亚毫秒的抖动，这一步用不着；真要看再换，C 板只把这 4 个字节原样拷回来，填什么都行。
  - `Frame_Get()` 拿到的帧，下次调 `Frame_RxByte` 之前有效：`on_frame` 在喂下一个字节之前处理完。
  - 计数用几个 static 变量，不建结构体（只有一份，也不跨模块）。
  - `main` 里把 stdout 设成行缓冲：`ssh k1 "…"` 跑时 stdout 是管道、全缓冲，被 timeout 杀掉时没写出去的就丢了。
- 分步，每一小步跑通再加下一步：
  - 1a 串口 + poll 骨架：`serial_open`、`now_ms`、`run`（只有 1 s 定时，数 `rx_bytes`）。验：约 580 B/s（只有 CAR_STATUS，20 × 29）。
  - 1b 接拆帧：`on_frame` 按 cmd 分，CAR_STATUS 拷进 `last_status`；每秒那行加成帧字节、CAR_STATUS 帧数、mode / flags / yaw / pitch。验：20 帧/s，成帧字节 ≈ 收到的字节（每秒窗口边上差一帧正常）；转 C 板，角度跟着变。
  - 1c 心跳：200 ms 定时 `send_heartbeat`（`write` 返回值小于帧长就打一行，不补写），src 2 的心跳算往返；每秒那行加心跳帧数、往返 min / max（整数 ms）和平均（一位小数）。验：5 帧/s、655 B/s；跑 1 分钟，往返的平均记下来。（实际写成 100 ms：10 帧/s、730 B/s，见记录）
  - 1d 实测：拔 CH340、C 板断电，记 revents 和 read 的返回值。可选：stdin 也加进 poll，敲键发 ESTOP / 解除（顺便练 poll 等两个 fd，第 2 步要用）。顺便查开串口后第一秒多出来的旧字节（1b 碰到一次多 32 B，见记录）：看 seq 确认是不是开串口前的旧帧。（12-09 做完，没改代码，见记录）
- 写 `serial_open` 时要自己想的：
  - `cfmakeraw` 改了哪些位、没管哪些位，对照 8N1、无流控查一遍。
  - VMIN / VTIME 还是 `O_NONBLOCK`；选完以后 read 返回 0 是什么意思。
  - 波特率：板子上 glibc 2.39 实测，`cfsetspeed` 给 921600 或 `B921600` 都认（`B921600` = 4103）；`cfsetispeed` / `cfsetospeed` 只认 `B921600`，给 921600 返回 -1（EINVAL）。

记录：

- 1a 第一版（2026-12-08，287b962）：板子上 0 警告；跑 10 s 打出 9 行，每行正好 580 B（20 帧 × 29 B），C 板 → pi_bridge 通了。
- 1a 第一版评审出的问题（0954811 改完，结果见下一条）：
  - `run` 开头 `uint64_t wait = next_tick - now_ms()`：已经过了定时点时会减成负数。uint64 没有负数，绕成 2^64 − 1；塞进 poll 的 int 参数只留低 32 位，变成 −1；poll 的超时是负数就无限等。板子上实测 `(int)(uint64_t)(5 − 6)` = −1。有数据时 poll 会被叫醒，看不出来；C 板断电时就卡死。按设计改：每轮先读 now，先做到点的、`next = now + 周期`，再用同一个 now 算超时（`next += 周期` 卡住超过一个周期时还是会减成负数，所以两条要一起用）。
  - read 返回 0 时 `perror` 打出 “read: Success”：errno 只在返回 −1 时才设，0 是挂断，要单独打印。
  - 没处理 POLLERR / POLLHUP / POLLNVAL：这几位不用请求也会报，而且一直在；只来它们、不带 POLLIN 时，不读也不退出，循环空转。
  - `serial_open`：没加 `O_NONBLOCK`（cfmakeraw 设 VMIN=1，read 没数据会一直等，和 serial.h 的约定不符）；`cfsetspeed` 的返回值没查（不认的波特率会悄悄沿用旧的）；`CSTOPB`、`CRTSCTS` 没清，`CLOCAL`、`CREAD` 没设（cfmakeraw 不管这几位，设置会从上一个打开它的程序继承）；没加 `O_NOCTTY`（第 6 步 systemd 下会被挂断的 SIGHUP 直接杀掉，而 systemd 把 SIGHUP 当正常退出，on-failure 不重启）。
  - 小的：`#include <poll.h>` 用尖括号；buf 用 uint8_t（RISC-V 的 char 无符号、x86 有符号，`(char)0xA5 == 0xA5` 板子上是 1、WSL 上是 0，WSL 的 gcc 还报“比较永远为假”）；read 的返回值用 ssize_t 接；poll 返回 −1 且 errno 是 EINTR 时 continue（现在没装信号处理碰不到，第 6 步会碰到）。
- 1a 按评审改完（2026-12-08，0954811）：
  - 板子上 0 警告；921600 跑 10 s 还是 9 行、每行 580 B；给 92160 打出 `cfsetspeed: Invalid argument`、返回 1。
  - 底下那段旧的 `next_tick += 1000` 删了，定时只在循环开头做一处。
  - POLLERR / POLLHUP / POLLNVAL 没单独加判断：改成 revents 有任何一位就 read。串口出了这些事 read 返回 0 或 −1，落进 read 那几个分支；同时还有 POLLIN 时先把剩下的数据读完。O_NONBLOCK 以后 read 多出 −1 + EAGAIN（被别的进程先读走），跳过不退出。
  - pty 上实测（python 开一对 pty）：主端关掉后从端被 hangup（内核 `tty_vhangup`，拔 USB 串口时 usb-serial 调的也是它），从端 revents = 0x19（POLLIN | POLLERR | POLLHUP），read 返回 0；从端关掉后主端 revents = 0x10（只有 POLLHUP），read 返回 −1、EIO，只看 POLLIN 的代码碰到这种就空转。pi_bridge 跑在 pty 从端上，关主端后 1 ms 打出“串口被挂断”、返回 1。1d 拔 CH340 时应该也是 0x19 + read 返回 0，到时实测。
  - EINTR 没加：没装信号处理碰不到，第 6 步加 SIGTERM 处理时一起加。
- 1b 第一版评审出的问题（第一版没提交，改完一起提交成 9a9b99b）：
  - `if (Frame_RxByte(buf[i]) != 0) on_frame(Frame_Get(), Frame_RxByte(buf[i]));`：同一个字节喂了两次。第二次时这帧已经收完、拆帧回到找帧头（frame_pos 清 0），这个字节被当杂字节丢掉，或者碰巧是 0xA5 被当成新帧头，两种都返回 0，所以 on_frame 拿到的长度永远是 0：成帧 0 B、状态 0 帧、角度全 0。`Frame_RxByte` 每调一次就喂一个字节，返回值只能存下来用，和 `if (getchar() != EOF) putchar(getchar());` 是同一种错。碰巧是 0xA5 时，下一帧帧头校验不过，`Frame_Resync` 把真帧头挪回来，不丢帧，所以除了长度是 0 没有别的症状。
  - `uint8_t *data = &frame[7]` 把 const 丢了，GCC 默认就报 `-Wdiscarded-qualifiers`（不靠 -Wall），改成 `const uint8_t *`。`#include "string.h"` 改尖括号。
  - 长度检查第一版就写对了：`frame_len >= FRAME_OVERHEAD + sizeof(PcLink_CarStatus_t)`，拷 `sizeof` 个字节。不查的话 data_len 短了也照拷 20 B，拷进来的是 CRC16 和 frame_buf 里以前长帧的残留（frame_buf 189 B，不越界、不报错，只是悄悄错）；拷的长度要是用 data_len，长了就写穿 last_status、盖掉后面的变量。拷多少由目的地大小定，长度检查只决定拷不拷。用 `>=` 和 C 板 `pc_link.c`、RM-Link `protocol.js` 一致（协议在末尾加字段时照样读对前 20 B）。
  - 为什么拷进 last_status、不存 `Frame_Get()` 的指针（强转成结构体指针也一样）：一帧收完 frame.c 只把 frame_pos 清 0，下一个 0xA5 来时从头覆盖 frame_buf；print_stats 在两次 read 之间跑，那时 frame_buf 可能前半截是新帧、后半截是旧帧（1c 以后还可能是心跳），只有 `Frame_RxByte` 返回非 0 的那一刻是完整校验过的一帧。单线程，on_frame 和 print_stats 不会交错，last_status 不会读到一半（STM32 上中断里拆帧、主循环读才会，要关中断拷或者双缓冲）。
- 1b WSL 上 pty 实测（python 开 pty 冒充 C 板，等 pi_bridge 配好 raw 再写，0.3 s；20 Hz 发 CAR_STATUS，yaw / pitch 每帧变 0.01°；打包先对上 PROTOCOL.md 的心跳向量）：第一版成帧 0 B、状态 0 帧；改完成帧 = 收、每秒 20 帧，打出的角度 = 这一秒最后一帧的。脚本一次性的，没进仓库。
- 1b 上板（2026-12-08，9a9b99b）：板子上 0 警告；接 C 板跑 10 s 打 9 行，每行收 580 B、成帧 580 B、状态 20 帧，mode 0、flags 0x00（没收到控制帧，无力）；yaw 8 s 里从 68.72 慢慢涨到 68.88（约 0.02°/s），pitch 0.50~0.54。
- 1b 转 C 板（同日，终端面板里 `ssh k1 "timeout 40 …"`，跑了约 27 s）：
  - 第一行以外都是收 580 B、成帧 580 B、状态 20 帧。
  - yaw 88.47 → 32.08 → −4.14，一路往下走，共 −92.6°（中间那行 32.08 说明不是逆时针转了 267°），停约 10 s；然后 pitch 到 −27 ~ −35，停约 5 s 后回到 0.5，这期间 yaw 跟着变了约 5°（手转不会正好绕一根轴）。角度跟着动、大小对得上，转 yaw 时 pitch 基本不动，字段位置和 int16 负数都解对了。
  - 方向没核对：这次是随手转的，没按俯视逆时针、抬炮口转，读数的正负说明不了什么。这一步要验的是拆帧和字段，方向归 INS，以前在云台上闭环验过（Gimbal_test_RS05/notes.md 11-11：装在云台上进 IMU 模式稳住了，方向或安装矩阵错了一进去就会一直跑），不用再查。
  - 第一行收 612 B、成帧 609 B、状态 21 帧：比稳态多一帧加 3 个没成帧的字节，共 32 B，正好是 CH340 一个 USB 包（板子 sysfs：bulk IN 的 wMaxPacketSize = 32）。20 Hz 的流在 1 s 的窗口里，连被 tcflush 切掉的半帧算上最多 20 帧，所以有一帧是开串口之前就有的旧数据：tcflush 只清得掉已经进了内核的字节，还在 CH340 芯片里、USB 上的清不掉。猜是串口关着时芯片里攒着的，没验证（要看 seq：旧帧和后面的帧 seq 接不上）。1a 两次、1b 第一次 10 s 的第一行都是 580 B，不是每次都有。放进 1d 查。
- 1c 第一版（2026-12-08，07717a1）：心跳周期写成了 100 ms（原定 200 ms），每秒 10 帧。往返的计算（on_frame 里 src 2 那段）是 agent 写的，原理：
  - 发心跳时把 Pi 自己的 ms（u32）填进 timestamp；C 板不看它，只把这 4 个字节原样拷进 src 2 的回复；拆出回复时再读一次 `now_ms()`，往返 = `(uint32_t)now_ms() - timestamp`。两个时刻都是 Pi 的时钟，不用和 C 板对时。
  - “现在”要在 on_frame 里重新读：run 开头的 now 是 poll 之前读的，poll 睡到回复的字节到了才醒，拿它减会把等的那段漏掉（开头 now = 1000 时发心跳，1003 回复到，算出来是 0）。
  - 两边都是 u32 再减：无符号减法按 2^32 取模，49.7 天回绕也对；拿 u64 的 `now_ms()` 直接减，开机超过 49.7 天以后多出 2^32 的整数倍。板子开机才二十几分钟，这条上板测不出来。
- 1c 第一版评审：
  - on_frame 的心跳分支（写往返时一起改了）：`hb_frames++` 原来在 src 判断外面，挪进 src 2 的分支（它是往返的样本数，平均 = 总和 / 它；C 板只回 src 2，现在没差别）；case 末尾漏了 break，落进 default（default 只有 break，所以没出事；后面再加 case 就会掉进去）；static 的 `last_hb` 改成分支里的局部变量（只在这里用，print_stats 不打）。run 里还提 `next_tick` 的旧注释跟着改了。
  - send_heartbeat 的几处（bff7f20 改完；上板复测每秒 730 B 全部成帧、心跳 10 帧、往返 2~3 ms，和改前一样）：
    - 缓冲区用的 `FRAME_MAX_DATA_LEN`（180）是 data 段的上限，不是帧长（整帧最长 `FRAME_MAX_LEN` = 189）。心跳 15 B 够用；拿它打 data 满 180 B 的帧会写穿 9 B。用 `FRAME_OVERHEAD + sizeof(PcLink_Heartbeat_t)` 正好。
    - `heartbeat[]` 多拷了一份：`Frame_Pack` 的 data 是 `const void *`，直接传结构体的地址。
    - 变量名 `heartbeat_t`：`_t` 结尾是类型名的约定（POSIX 把 `_t` 结尾的名字留给类型）。
    - `if (fd < 0) return;` 永远不成立（run 只在 serial_open 成功后才调），删了不变。
    - 函数名 `PcLink_SendHeartbeat` 带的是 C 板 pc_link.c 的前缀：Pi 没编 pc_link.c，不冲突，但读的人会去那里找；main.c 里别的函数都是 on_frame 这种小写。
    - run 里 `next_wait` 的注释说它是 poll 的超时，其实它是时刻，超时是 `next_wait - now`。
    - 周期留 100 ms，不改回 200 ms：C 板 1 ms 一个周期、每个周期最多回一个，100 ms 没问题，样本多一倍。
  - 写对的：两个定时点都先做完再取近的那个算超时，超时在 1~100 ms；write 的 −1 和没写完分开判断，−1 不会被“小于帧长”漏掉。
- 1c 上板（2026-12-08，07717a1；C 板还是 12-07 夜里烧的那版）：
  - 10 s、61 s 各跑一次。每秒收 730 B（20 × 29 + 10 × 15），全部成帧；状态 20 帧、心跳回复 10 帧，第一秒 9 帧（第一个心跳在 100 ms 才发）。61 s 共 609 帧回复，发出去的一个没丢。Pi → C 板 921600 通了；C 板 12-07 改的拆帧第一次在板子上收帧，也对了（只收过干净的心跳帧，噪声、重同步只在电脑上验过）。
  - 往返 1~4 ms，61 s 609 个样本平均 2.75 ms，第 3 步拿它当串口这一段的基准。
  - 每秒的平均常常几十秒停在一个值上：61 s 里有连续 31 s 都是 3.0、连续 7 s 都是 2.0，还有 1 s 是 1.0，不是 2、3 随机混着出。上面「定下来的细节」里说发心跳的时刻落在 1 ms 里的位置是随机的，不对。猜的原因（没验证）：poll 的超时从调用那一刻起算，醒来的时刻带着上次调用时不足 1 ms 的那部分；上次调用多半是被 C 板 50 ms 一帧的 CAR_STATUS 叫醒之后，所以发心跳的时刻跟着 C 板的节拍走，和 C 板 1 ms 周期的相对位置只随两边晶振的差慢慢漂。单跑 1 分钟的平均可能偏几百 µs，要比较就跑久一点或多跑几次。
- 1d（2026-12-09）：没改代码，用 strace（6.8）看 pi_bridge 的系统调用。用 strace 要注意的：
  - riscv64 和 arm64 一样用内核的通用系统调用表，没有 `poll`、`open`，只有 `ppoll`、`openat`；glibc 的 `poll()` 底下调的是 `ppoll`。写 `-e trace=poll` 直接报 `invalid system call`。
  - `-xx` 把所有字符串都打成 `\xNN`，路径也是，grep `ttyUSB0` 找不到 openat 那行。
  - 行短时 strace 在 `= 返回值` 前补空格对齐（`read(3, "", 100)      = 0`），脚本按 `) = ` 切会漏掉这些行。
  - 跟踪 openat、ioctl 时，open 到 tcflush 在 strace 底下要 6 ms，时序跟着变了。不想改变时序就加 `-f --seccomp-bpf`：只有跟踪的系统调用停下来，别的照常跑。
  - `timeout N strace … pi_bridge …`：timeout 杀 strace 时，strace 把信号转给它自己启动的 pi_bridge，不会留下没人管的进程（每次跑完 `pgrep` 查过）。
- 1d 开串口时的旧字节（1b 第一秒多出 32 B 的来源）：
  - 板子上用 Python 打开串口、不 tcflush、马上读：7 次都是一打开（open 返回后 0.13 ms 内）就有 61 B，是两帧完整的 CAR_STATUS 加第三帧的头 3 字节 `a5 14 00`，seq 和后面的新帧接不上。例：上一次关串口前最后读到 seq 0xf3，这次的旧帧是 0xf4、0xf5，第一帧新的是 0x08（中间约 1 s，正好 20 帧）。
  - 所以旧字节存在 CH340 芯片里：串口关着时，芯片留着关之后最先收到的 61 B，再来的丢掉；下次打开立刻交给主机。61 B 推测是两个 USB 包（bulk IN 一包最多 32 B）：一帧 29 B 收完后线上空闲 50 ms，单独成一个短包；下一帧加再下一帧的头 3 字节凑满 32 B。1b 多出来的 32 B（一帧 + 3 个拆不出帧的字节）和第二个包对得上。
  - pi_bridge 打开后的 tcflush 只清得掉已经进了内核的：旧数据和它几乎同时到，先到的被清掉，晚到的留下。今天 pi_bridge 跑了 41 次（40 次在 strace 底下，其中 30 次 `-f --seccomp-bpf` 只跟踪 read），第一秒都是 715 B，一次没碰到，说明多半来得及清掉；1b 那次是第二个包晚到了。
  - 不改：接成桥后刚启动时多半还没有 UDP 对端，这帧直接丢；就算转出去，RM-Link 也只显示一帧旧状态，50 ms 后被新帧盖掉。1c 的往返统计最多多一个很大的样本（旧心跳回复里是上一次运行的时间戳）。真要清干净，可以 tcflush 后等几 ms 再 flush 一次（没试）。
  - 顺带：open 后 TCGETS 读出来的已经是上一次留下的 raw 921600（`c_cflag=B921600|CS8|CREAD|HUPCL|CLOCAL`、c_iflag 全清），termios 在两次打开之间保留，和 serial.c 的注释一致。
- 1d C 板断电 / 上电、拔 CH340（同日，终端面板里 `ssh -t k1 bash /tmp/1d_test.sh`：后台 strace 记 ppoll / read / write，前台按时间打黄色提示，5 s 后断 C 板电、再 10 s 上电、再 12 s 拔 CH340，退出后提示插回、看设备名；脚本在板子的 /tmp，重启就没了）：
  - C 板断电：程序不退出（CH340 还插在 Pi 上，没有挂断）。没电的 15.6 s 里，除了下面那个 0x00，ppoll 都是超时返回 0；心跳照写，write 全部返回 15（CH340 只管往 TX 发）。每秒那行收 0 B、往返 `--`。
  - 断电那一下读到 1 个 0x00（`read(3, "\x00", 100) = 1`，在最后一帧之后约 100 ms）：C 板没电，TX 线从高往低掉，CH340 把下降沿当起始位，后面全是低，收成 0x00（停止位也是低，算帧错误 / break）。c_iflag 全清时，驱动标没标错误读出来都是 0x00。它前 2.4 ms Pi 刚发了一帧心跳，之后 150 多帧心跳没再引出字节；是巧合，还是心跳在相邻那根线上的跳变把正往下掉的 TX 线推过了阈值，只碰到一次，说不准。拆帧当杂字节丢掉，不影响。
  - C 板上电：不用重开程序，自己恢复。第一秒收 44 B 全部成帧（C 板 seq 从 0 重来，第一帧是回 Pi 的心跳），之后每秒 730 B；上电没有杂字节。重启后 CAR_STATUS 的 yaw、pitch 一直 0.00：INS 要先加热到 40 ℃（只插 USB 时等 `INS_HEAT_TIMEOUT_MS` 120 s）再标定 5000 个样本才解算，之前是 `gimbal_imu` 的初值 0，正常。
  - 拔 CH340（拔 Pi 上那头的 USB）：最后一次 ppoll 返回 1，revents = `POLLIN|POLLERR|POLLHUP`（0x19），`read(3, "", 100) = 0`，打“串口被挂断”、退出码 1，读到 0 后约 5 ms 进程结束。和 1a 在 pty 上测的一样（usb-serial 拔线时调 `tty_vhangup`，之后 poll 一直报这几位、read 返回 0）。拔之前最后一帧心跳 write 返回 15，没碰上 EIO / ENODEV（只有拔的那一刻正好在发心跳才会碰到）。
  - 插回去还是 `/dev/ttyUSB0`，by-id 名不变。程序要是不退出、一直拿着旧 fd，内核不释放 ttyUSB0 这个号，插回来会变成 ttyUSB1（没实测）。所以挂断就退出、第 6 步交给 systemd 重启是对的，重启后按 by-id 打开。
- 1d 碰到的信号：打开终端面板时窗口尺寸变了，`ssh -t` 的 pty 给前台进程组发 SIGWINCH。strace 里是 `ppoll(…) = ? ERESTARTNOHAND`，接着内核用剩下的 4.3 ms 自己重新发起 ppoll，程序看不到 EINTR：SIGWINCH 默认忽略，没装处理函数时内核自动重启。第 6 步装了 SIGTERM 处理函数以后不一样：poll / ppoll 被处理函数打断，加 SA_RESTART 也不重启，一定返回 −1、errno 是 EINTR（signal(7)），那时 EINTR 要 continue。
- 1d 可选的 stdin 发急停没做：第 3 步这段要删（Pi 不生成帧）；poll 等两个 fd，第 2 步加 UDP 时会练到；急停走全程在第 5 步用 RM-Link 测。

### 第 2 步：UDP 这半边——Pi ⇄ 电脑互发，量 Wi-Fi 延迟

串口那半边不动，主循环里加一个 UDP socket。先单独把 Wi-Fi 这一段量清楚：会不会丢包、延迟会不会偶尔超过 100 ms（C 板的超时）。

- Pi：`socket(AF_INET, SOCK_DGRAM)`，`bind` 固定端口（这一步定端口号，RM-Link 的默认值跟它一样），加进 poll；收到包记下对方地址（`recvfrom` 填的 `sockaddr_in`），原样回过去。回环只是这一步临时用，第 3 步换成转发。
- 电脑：`tools/udp_probe.py`（agent 可以直接写）：50 Hz 发带序号、时间戳的包，收回环，统计丢包、往返时间中位数 / 最大值、超过 50 ms 和 100 ms 的次数。主机名默认短名 `k1`（`k1.local` 在手机热点下要解析 30 多秒，见「开发流程」）。
- 先用现在的设置跑 1 分钟以上，记结果。板子的 NetworkManager 开着 Wi-Fi 省电（`/etc/NetworkManager/conf.d/default-wifi-powersave-on.conf`：`wifi.powersave = 3`），网卡驱动是 Realtek `8852bs`，省电实际生不生效不知道。有尖峰就关掉省电再测一次（要 sudo，我自己敲）：

  ```
  sudo nmcli connection modify "vivo X200s" 802-11-wireless.powersave 2
  sudo nmcli connection up "vivo X200s"
  ```

  只改这个热点的连接配置。第二条会让 Wi-Fi 重连，SSH 会断一下。
- 收不到回包时先查：Windows 防火墙（第一次可能弹提示；热点多半被认成“公用网络”，要允许公用）；电脑上的代理（Bettbox）开着 TUN 的话先关掉试一次；`k1` 解析不了就先用 IP。
- 学的：`socket` / `bind` / `recvfrom` / `sendto`、`sockaddr_in`、`htons` 字节序、UDP 的包边界（一次 `recvfrom` 拿一个包）。
- 验收：1 分钟约 3000 个包，丢包是 0 或接近 0；往返时间的中位数、最大值记在这里；定下要不要关省电。
架构和分步（2026-12-10 定）：

- 文件：
  - `udp.h` / `udp.c`：`int udp_open(uint16_t port)`，绑在本机所有地址的 port 上，等数据靠 poll；失败打印原因，返回 -1。和 `serial_open` 一个样子。
  - `main.c`：参数 `<串口> <波特率> <UDP 端口>` → `serial_open` → `udp_open` → `run(serial_fd, udp_fd)`。
- 谁写：
  - 我写：`udp.h` / `udp.c`；`run` 里 UDP 那段：poll 两个 fd，串口那段不动；UDP 可读就 recvfrom，原样 sendto 回去，`udp_rx_pkts`、`udp_tx_pkts` 加一。
  - agent 写：CMake 加 udp.c、main 的第三个参数（1~65535，WSL 上用桩试过 0、-1、65536、abc、空串都挡住）、print_stats 每秒那行加 `UDP 收 / 发 N 包`（12-10 加好了）。
- 回环只这一步用，第 3 步换成转发；第 1 步 Pi 自己发的心跳也还留着，第 3 步一起删。
- 分步：
  - 2a 最小回环。验：C 板接着，每秒那行串口照旧 730 B、心跳往返照旧；电脑 `udp_probe.py` 50 Hz 60 s，0 丢，每秒 UDP 收 50 发 50；往返中位和 udp_echo 那次比（10 ms，那次每包经 ssh 打一行，pi_bridge 一秒才一行）。
  - 2b 边界：端口被占（udp_echo 还占着 9000 时跑一次 pi_bridge，看 bind 报什么，再关掉 udp_echo）；0 字节的包；比缓冲区大的包。udp_probe.py 要加发这些包的选项，agent 加（后来用临时 python 发了几个包就够了，没加）。

- 写 pi_bridge 的 UDP 时要自己想的（udp_echo 是阻塞的单 fd 循环，搬进 poll 主循环要变的地方）：
  - poll 说可读以后 recvfrom 还会不会阻塞；要不要像串口一样 O_NONBLOCK（`socket` 的 type 可以直接或上 `SOCK_NONBLOCK`）。板子上 `man 2 poll` 的 BUGS 一节（指到 select(2) 的 BUGS）。
  - recvfrom 返回 0 是什么意思：UDP 允许 0 字节的包，和串口 read 返回 0（挂断）不是一回事。板子上 `man 2 recv`。
  - recvfrom 的地址长度（`socklen_t`）是传入传出的：调用前填缓冲区大小，返回时改成实际长度，每次调用前都要重新设成 `sizeof`。udp_echo 里声明在循环里面，是对的。
  - 一次 POLLIN 读一个包，还是读到 EAGAIN 为止。
  - sendto 失败（比如 Wi-Fi 断了）该不该退出：串口出错是退出、交给第 6 步的 systemd 重启，Wi-Fi 断了退出重启没用。
  - 每包 printf 换成每秒一行的计数：每包打一行会经 ssh 回电脑，也占 Wi-Fi。
  - 收包缓冲区多大：第 3 步要按包长丢包（超过 189 B），缓冲区要比最长的帧大，不然长包被截短也看不出来。

记录（2026-12-10）：

- 对端：自己练手写的 `~/study/udp/udp_echo.c`（板子的 study 目录，不进仓库）：`socket(AF_INET, SOCK_DGRAM)`，bind `INADDR_ANY:9000`，阻塞 `recvfrom` → 每包 printf 一行 → 原样 `sendto` 回发件人。在电脑连过去的 ssh 会话里前台跑，所以每个回包同时还有一段 ssh 输出走同一个 Wi-Fi，下面的数据都是这个条件。
- 电脑直接 ping Pi（Windows 自带 ping，1 s 一个，100 个）：0 丢，往返最小 3、平均 6、最大 39 ms。1 s 一个太稀，下面那种几秒长的卡顿碰不碰得上看运气，只能粗看。
- 电脑到 Pi 的 UDP 源地址是 WLAN 的 10.224.43.96，没走 Bettbox 的 TUN；Windows 防火墙没拦回包。Pi 也 ping 得通电脑。
- `tools/udp_probe.py`（agent 写）：单线程 select，按绝对时刻发 12 B 的包（序号 + 发出时刻），回来算往返；每秒一行（钟点、发、收、往返中位 / 最大、相邻回包最大间隔），结束打总结（丢、重复、端口不可达，往返最小 / 中位 / 最大，超过 50 / 100 ms 的个数，相邻回包最大间隔和超过 100 ms 的次数）。默认 `k1:9000`、50 Hz、60 s。
  - Windows 上 select 的超时默认按 15.6 ms 的系统时钟取整：本机实测要 20 ms 实际 31 ms、要 5 ms 实际 15.4 ms；`timeBeginPeriod(1)` 以后是 20.6、5.1 ms。`time.sleep` 不受影响（5 ms 实际 5.4 ms）。脚本开头调了 `timeBeginPeriod(1)`。
  - Windows 的 UDP socket 收到 ICMP 端口不可达（对端端口没人收）以后，下一次 recv 抛 `ConnectionResetError`（WSAECONNRESET），脚本数下来、第一次打提示（本机 127.0.0.1 上试过）。第 4 步 RM-Link 要测的“Pi 程序没开时会不会报错”就是这件事。
- 第一次（11:47:43 起，50 Hz 60 s）：发 3000 收 3000，0 丢 0 重复；往返最小 4.4、中位 10.3、最大 107.7 ms，超过 50 ms 43 个、超过 100 ms 2 个；相邻回包最大间隔 117.3 ms，超过 100 ms 7 次。平常每秒往返最大 11~14 ms、回包间隔最大 22~24 ms；乱的是第 23~26 s、第 30~35 s 两段（约 11:48:05~09、11:48:12~18）：前一段每秒中位升到 25 ms，后一段中位照常 10 ms、每秒最大 90~108 ms。
- 第二次（11:52:01 起，50 Hz 120 s），同时量两段单跳，按钟点对齐：
  - Pi → 手机（网关 10.224.43.153）：`ping -D -i 0.02`（不用 root 也能 20 ms 一个），发 6211 收 6209，平均 2.8 ms，最大 234.9 ms。
  - 电脑 → 手机：Windows 自带 ping 一秒才一个，用临时脚本调 `IcmpSendEcho`（不要管理员）50 Hz ping，每秒一行最大往返，平常 5~6 ms。脚本一次性的，没进仓库。
  - 探针：发 6000 收 6000，0 丢；往返最小 4.0、中位 9.8、最大 289.8 ms，超过 50 ms 45 个、超过 100 ms 13 个；相邻回包最大间隔 302.5 ms，超过 100 ms 8 次。
  - 120 s 里只有 11:53:43~48 这一段乱，三路同时乱：探针每秒最大 89~290 ms，电脑→手机 83~97 ms，Pi→手机 85~235 ms；其余每一秒三路的最大值都在 30 ms 以下。这 3 分钟里 NetworkManager 记的 wlan0 上次扫描（`LastScan`）一直是第一次开始前约 10 s 那次，没变过。
  - 那一段 Pi→手机逐个看：约 0.4 s 停一次，共 13 次，每次 60~100 ms；停住时发出的几个 ping 到停止时一起回来（往返 95、73、49、26 ms，每个差一个发送间隔）。其中一次停了 235 ms，前面还丢了 2 个 ping；这一次电脑→手机同一秒最大只有 96 ms，多出来的约 140 ms 只在 Pi 这一跳上，原因没查。
- 结论：
  - 电脑→手机、Pi→手机两跳同一时刻一起停，公共的只有手机：多半是手机（热点）隔一阵就离开信道几秒（停约 0.1 s、回来约 0.3 s，来回十几次，像在扫描）。不是 Pi 的省电（电脑那一跳和 Pi 无关，也一起停），也不是电脑的后台扫描（Pi 那一跳也停）。
  - 平常（这几段以外）往返中位约 10 ms，比 1 s 一个的 ping 平均 6 ms 高，原因没查。
  - 对 C 板的影响：卡的那几秒里一次停 100 ms 上下，接成桥以后控制帧间隔会超过 100 ms，C 板会进无力几次、再自己恢复。量的 3 分钟里有 3 段（第一次 60 s 里两段、隔 7 s；第二次那段离前面约 5 分半，中间没量），多久来一段还不知道。
  - 省电先不关：数据里看不出是它。235 ms 那次多出来的那部分只在 Pi 这一跳上，要排除它可以关了再测。
- 网络打算换掉手机热点：手机用 USB 网络共享给新买的小主机，小主机开 Wi-Fi 当路由器（AP），电脑、Pi 都连它。电脑 ⇄ Pi 的包只过小主机的无线，不再经过手机的无线；手机只管外网，拔了局域网照样通。手机设置里没找到「WLAN 扫描」，不找了（扫描本来就是猜的，数据只能说明是手机的无线在停）。
  - 小主机（已经买了，还没到手）：二手 J3455 ITX 板 + 4 GB + 128 GB，一个网口、USB 3.0，带无线网卡和两根外置天线。原来刷的飞牛，打算刷 Debian。
  - 无线网卡是 Intel 的：卖家飞牛截图里的 MAC 前缀 CC:3D:82，systemd 的 OUI 库（`/lib/udev/hwdb.d/20-OUI.hwdb`）查是 Intel Corporate；首字节 0xCC 的 bit1 是 0，是出厂地址，不是随机 MAC。在卖家那里连 5 GHz 是 866 Mbps，说明是 2×2 的卡；具体型号不知道。
  - Linux 下 Intel 的卡一般只能在 2.4 GHz 开 AP：5 GHz 信道被网卡标成 no IR（不许主动发射），当客户端能连 5 GHz，当 AP 开不了。打算：到手先 `iw list` 看「Supported interface modes」里有没有 AP、5 GHz 的信道带不带 no IR；5 GHz 开不了就先在 2.4 GHz 信道 6 开起来、三路量 10 分钟（电脑插网线，只有 Pi 那一跳在 2.4 GHz）；2.4 GHz 不够好再加一块 Linux 下能在 5 GHz 开 AP 的网卡（插 USB 的不用拆机，或者换掉里面那块，要先看插槽是 M.2 还是 mini PCIe），型号到时候再查。
  - 2.4 GHz 挤不挤看地方，不看自己连几台：同一信道（和重叠的信道）上听得到的别人的网络、蓝牙、微波炉都抢同一段空中时间，Wi-Fi 发之前先听，信道上有人在发就等。2.4 GHz 互不重叠的只有 1、6、11 三个信道，穿墙又好，宿舍、教学楼里一般能听到很多网络。自己的流量很小（每秒一百来个小包），只占空中时间的百分之几。现在这里 Pi 扫的（`nmcli dev wifi list`）：2.4 GHz 只有 2 个网络（信道 1、11，信号 54%、59%），信道 6 空着；5 GHz 5 个（36、48 是手机热点、149 两个、153）。所以这里开 2.4 GHz 信道 6 多半够用，量了再定；换地方练（实验室、场地）先扫一下。电脑上 `netsh wlan show networks mode=bssid` 只列出了连着的手机热点一个，Windows 缓存的列表不能用。
  - 电脑可以用网线直接插小主机的网口（小主机上网走 USB，网口空着），只剩小主机 → Pi 一跳无线。这样小主机上要把网口和 AP 桥在一起（同一个网段）：`k1` 这种短名的解析靠局域网组播，分成两个网段就过不去了。
  - 小主机要注意（这几条决定它会不会也停）：无线网卡只当 AP，上网走 USB，就别再用它连别的 Wi-Fi，已存的 Wi-Fi 取消自动连接（同一块网卡一边当 AP 一边去扫描、连别的网，就会和手机一样停）；小主机、Pi 上的蓝牙不用就关掉（这类网卡的 Wi-Fi 和蓝牙共用 2.4 GHz 的射频，蓝牙在用时要分时间）；关掉热点“没设备时自动关闭”和系统睡眠。
  - Pi 换网的顺序（Pi 只能经 Wi-Fi 连，弄错了就得接屏幕）：Pi 上只存了「vivo X200s」一个 Wi-Fi；ssh 会话里改网络要 sudo（`nmcli general permissions` 里 `settings.modify.system`、`network-control` 都是 auth）。手机热点先别关；小主机的 AP 起来以后，在 Pi 上 `sudo nmcli device wifi connect "<SSID>" password "<密码>"`（我自己敲），连上了原来的 ssh 会断，电脑也换到小主机的 Wi-Fi 再 `ssh k1`；连不上的话 NM 一般会自己连回手机热点。换完 IP 会变，`~/.ssh/config` 里按 IP 的那个 Host、这份笔记里的 IP 跟着改。
  - 换好以后用同样的三路再量 10 分钟：探针，加上 Pi → 小主机、电脑 → 小主机各 50 Hz ping。
- pi_bridge 里的 UDP 不用等换网络，现在的热点上就能写、能测（开工前先说打算怎么写）。
- 2a 第一版（b0c7347）：`udp_open` 非阻塞 bind；run 里 poll 两个 fd，UDP 可读就 recvfrom、原样 sendto 回去。评审出的问题，必须改的三处我改了，剩下的 agent 改：
  - `poll(pfd, 1, …)`：第二个参数是看数组的前几个，写 1 只看串口。`pfd[1].revents` 初始化成 0 以后 poll 不再碰它，UDP 那段永远进不去，包堆满接收缓冲区后被内核丢掉，电脑那边全丢。改成 2。
  - socket 没设非阻塞。`man 2 poll` 的 BUGS 指到 `man 2 select` 的 BUGS：Linux 上 poll 报可读，接着的读照样可能阻塞，比如包到了、读的时候才核出校验和不对被丢掉（网卡没验过的 UDP 校验和，Linux 推迟到 recvfrom 才算）。阻塞的 socket 会接着等下一个包，整个循环卡住，串口不读、心跳不发。改成 `SOCK_DGRAM | SOCK_NONBLOCK`；recvfrom 返回 −1 且 errno 是 EAGAIN 时回去接着等（我改的时候只加了 SOCK_NONBLOCK，EAGAIN 还是 break 退出，agent 补的）。
  - sendto 失败 break 退出：发送缓冲区满（非阻塞时是 EAGAIN）、Wi-Fi 断开（ENETUNREACH 之类）都是退出重启解决不了的。改成打一行接着跑。我改的时候把 `udp_tx_pkts++` 挪到了 if 外面，发失败也算，agent 挪进成功的分支；照 send_heartbeat 加的“只发了一部分”的判断删了：UDP 的 sendto 整包成功或整包失败，不会只发一部分，那个分支永远走不到。
  - 小的（agent 改）：`udp_open` 打的 "listening on UDP 9000" 写死了端口，删了（`serial_open` 成功也不打）；socket 失败的分支里 `close(-1)` 删了；udp.h 自己 include `<stdint.h>`，udp.c 第一行 include `"udp.h"`（编译器拿定义对照声明，顺带查出头文件能不能单独编），`#include "stdint.h"` 删了；main.c 用的是 `sockaddr_in`（`<netinet/in.h>`）和 `recvfrom` / `sendto`（`<sys/socket.h>`），没用 `htons`，`<arpa/inet.h>` 换成 `<netinet/in.h>`，挪进系统头那组；变量 `b` 删了、`a` 改名 `n`；注释「bind 监听」改了（listen 是 TCP 的，UDP bind 完就能收）；CLion 新建文件自动加的 `Created by` 文件头删了（设置 → 编辑器 → File and Code Templates → Includes 里的 C File Header 模板加的）。
  - 写对的：`socklen_t` 声明在块里，每次调用前都是 sizeof；recvfrom 返回 0 照常回一个 0 字节的包，没当成挂断；一次 POLLIN 只读一个包（poll 是水平触发，还有包会马上再醒）；收到就加、发成功才加；缓冲区 200 B 比最长的帧 189 B 大，第 3 步超长的包读出来至少 190 B，看得出来。
- 2a WSL 上实测（按评审改完的那版；python 开一对 pty 当串口，本机 127.0.0.1 发包）：0 警告；30 个包原样回来；0 字节的包回 0 字节；300 B 的包回 200 B（截到缓冲区大小，recvfrom 不报错，截没截从返回值看不出来）；端口被占时打 `bind: Address already in use`、退出码 1；每秒那行 UDP 收 32 发 32。脚本一次性的，没进仓库。
- 2a 上板（4fc26e7）：
  - 板子上 0 警告。udp_echo 占着 9000 时跑 pi_bridge：打 `bind: Address already in use`，退出码 1（2b 的端口被占）。
  - 一开始 C 板没上电（串口每秒 0 B），先只测 UDP：电脑 `udp_probe.py` 50 Hz 10 s（13:31:41 起），发 500 收 500，0 丢；往返最小 6.4、中位 10.3、最大 18.3 ms。pi_bridge 每秒那行 UDP 收 = 发，中间每秒 49~51（pi_bridge 的秒和电脑发包的节拍没对齐），加起来 500。
  - 正式的 2a（13:34:48 起，C 板接着）：电脑 50 Hz 60 s，发 3000 收 3000，0 丢 0 重复；往返最小 5.4、中位 10.4、最大 103.4 ms，超过 50 ms 38 个、超过 100 ms 2 个；相邻回包最大间隔 123.2 ms，超过 100 ms 11 次，都在第 27~32 s（13:35:14~19）：又是热点的卡顿，那几秒每秒往返最大 89~103 ms，和上午量的一样。
  - 同一次 pi_bridge 跑了 79 s：第 1 秒 715 B、心跳 9 帧（和 1c 一样，第一个心跳 100 ms 时才发），之后每秒 730 B 全部成帧、状态 20 帧、心跳 10 帧，心跳往返 1~4 ms（和 1c 一样）；UDP 共收 3000 发 3000，每一秒收 = 发（49~51，卡顿那几秒 46、54），一行错误都没打。卡顿那几秒串口照旧，单线程的 poll 循环没被 UDP 拖住。
  - 往返中位和 udp_echo 那次一样约 10 ms，所以不是 udp_echo 每包经 ssh 打一行拖慢的；比 ping 的平均 6 ms 高的原因还是没查。
  - 探针的“回包最大间隔”在平常的秒里是 33~35 ms（上午 udp_echo 那两次是 22~24 ms）。那几秒往返最大 12~13 ms、最小 5.4 ms，往返的差撑不出多出来的 14 ms，所以是电脑这边发包偶尔晚了 7 ms 以上。不是 `timeBeginPeriod(1)` 没生效：同样的环境单独测，要 20 ms 的 select，调之前实际 31.5、调之后 20.5 ms。原因没查。（第 3 步写 hb 模式时查到，多半是 Windows 11 节能：从后台起的进程调了 `timeBeginPeriod(1)`，约 3 s 后 select 又按 15.6 ms 取整，20 ms 一个的包就落成 15.6 / 31.2 ms 的间隔，正好对上 33~35 ms；探针已经关掉这项节能，见第 3 步记录。）往返不受影响（发出时刻是发之前那一刻才取的），只影响这一列，卡顿时的间隔也会多算几 ms。
  - 2b 经 Wi-Fi（电脑上临时 python 发）：0 B 的包回 0 B；300 B、2000 B（超过 MTU 1500，分片到 Pi 再拼起来）都回 200 B（缓冲区大小）。第一次 0 B 的没回，是发的时候 pi_bridge 还没起来（ssh 和发包同时开始，pi_bridge 第 1 秒只收到后两个）；它跑着时再发两个 0 B 的，都回了 0 B。
  - 电脑收不到端口不可达：往 Pi 上没人收的 9001 发 3 个包，Pi 的 `/proc/net/snmp` 里 Icmp 的 OutDestUnreachs 涨了 3（Pi 回了 ICMP 端口不可达），电脑这边 recv 只是超时，没有 ConnectionResetError。本机 127.0.0.1 上会抛（见上面 udp_probe 那条），经 Wi-Fi 到 Pi 不抛；原因没查，Windows 防火墙、手机热点都可能把这个 ICMP 挡掉。所以经 Wi-Fi 时 udp_probe 的“端口不可达”一直是 0，Pi 上程序没开看着就是全丢；第 4 步 RM-Link 要测的“Pi 程序没开时会不会报错”，在这台电脑上多半收不到报错。

记录「换网」（2026-12-18）：

- 网络：小主机（主机名 feixue，细节在 `D:\linux\notes.md`）的 Intel 7260 用 NetworkManager 开热点 FeixueAP：只能开 2.4 GHz（5 GHz 信道都是 no IR），现在信道 1；`ipv4.method shared`，网关 10.42.0.1，DHCP 分 10.42.0.x。
  - Pi：10.42.0.131，130 Mbit/s，信号 95。手机热点「vivo X200s」那条连接还在、自动连接开着，FeixueAP 没了会连回去。
  - 电脑：WLAN 10.42.0.231（802.11n、WPA3，RSSI −36 dBm，发送速率 130 Mbps）；同时有线接小主机（192.168.10.2，FeixueLAN）。去 10.42.0.0/24 走 WLAN，所以电脑 ⇄ Pi 还是两跳无线（电脑 → 小主机 → Pi），和手机热点时一样。
- `ssh k1` 0.54 s，短名照样能用，ssh config 不用改。急用 IP：`ssh -o HostKeyAlias=k1.local feixue@10.42.0.131`（known_hosts 里没有这个 IP，借 k1.local 那条核主机密钥）。
- 板子上的仓库还是 12-14 目录整理之前的 9b0fcb2：`git push board HEAD:main` 快进到 939e5b3（12 s），`Wireless/Pi_Bridge` 下 cmake 0 警告。旧路径 `~/RM_Infantry/Pi_Bridge/` 只剩不受 git 管的 build，删了。
- udp_probe（echo，50 Hz 60 s，19:24:45 起）打 Pi 上的 udp_echo（`setsid timeout 90 ~/study/udp/udp_echo > /dev/null 2>&1 < /dev/null &`，每包那行不走 ssh）：
  - 发 3000 收 3000，0 丢 0 重复；往返最小 1.7、中位 2.3、最大 31.4 ms，没有超过 50 ms 的；相邻回包最大间隔 40.5 ms，没有超过 100 ms 的。每秒中位 2.0~3.1 ms。
  - 手机热点时（2a）中位 10.4、最大 103.4 ms，回包间隔超过 100 ms 11 次。2a 时 udp_echo 每包经 ssh 打一行、pi_bridge 不打，中位都是 10 ms 左右，所以降下来的是网络，不是少了那行打印。
  - 60 s 只说明平时：手机热点的卡顿几分钟来一段，60 s 不一定碰得上。长时间的看 3c 的 10 分钟（hb 经 pi_bridge 到 C 板）。原来打算的三路 ping 先不做：没碰到卡顿，用不着分是哪一跳。
- Pi 的系统时间停在 12-10：电脑 12-18 19:19:38 时 Pi 是 12-10 18:40:06，慢 8 天 39 分。`timedatectl`：没同步，timesyncd 在跑，发给 ntp.aliyun.com（203.107.6.88）的包一个回复都没有（Packet count 0），RTC 读出来是 2000-01-01。推测是开机时 timesyncd 把时钟拨到它上次存下的时刻，之后一直没对上；NTP 为什么不通（FeixueAP 下 UDP 123 出不去？）没查。pi_bridge 用 CLOCK_MONOTONIC，不受影响；只是板子上的文件时间、`ping -D` 的时间戳和电脑对不上。

### 第 3 步：接成桥——UDP ⇄ 串口透传

把两半接起来，用电脑上的脚本验证电脑 ⇄ Pi ⇄ C 板全程，先不动 RM-Link。

- 规则（就是两块 ESP32 的做法）：
  - UDP 收到一个包 → 原样写串口，记下对方地址。包长要不要先查（超过 189 B，或者长度和帧头里的 data_len 对不上就丢），开工前定；C 板自己会校验 CRC。
  - 串口字节 → `Frame_RxByte` → 拆出一帧就 `sendto` 最近一次来包的地址；还没来过包就丢，计数。
- 删掉第 1 步 Pi 自己发心跳的代码、第 2 步的回环（原因见「定下来的」）。`on_frame` 里算往返的那段也一起删：接成桥以后 C 板回的心跳带的是电脑的时间戳，拿 Pi 的时钟减没有意义。
- 每秒一行：UDP 收 / 发几个包、这一秒里相邻两个 UDP 包的最大间隔（超过 100 ms，C 板那一下就无力了）、串口收 / 写多少字节、拆出几帧、丢了几个（没对端、长度不对）。CAR_STATUS 的 mode / flags 可以接着打，第 5 步看失控保护用。
- 电脑：`udp_probe.py` 加一种模式：打包 HEARTBEAT（src 0）发给 Pi，收 C 板回的 src 2 心跳算全程往返，顺便数每秒收到几帧 CAR_STATUS。打包先和 PROTOCOL.md 的心跳向量逐字节对一次。（12-10 写好，`--mode hb`，见下面记录）
- 可选的中间一步：CH340 的 TX、RX 短接（不接 C 板），发出去的帧原样回来，只测 Pi 这一段。
- 验收：电脑上 CAR_STATUS 每秒约 20 帧；全程往返 ≈ 第 2 步的 Wi-Fi 往返 + 第 1 步的串口往返；跑 10 分钟，丢弃计数不涨。
- 想清楚的：`write` 没写完、`EINTR`；串口拔了 poll 返回什么、程序该退出还是等（1d 实测：revents 0x19、read 返回 0，退出，见第 1 步记录）；两台电脑同时发会怎样（回包跟着最后一个走）；这个 UDP 端口热点里谁都能发，所以热点要有密码，不在公共网络上开。

架构和分步（2026-12-10 定）：

- 文件：只改 `main.c`，不加新文件。
- 定下来的：
  - UDP → 串口按长度把关：`FRAME_OVERHEAD ≤ n ≤ FRAME_MAX_LEN`（9~189）、`buf[0] == 0xA5`、`n == data_len + 9`（data_len 是 buf[1]、buf[2] 的小端 u16），不满足就丢、计“长度不对”。原因：C 板拆帧时帧头过了 CRC8 就按 data_len 往后收，CRC16 错整段丢掉、不回头重找（`pc_link.c` 的 `PcLink_RxByte`），比帧头说的短的包会把后面那帧真帧一起吃掉；Pi 这边保证一包一帧，坏包只丢它自己。所以一个 UDP 包里拼两帧也会被整包丢掉，电脑那边一定要一次发一帧。
  - 不验 CRC：要验得把 `frame.c` 里 static 的 CRC 函数露出来（ESP-NOW 也编这个文件），C 板本来就验。0xA5：`FRAME_SOF` 原来是 `frame.c` 的私有宏，3a 第一版要用，挪进了 `frame.h`（WSL 的 gcc 编 frame.c，-O0、-O2 挪前挪后的 .o 都逐字节相同，ESP32 不用重烧）；C 板 `pc_link.c` 的 `PC_LINK_SOF` 是另一份，Pi 不编它。
  - 串口 → UDP：拆出一帧就发给最近一次来包的地址；还没来过包就丢，计“没对端”。
  - 删掉：第 1 步的心跳（`send_heartbeat`、`next_send`，poll 的超时只看 `next_print`）、`on_frame` 里算往返那段（`hb_frames`、`rtt_*`）、第 2 步的回环。`on_frame` 里 CAR_STATUS 拷进 `last_status` 那段留着，第 5 步看 mode / flags 用。
- 谁写：
  - 我写：run 里两个方向的转发、对端怎么存、长度检查、上面要删的，以及转发里的计数（串口写的字节、没对端、长度不对）。
  - agent 写（我第一版写完以后再加，免得两边同时改 main.c）：print_stats 改成第 3 步那一行（串口收 / 写字节、成帧字节、状态帧、UDP 收 / 发包、没对端、长度不对、这一秒相邻两个 UDP 包的最大间隔、mode / flags / yaw / pitch）；UDP 那段里量最大间隔的几行。
- 分步：
  - 3a 最小的桥。C 板接着，电脑 `udp_probe.py --mode hb` 跑 60 s。预计电脑：心跳每秒发 50 回 50，状态每秒 20 帧，全程往返中位约 13 ms（第 2 步 Wi-Fi 10.4 + 第 1 步串口 2.75）。Pi 每秒：串口收 1330 B（20 × 29 + 50 × 15）全部成帧，串口写 750 B（50 × 15），UDP 收 50、发 70；探针开之前“没对端”每秒 20。
  - 3b 边界：短包、超长包、帧头坏的包（“长度不对”涨，后面的心跳照回）；两台电脑先后发（回包跟着后一个走）；电脑关了探针以后 Pi 还往旧地址发，`sendto` 报不报错。
  - 3c 跑 10 分钟：丢弃计数不涨，记 UDP 间隔超过 100 ms 的次数（手机热点的卡顿还在）。
  - CH340 的 TX、RX 短接那步跳过：C 板现成接着；短接时回来的是自己发的帧，探针只会都记成“对不上”。
- 写转发时要自己想的：
  - 对端存哪：现在 `peer` 是 UDP 那个块里的局部变量，串口那段也要用；`plen` 要一起存，`sendto` 要用。“还没来过包”能不能不加单独的标志。
  - 转发放 `on_frame` 里还是 run 里：`on_frame` 现在拿不到 `udp_fd` 和对端。
  - `Frame_Get()` 的帧只在下次喂字节之前有效：`sendto` 返回时数据拷进内核了没有。
  - 串口 fd 是非阻塞的：`write` 只写进一部分或 EAGAIN 时，C 板那边会怎样（和短包一样）；正常约 2.3 KB/s，921600 约 92 KB/s，什么时候会碰到。
  - Wi-Fi 断了 `sendto` 每帧都失败，一帧打一行 perror 每秒就是二三十行：打印还是计数。
  - UDP 缓冲区开 200 B 而不是 189 B 的用处：超长的包读出来至少 190 B，看得出来。

记录（2026-12-10）：

- `tools/udp_probe.py` 加了 `--mode hb`（agent 写），默认还是 echo：
  - 发：HEARTBEAT 帧，src 0、state 0。timestamp 填序号：C 板只把它原样回过来、不看内容；发出时刻记在电脑这边，往返不受 1 ms 分辨率的限制，没回、重复也能按序号数。帧头的 seq 是序号的低 8 位，C 板不看。
  - 收：一个 UDP 包当一整帧验（包长 = data_len + 9、两个 CRC 都对），不对算坏包。CAR_STATUS 数帧数。src 2 的心跳按序号算往返；src 0 的（Pi 上回环没删，自己的帧回来了）和序号没发过的（Pi 自己还在发心跳，C 板回给 Pi 的）算“对不上”，这两种都说明 pi_bridge 没改干净。
  - 每秒那行多一列“状态 N 帧”；总结多 CAR_STATUS 总数和平均每秒、对不上的心跳。hb 的总结里“丢”叫“没回”，原因见下一条。
  - 没回的不一定是丢了：C 板每个周期（约 1 ms）`PcLink_DMA_Process` 把新到的字节全拆完，心跳只存最新的 timestamp（`pc_link.c` 收到一个就覆盖前一个），`RobotCmd_SendReplies` 每个周期最多回一个。Wi-Fi 卡顿后几个心跳成串到达时会少回几个；50 Hz 平时一个周期里到不了两个。总结里既有回、又有没回时打一行提示。
  - echo 模式：包不是 12 B 算坏包（原来 unpack 直接抛异常退出，比如 echo 对着接成桥的 pi_bridge，收到 CAR_STATUS 就崩）；别的不变。
  - recv 的缓冲区 64 → 2048 B：Windows 上包比缓冲区大时 recv 直接抛 OSError（WinError 10040），不像 Linux 截短了返回（本机试过：300 B 的包 recv(64) 抛 10040，下一个包照常收）。
- 验证（都在电脑上，脚本一次性的，没进仓库）：
  - 打包：和 PROTOCOL.md 的心跳向量 `A5 06 00 00 12 01 00 78 56 34 12 00 00 83 16` 逐字节一致。RM-Link 的 `protocol.js` 随机打包 4000 帧（心跳、CAR_STATUS 各 2000，seq 和内容随机），打包逐字节一致、拆包一致；每帧每个字节随机改一次（共 88000 次）、截短 1 字节、多 1 字节，全都拆不出来；crc16("123456789") = 0x6F91。
  - 本机假 Pi（python，当接成桥的 pi_bridge + C 板）：src 0 的心跳隔 2 ms 回 src 2，收到过包以后每 50 ms 发一帧 CAR_STATUS；按序号注入没回（每 50 个一个）、同一个回复发两遍、回环、Pi 自己的心跳、CRC16 错、300 B 的包、ACK。
    - hb 10 s：发 500、收 490、没回 10、重复 1、坏包 2、对不上 2，和假 Pi 记的一样；CAR_STATUS 220 帧，平均每秒 20.0；往返中位 3.1 ms（2 ms 加上假 Pi select 的粒度）。
    - echo 10 s 对回环（回归）：0 丢，回包最大间隔每秒 21~22 ms。
    - hb 对着回环（Pi 上回环没删、没接成桥）：收 0，对不上 150。echo 对着接成桥的：坏包 80，不崩。
- 顺带查到 Windows 定时器的事（第一次跑假 Pi 时，往返中位到第 4 s 从 3 ms 跳到 15.6 ms，这么发现的）：
  - 从后台起的进程（agent 的 shell 里起的，没有窗口）调了 `timeBeginPeriod(1)`，select(1 ms) 前 3 s 实际中位 1.2 ms，之后一直是 15.5~15.7 ms。先调 `SetProcessInformation`（ProcessPowerThrottling，ControlMask 置 `PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION`、StateMask 0）再调 `timeBeginPeriod(1)`，10 s 里一直是 1.1~1.3 ms。探针加上了。在 PowerShell 窗口里前台跑会不会这样，没试。
  - 影响的只是发包节奏：50 Hz 的包落到 15.6 ms 的格子上，间隔变成 15.6 / 31.2 ms。往返照样准：等回包靠 socket 可读，包到了 select 马上返回（限制生效那几秒 echo 的往返还是 0.2 ms）。第 2 步的“回包最大间隔 33~35 ms”多半就是这个（见第 2 步记录）。
- 下一步：pi_bridge 的转发（我写）。UDP → 串口要不要查包长，同日定了查长度、不验 CRC，见上面「架构和分步」。

记录「3a」（2026-12-10）：

- 第一版 ab57d58（我写）：对端存成两个 static（`last_received_peer`、`last_received_peer_len`），len 是 0 就是还没来过包，不另加标志；转发放在 run 里（on_frame 拿不到 udp_fd 和对端）；串口拆出一帧先 on_frame 再 sendto；UDP 包过了长度检查才记对端、写串口。
- 评审：
  - 我改的（ab57d58 里已经改过）：长度检查补上 `n == data_len + 9`；还没对端时 sendto 传的 addrlen 是 0，每帧报 EINVAL（WSL 试过），改成 continue。
  - agent 改的（9078fe5）：
    - 上下限各差一：`n > 9`、`n < 189` 把 9 B（data 空）和 189 B（data 180）两种合法帧挡掉了，改成 `n >= FRAME_OVERHEAD`、`n <= FRAME_MAX_LEN`。上限要单独查：只查包长 = data_len + 9 的话，data_len 181~191 的包（190~200 B，比 200 B 的 udp_buf 长、被截短的也算）也能过。
    - write：原来 EAGAIN 不打（照着 read 写的），但 write 的 EAGAIN 是发送缓冲区满、这一帧丢了，要打；只写进去一部分没查（C 板收到半帧会接着往后收，把后面的帧吃掉），现在打一行、不补写。写进去的字节数记进每秒那行。
    - sendto 失败每秒只打第一次 perror，次数在每秒那行。
    - 心跳和往返的残留删干净（`send_heartbeat`、`hb_frames`、`rtt_*`、on_frame 里 HEARTBEAT 那段）；注释“Frame_Pack 里有长度上限”说的不是这里，换掉。
  - 每秒那行（agent 写）：`串口 收 / 写 B  成帧 B  状态 N 帧  UDP 收 / 发 包  最大间隔 ms  没对端  长度不对  发失败  mode  flags`。yaw / pitch 没放，这一步用不到。最大间隔是这一秒里相邻两个 UDP 包的，跨秒的那一对算后一秒；时刻在 recvfrom 之后重新读，run 开头的 now 是 poll 之前读的。
- 本机先测（WSL：pty 当串口，python 假 C 板每 50 ms 发一帧 CAR_STATUS、src 0 的心跳马上回 src 2，拆帧照 PcLink_RxByte；脚本一次性的，没进仓库）：
  - hb 10 s：发 500 回 500；Pi 每秒串口收 1330、写 750 B，UDP 收 50、发 70，探针开之前没对端每秒 20。
  - 另一个端口发 8 个该挡的包（空包、1 B、8 B、SOF 错、短 1 B、长 1 B、data_len 181 的 190 B、帧头写 data_len 191 的 300 B 被截成 200 B）：长度不对 8，串口一个字节没写，对端没换（0.5 s 里这个端口什么都没收到）。
  - 再发 9 B、189 B、长度对但 CRC16 错的 15 B、9 B：串口写 222 B，假 C 板只丢了 CRC16 错的那 15 B，后面的 9 B 照收；之后的帧改发给这个端口。
  - 探针退出以后 Pi 还往它的旧端口发，发失败 0。本机回环上内核一定会回 ICMP 端口不可达，所以至少在 WSL 的内核（6.18）上，没 connect 的 UDP socket 收到 ICMP 也不报错。
- 上板（9078fe5，板上编译 0 警告），电脑 `udp_probe.py --mode hb` 60 s，跑了两次：
  - 两边一起跑的做法：板上 `setsid timeout 80 ./build/pi_bridge /dev/ttyUSB0 921600 9000 > /tmp/bridge_3a.log 2>&1 < /dev/null &`，等日志有了第一行再开探针，跑完把日志取回来。第一次用 bash 的 coproc 在电脑上接 ssh 的输出，coproc 的管道传不进后台子 shell（`Bad file descriptor`），Pi 每秒那行只留下第一行，所以又跑了一次。
  - 第一次：发 3000 回 2999、没回 1，坏包 0、对不上 0；往返 最小 8.2、中位 15.2、最大 41.0 ms；CAR_STATUS 每秒 20.0。
  - 第二次：发 3000 回 2957、没回 43，坏包 0、对不上 0；往返 最小 8.8、中位 15.3、最大 310.8 ms，超过 100 ms 的 11 个；CAR_STATUS 每秒 20.0。
    - Pi 平时每秒：串口收 1315~1345 B 全部成帧（1330 B，有一个心跳回复跨秒就差 15 B）、写 750 B，UDP 收 50、发 69~71，最大间隔 22~35 ms；探针开之前没对端每秒 20；全程长度不对 0、发失败 0。都和预计的一样。
    - 79 行加起来：Pi 收 UDP 3000 包、串口写 3000 个心跳，电脑 → Pi 一个没丢；C 板回 2957 个，Pi 转出 2957 个、电脑收到 2957 个，Pi → 电脑也没丢。没回的 43 个全在连着的 6 s 里：那 6 s Pi 收包的最大间隔每秒 97~119 ms，包是成串到的，C 板只回了 257 个（6 s 共收 300 个），正好少 43 个，就是 C 板一个周期里收齐几个只回一个（见上面「记录（2026-12-10）」）。
    - 那 6 s 是热点卡顿：Pi 收包间隔超过 100 ms 的有 5 秒（每秒只记最大的，次数至少 5）；电脑收回复的间隔最大 315 ms、往返最大 311 ms，比 Pi 这边的 119 ms 长，所以 Pi → 电脑这个方向也卡了，还卡得更久。换成 RM-Link 的控制帧，C 板这 6 s 里会判离线好几次。
    - 探针退出后 Pi 每秒还往电脑的旧端口发 20 帧，17 s 发失败 0。经 Wi-Fi 时电脑不一定回 ICMP（第 2 步反方向 Pi 回的电脑就收不到），这次分不出是电脑没回还是内核不报，3b 在板子自己的回环上看。
  - 同时段 echo（`~/study/udp/udp_echo`，20 s 1000 包 0 丢）：往返中位 10.7 ms，和第 2 步的 10.4 一样。全程中位 15.2 比它多约 4.5 ms，比预计的 13 ms（10.4 + 串口 2.75）多 2 ms 左右；第 1 步 Pi 自己量的串口往返是 1~4 ms，多出来的差在哪没细分。
- 3a 做完。下一步 3b：边界包经 Wi-Fi 在板上再跑一遍（本机测过的那些）、换对端、探针关了以后 sendto 报不报错（板子回环）。

记录「拆文件」（2026-12-10，3a 之后，agent 拆，162551f）：

- 原因：main.c 269 行，run 一个函数 146 行，poll 循环和两个方向的转发写在一起，嵌套很深。
- 现在的文件：
  - `main.c`（106 行）：`now_ms`、参数检查、打开串口和 UDP、`run` 的 poll 循环和每秒定时。哪个 fd 的 revents 不是 0 就调对应的函数，返回 -1 就退出。
  - `bridge.h` / `bridge.c`（184 行）：两个方向的转发、对端、每秒的计数和打印、`on_frame`，变量都是 static。对外三个函数：
    - `int bridge_serial_to_udp(int serial_fd, int udp_fd)`：串口可读时调，读一次，拆出的帧发给对端；串口挂断或出错返回 -1。
    - `int bridge_udp_to_serial(int udp_fd, int serial_fd, uint64_t rx_ms)`：UDP 可读时调，收一个包，过了长度检查就写串口、记对端；recvfrom 出错返回 -1。`rx_ms` 是包到的时刻，run 在 poll 之后读好传进来，bridge.c 不用再有一份 `now_ms`。
    - `void bridge_print_stats(void)`：每秒调一次，打一行、清零（就是原来的 `print_stats`）。
  - `serial.c`、`udp.c`、frame.c 没动；CMake 加了 bridge.c。
- 为什么这么分：
  - 两个方向放一个文件、不按方向拆成两个：对端是 UDP → 串口那边记、串口 → UDP 那边用，放在一个文件里能是 static，不用 extern。
  - 计数在哪儿加就在哪儿打印，不为跨文件传计数建结构体。
  - 原来出错是 break 跳出 run，搬进函数以后跳不出去，改成返回 -1，run 看到 -1 再 break。
  - run 里的调用写成两层 if，不写成 `if ((revents != 0) && (bridge_xxx() < 0))`：有副作用的函数调用不放在 && 右边，读的时候不用去想它到底调没调。
- 只是搬代码：和拆之前的 main.c 按忽略空白 diff，只差 include、break → return -1、rx_ms 改成参数、print_stats 改名和几句注释，搬过去的代码没变。
- 验证：
  - WSL `-O0` / `-O2` 0 警告，WSL 里 CMake 也编过；pty 假 C 板那组复测（hb 10 s、8 个该挡的包、9 / 189 B 边界帧、CRC16 错的帧、换对端），数和拆之前一样。
  - 板上 CMake 0 警告；接 C 板 `udp_probe.py --mode hb` 20 s：发 1000 回 1000，坏包 0、对不上 0，CAR_STATUS 每秒 20.0；Pi 每秒那行和 3a 一样（串口收 1330、写 750 B，UDP 收 50、发 70，长度不对、发失败 0）。往返中位 15.9 ms，比 3a 的 15.2、15.3 高 0.6~0.7 ms；拆文件只是每个包多一层函数调用，解释不了这么多，多半是两次之间 Wi-Fi 的波动。

记录「3b」（2026-12-18）：

- 条件：C 板烧的 Gimbal_test_JM（link 逻辑和 Gimbal_test_RS05 一样：每 50 ms 一帧 CAR_STATUS，只回 src 0 的心跳），CH340 接 J30；pi_bridge 在 939e5b3 上编（转发代码和 162551f 一样）；网络是 FeixueAP。不发控制帧，C 板一直是 mode 0、flags 0x00。
- 电脑上的临时脚本（没进仓库）开两个 UDP 端口 A、B 冒充两台电脑：pi_bridge 按 IP + 端口记对端，同一台电脑的两个端口和两台电脑在它看来一样。打包、拆包 import `tools/udp_probe.py` 里的。边界帧用没定义的命令码 0x00FF：C 板 `PcLink_ProcessFrame` 里没有这个 case，进 default 丢掉，碰不到云台。
  - 阶段 1：A 50 Hz 发 200 个心跳（4 s），第 2 s 时 B 连发 8 个该挡的包（和 3a 本机测的同一组：0、1、8 B，SOF 错、短 1 B、长 1 B 的心跳，data_len 181 的 190 B，帧头写 191 的 300 B）。Pi 那一秒 UDP 收 58、长度不对 8、串口写 750 B（只有 A 的 50 个心跳）；A 的 200 个心跳全回、状态帧没断；B 一包没收到，对端没换。
  - 阶段 2：A 停，B 发 9 B、189 B（cmd 0x00FF）、CRC16 错的心跳（timestamp 1001），隔 100 ms 再发正常心跳（1002）。Pi 那一秒收 4、写 228 B（9 + 189 + 15 + 15）、长度不对 0，四帧都原样转了；C 板只回了 1002：CRC16 错的整帧丢了，189 B 帧以后拆帧也没乱。B 发第一帧后 9 ms 起状态帧改发给 B，2 s 收 40 帧，A 一帧没有。
  - 阶段 3：A 发一个心跳（2001），回复和之后的状态帧回到 A（1.5 s 30 帧），B 收不到了。回包跟着最后一个发来有效包的走。
  - Pi 每秒那行的“最大间隔”在阶段 2、3 那两秒是 1519、1861 ms：A 停发到 B 来包、B 停发到 A 来包的空档。不分对端算，和 C 板看到的控制帧空档是一回事。
- 对端关了以后：A、B 关掉，Pi 每秒照样往 A 的旧端口发 20 帧，发失败 0。这 3 s 里 Pi 的 `/proc/net/snmp` Icmp InDestUnreachs 没涨，电脑没回端口不可达（多半是 Windows 防火墙不回，没查）。加上第 2 步反方向的（Pi 回了、电脑收不到），这台电脑和 Pi 之间经 Wi-Fi 两个方向都收不到 ICMP 端口不可达。
- 板子回环（Pi 上的 python 从 127.0.0.1 发一个心跳给 pi_bridge，收 0.5 s 后关掉端口）：0.5 s 收到 11 帧状态和心跳回复 3001；关掉以后 pi_bridge 每秒照样往这个端口发 20 帧、发失败 0，同一段时间内核给每帧都生成了 ICMP 端口不可达（3 s 里 InDestUnreachs、OutDestUnreachs 各 +60，回环不限速）。
  - 所以板子的内核（6.6）上，没 connect 的 UDP socket 收到 ICMP 错误，sendto 不报错，poll 也不报 POLLERR（报了的话 recvfrom 会返回 ECONNREFUSED，pi_bridge 按出错退出；它一直在跑）。和 WSL 6.18 一样。内核 `__udp4_lib_err`：没开 IP_RECVERR 时只给 connect 过的 socket 记错误。板子上 `man 7 udp` 的 Error handling 一节说没 connect 也会报，和实测不符，以实测为准。
  - pi_bridge 不靠报错判断对端还在不在，对端只看最后来包的，所以这样正好：对端关了不会让 pi_bridge 退出。
- 碰到的坑：`ssh k1 '…; pkill -f build/pi_bridge; …'` 把执行这串命令的 shell 自己也杀了（它的命令行里也有这个字符串），ssh 返回 255、后面的命令没跑。按进程名停：`pkill -x pi_bridge`。
- 3b 做完。

记录「3c」（2026-12-18，条件同 3b）：

- 板上 `setsid timeout 640 …/pi_bridge … > /tmp/bridge_3c.log &`，电脑 `udp_probe.py --mode hb --seconds 600`（19:46:12~19:56:13），每秒那几百行都存进文件，跑完再汇总。
- 电脑：发 30000、回 29953、没回 47（0.16%），坏包 0、对不上 0；往返最小 2.4、中位 5.1、最大 57.5 ms，超过 50 ms 3 个、超过 100 ms 0 个；相邻回包最大间隔 66.9 ms，超过 100 ms 0 次；CAR_STATUS 12020 帧，每秒 20.0。
- Pi：UDP 收 30000（电脑 → Pi 0 丢），串口写 450000 B（30000 个心跳）；全程长度不对 0、发失败 0，探针开着时没对端 0。串口收 800253 B 全部成帧，C 板回的心跳按成帧字节算（(成帧 − 状态 × 29) / 15）正好 29953，和电脑收到的一样，Pi → 电脑也 0 丢。所以没回的 47 个全是 C 板合并了成串到的心跳，不是丢包。
  - 有 17 行“收 ≠ 成帧”，差 ±17 B，下一行补回来，全程收 = 成帧。推测（数字对得上）：C 板把心跳回复（15 B）和状态帧（29 B）一次发出，CH340 按 32 B 一个 USB 包切成 15 + 17，秒的边界落在两个包之间。按每行的“串口收”算心跳个数会被这个取整弄少，要用成帧字节、按全程总数算。
- 卡顿：Pi 每秒的 UDP 最大间隔最大 67 ms，超过 50 ms 的 6 秒，没有超过 100 ms 的。没回的 41 个集中在 19:48:11~14 这 4 s：Pi 收包间隔每秒最大 57~67 ms，包成串到，往返中位升到 10~15 ms、最大 57.5 ms；剩下 6 个分散在 6 秒里各 1 个。是电脑、小主机还是 Pi 哪一跳卡的没分。手机热点那边一次停 100~300 ms，这里最长 67 ms，离 C 板 100 ms 的超时还有 33 ms：这 10 分钟换成 RM-Link 的控制帧，C 板一次都不会判离线。
- 全程往返中位 5.1 ms ≈ 同一天 echo 的 2.3 ms + 第 1 步串口那段的 2.75 ms，加得上。3a 在手机热点上是 15.2 ms 对 echo 10.7 ms，多出 4.5 ms，那次没细分。
- 3c 做完，第 3 步做完。

### 第 4 步：RM-Link 加「UDP → 树莓派」

RM-Link 桌面版能选 UDP，另外两种不变。不是 Linux C 主线，agent 可以写，我审。

- `electron/main.js`：主进程用 `dgram` 开 UDP。连接时主机名只解析一次（`dns.lookup` 走系统解析），之后直接发 IP，不要每个包都解析。主机名默认短名 `ywt-desktop`（短名解析可能要几秒，见「开发流程」），连接时界面上要显示在解析。收到的包经 `webContents.send` 给页面。
- `electron/preload.js`（新文件）：`contextBridge` 暴露 open / send / close / 收包回调。窗口开着 `sandbox: true`，preload 拿不到 dgram 这类 Node 模块，只能用 `contextBridge`、`ipcRenderer`，所以 UDP 只能放主进程。`package.json` 的 `build.files` 是逐个列的，要把 preload.js 加上，不然打出来的 exe 里没有。
- `js/transport.js`：加 `UdpTransport`，接口和 `SerialTransport` 一样（`connect` / `disconnect` / `write` / `onData` / `onClose` / `isOpen` / `name`），`supported()` 看 preload 暴露的对象在不在。收到的字节照样喂 `L.Parser`，`app.js` 的收发逻辑不改。
- `index.html` / `app.js`：下拉框加 `udp`，加主机、端口两个输入框，存进 cfg；网页版里这一项禁用（和不支持 Web Serial 时禁用串口一样）。
- 要测：Pi 程序没开时发包，电脑这边会不会报错（端口不可达）。报错要当成“等待数据”，不要直接断开。
- 验收：第一次 `npm install`（要下 Electron）；`npm test` 照旧过；`npm start` 开发版连 Pi（pi_bridge + C 板），显示在线、往返时间、C 板状态；选串口（ESP32）、模拟车照旧能用。最后 `npm run dist:win` 重新打 exe。
- 文档：`PC/Upper_Computer/README.md` 写这种传输方式；`docs/PROTOCOL.md` 开头的链路图补一句 UDP（1 包 = 1 帧）。

记录（2026-12-24）：

- 做法：`electron/main.js` 用 `dgram` 开一个 connect 过的 socket（只收 Pi 这一个对端的包），`electron/preload.js` 把 open / send / close / onData 交给页面（`window.rmUdp`），`js/transport.js` 的 `UdpTransport` 和串口同一套接口，一次 `write` 发一个包。主机名只在连接时解析一次（IPv4），现在 `ywt-desktop` 解析约 20 ms。网页版里这一项禁用。
- **pi_bridge 没开时电脑这边没有任何报错**：发到没人收的端口（本机回环、经 Wi-Fi 到 Pi 都试了，Electron 45.5.0 里的 Node 24.22.3），socket 的 error 事件和 send 回调都收不到错误。所以 UDP 不会自己断开，只显示“车辆离线”，横幅列出要查什么；pi_bridge 起来以后不用重连。
- 经树莓派没有 LINK_STATUS，选 UDP 时顶栏的 RSSI、丢包两格收起来（不收的话逻辑宽 1536 时胶囊被裁 138 px；串口布局本来就裁 39 px）。
- 本机假 pi_bridge 验过：收到的包全是正好一帧；对面没开 → 开 → 停 → 再开，不用重连就在线；主机名不存在报“连接失败”；模拟车、串口（假串口对象）连接和断开照常。
- 真车（树莓派 5 + CH340 + C 板，不使能，连了约 25 s）：在线，往返界面值 8~14 ms，C 板状态有了（报云台 / 发射电机离线，多半没上 24 V）；20 s 收 497 帧，CRC 错 0。pi_bridge 每秒 UDP 收 55、发 25，长度不对、发失败 0，收包最大间隔 27~50 ms，只有最后一秒 92 ms（脚本那时截了图然后断开，推测是截图卡住页面，没单独验）。第 5 步长时间跑时看有没有超过 100 ms 的。

### 第 5 步：联调 + 失控保护

5a（不接电机，现在就能做）：

- RM-Link（UDP）→ Pi → C 板，不使能：在线、往返时间、云台角正常。往返时间和 ESP-NOW 那条比一下。
- 断链后 Pi 不再往 C 板写，分四种情况试：①关 RM-Link ②电脑断 Wi-Fi ③关手机热点 ④kill pi_bridge。
  - ①②③：看 pi_bridge 每秒那行，UDP 收 0、串口写 0；也可以在调试器里看 C 板的 `pc_link_robot_tick` 停住不走。
  - ④：程序没了，自然不会写。
- C 板 100 ms 进无力本身已经在电脑上测过（Gimbal_test_RS05/notes.md：停发 100 ms 在线、150 ms 无力），这里要证明的是 Pi 断链以后不会接着喂帧。
- 长时间跑（RM-Link 连着 30 分钟）：看 pi_bridge 记的 UDP 最大间隔有没有超过 100 ms、超过几次。

5b（要电机，等车，或者云台单独上电时）：

- 第一次经 Pi 使能：云台周围清空、速度档位调低、手放在电源开关上，RM-Link 里空格是急停。
- 跟随状态下 kill pi_bridge、断 Wi-Fi → 云台 100 ms 内无力；急停 → 收到 ACK 并锁存，只有解除帧能解。
- ESP-NOW 那条使能以后的控制也还没测，两条可以一起测。

### 第 6 步（按需）：上车用

- 开机自启：做了，见上面 USB 直连那节。
- SIGINT / SIGTERM 时关掉 fd、打一行退出原因。
- 车上给 Pi 供电：从 24 V 降压。启动和轻负载 5V/2A，满载多外设 12V/3A（见 `D:\linux\notes.md`「刷完后的检查」）。C 板 J30 的 5V 只有约 100 mA 余量，不能给 Pi 供电。
- 收尾：README（目录、整车接线写两种桥）、总 notes 第 1 节目录树。

## 环境和硬件

下面是 Muse Pi Pro 的；12-24 起换树莓派 5，它的情况见「当前进度」里「换树莓派 5」那一条。

- 板子：Muse Pi Pro（K1，riscv64：8 核 SpacemiT X60，两簇各 4 核，最高 1.6 GHz，调速策略 performance，一直跑在 1.6 GHz；8 GB 内存，没有 swap；板载 64 GB eMMC，根分区 ext4 用了 12%），Bianbu 2.3.5（Ubuntu 24.04 底子），内核 6.6.63（PREEMPT，不是实时内核），开机进图形界面（labwc）；gcc 13.2.0、cmake 3.28.3、git 2.43.0、Python 3.12.3，装了 gdb、strace 6.8。
- GPU（12-09 读的）：Imagination PowerVR，设备树 `imggpu@cac00000`（compatible `img,rgx`），驱动 pvrsrvkm 编进内核；K1 公开的规格写的是 BXE-2-32，板子上没读到型号字符串。用户态装了 img-gpu-powervr 24.2：EGL / OpenGL ES、Vulkan（`/etc/vulkan/icd.d/powervr_icd.json`）、OpenCL（`/etc/OpenCL/vendors/IMG.icd`）。`/dev/dri/renderD128` 是 root:render 660，ACL 只给了占着屏幕的 initer；feixue 不在 render、video 组，从 ssh 用不了（eglinfo 实测 Permission denied，退回 Mesa 的软件渲染 softpipe）。要用就 `sudo usermod -aG render,video feixue`，重新登录生效。Pi_Bridge 用不到。
- Linux 账号 feixue（在 sudo、dialout 组），登录 shell zsh。主机名 `k1`，avahi 开着，电脑用短名 `k1` 解析（`k1.local` 在手机热点下每次要 30 多秒，见「开发流程」）。电脑用 `~/.ssh/id_ed25519` 免密登录，细节见 `D:\linux\notes.md`「MUSE Pi Pro SSH」。
- 网络（12-18 起）：板子和电脑都连小主机开的 FeixueAP（2.4 GHz 信道 1，10.42.0.0/24，DHCP：板子 10.42.0.131，电脑 WLAN 10.42.0.231；见第 2 步记录「换网」）。之前连手机热点「vivo X200s」（12-07 板子 10.224.43.12，电脑 10.224.43.96），板子上那条连接还在。板子上没装 ufw、`iw`。
  - 网卡是板载 RTL8852BS（SDIO），驱动 rtl8852bs v1.19.17（12-09 读的）。省电：NetworkManager 全局 `wifi.powersave = 3`（开），FeixueAP、热点这两条连接都没单独设（`802-11-wireless.powersave` 是 0，用全局的）；驱动参数 `rtw_lps_mode=4`、`rtw_ips_mode=5`，含义没查。网口 end0 插着线、链路是通的，但没有地址。连热点时是 5 GHz 信道 48、270 Mbit/s、信号 90；连 FeixueAP 是 2.4 GHz、130 Mbit/s、信号 95。
- 后台（12-09 读的）：负载一直是 2.00，是内核线程 vq0、vq1 常驻 D 状态（Linux 的负载把 D 状态也算进去），不是在占 CPU。自动更新开着（unattended-upgrades、apt-daily 两个定时器，每天更新列表、自动升级），走的是手机流量，后台装包时可能带来延迟尖峰，第 5 步长时间跑、第 6 步上车前考虑关掉。安装器 calamares 开机就在跑（占约 45 MB）：SDDM 自动登录系统用户 initer（`/etc/sddm.conf` 里 `User=initer`），跑 calamares 的 OEM 首次开机设置（`/etc/calamares/settings.conf` 里 `oem-setup: true`），就是 `D:\linux\notes.md` 说的 LXQt“开机引导”；12-04 刷机后没接显示器，还没走完，每次开机都会起来。fwupd 也在。ssh 由 ssh.socket 按需启动（ssh.service 本身是 disabled），重启后照样能连。
- CH340（1a86:7523，ch341 驱动）→ `/dev/ttyUSB0`，接在板上 VL817 集线器的 USB 2.0 那半边，全速 12 Mbit/s。
- C 板这一路：USART1（PA9 TX / PB7 RX），J30 4-pin，921600 8N1，DMA 接收、主循环读 NDTR。100 ms 收不到控制帧整车无力；急停锁存，只有急停帧 active=0 能解；只回 src 0 的心跳；不开上位机也每 50 ms 发 CAR_STATUS。
- 流量：RM-Link 每秒发控制帧 0x0102 约 51 帧、RC_INPUT 0x0101 约 51 帧（C 板不处理、丢掉）、心跳 5 帧，急停时加发 ESTOP；进 C 板约 2.3 KB/s。C 板回 CAR_STATUS 20 帧/s + 心跳约 5 帧/s。

## 要实测的

- CH340 在 Linux 上跑 921600：第 0 步 C 板 → Pi 读原始字节，3 s 60 帧、字节数正好对上、seq 连续；Pi → C 板 1c 验了（每 100 ms 一帧心跳，61 s 609 帧全回）。
- Wi-Fi 省电、手机热点会不会让延迟偶尔超过 100 ms：第 2 步量了，会：手机热点隔一阵有几秒一段的卡顿，一次停 60~100 ms、最长 235 ms，看着是手机自己，不是 Pi 的省电（见第 2 步记录）。12-18 换成小主机开的 FeixueAP：60 s 没有一次超过 100 ms，往返中位 2.3 ms（见第 2 步记录「换网」）；3c 经 pi_bridge 跑 10 分钟，Pi 收包间隔最大 67 ms，有一段 4 s 的小卡顿（57~67 ms），没有超过 100 ms 的（见第 3 步记录「3c」）。更长的看第 5 步的 30 分钟。
- Pi 程序没开时 RM-Link 的表现、Windows 防火墙：第 4 步量了，没有报错，只是收不到数据（见第 4 步记录）；UDP 回包 Windows 防火墙没拦（第 2 步、第 4 步来回都通）。

## 参考

- 帧格式、CRC、测试向量：`PC/Upper_Computer/docs/PROTOCOL.md`。命令码、data 布局：`Shared/Link/pc_link.h`。合并后的命令码表、ESP32 桥的做法：`Wireless/ESP-NOW/notes.md`。
- C 板这边：`Shared/Link/pc_link.c`、`pc_link_dma.c`，`Gimbal/Gimbal_test_RS05/App/robot_cmd/`，Gimbal_test_RS05/notes.md 最后几节。
- RM-Link：`PC/Upper_Computer/js/transport.js`（传输层接口）、`js/app.js`（`tx()`、`onFrame()`、`connect()`）、`electron/main.js`、`electron/preload.js`。
- 以前写的 Linux 串口代码：板子上 `~/study/gimbal_comm`（v1：`serial_open`、`print_hex`、Parser）、`~/study/serial_demo`。
- Linux 学习笔记、板子刷机和 SSH：`D:\linux\notes.md`。
