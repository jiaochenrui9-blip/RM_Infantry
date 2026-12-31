# RM-Link（Upper_Computer）笔记

> 控制上位机：键鼠 / 手柄 → 0x0102 控制帧，经桥端 ESP32 ═ESP-NOW═ 车端 ESP32 → C 板 USART1（921600），或者桌面版经 Wi-Fi（UDP）→ 树莓派 `pi_bridge` → CH340 → C 板。帧格式、合并后的命令码表见 `Wireless/ESP-NOW/notes.md`；C 板这头是 `Shared/Link/pc_link` + 云台工程的 `App/robot_cmd`（`Gimbal_test_RS05` 一直在编，`Gimbal_test_JM` 12-21 切回来了）。跨模块约定见 `RM_Infantry/notes.md`。
> 最后更新：2026-12-31 v1.2.3：pitch 的固定范围拿掉了（限位只在 C 板上），回中不再被超前量截掉，只在模拟车上验过，见「2026-12-31 pitch 限位、回中」那一节。
> 此前：2026-12-31 v1.2.1：经 Wi-Fi 连树莓派时让无线网卡进流媒体模式，开车一卡一卡的那种停顿没了，真车开过 7 分钟，见「2026-12-31 Wi-Fi 低延迟」那一节。
> 此前：2026-12-26 UDP 传输接上相机画面，见「2026-12-26」那一节。
> 再早：2026-12-24 加第三种传输方式「UDP → 树莓派」（Pi_Bridge 第 4 步），经树莓派连真 C 板验过，见「2026-12-24」那一节。
> 更早：2026-12-21 晚间 `js/app.js` 同步 `Gimbal_test_JM` 新 pitch 软限位 `PITCH_MIN = -13.9 / PITCH_MAX = 2.7`，并在使能控制时增加 `YAW_LEAD_MAX = 60°`（yaw 目标相对车实际角的最大超前限幅，防止猛甩鼠标滞后或超 180° 反转），`node --check` 通过（未重打 exe）。此前按 Gimbal_test_JM 现在的 C 板改成 v1.1（模式、参数、急停、状态栏、曲线、模拟车、测试），只在模拟车上跑过，没上车，见最后一节。

## 当前状态

- 前端是 `index.html` + `js/`（`protocol.js` 协议、`transport.js` 串口、UDP 和模拟车、`input.js` 键鼠手柄、`video.js` 相机画面、`app.js` 解算和界面）。桌面版外壳 `electron/`：`main.js`（串口选择框、UDP 收发）、`preload.js`（把 UDP 交给页面）、`wlan.js` + `wlan_stream.ps1`（Wi-Fi 低延迟）。
- 桌面版 12-31 重新打包（1.2.3）：`dist/RM-Link-1.2.3-portable.exe`（免安装）、`dist/RM-Link-1.2.3-setup.exe`（安装包），electron 45.5.0、electron-builder 26.18.0，没签名。1.2.3 还没上车开过（和 1.2.1 只差 pitch 限位和回中）；安装包没装过。`dist/` 里旧的别用：1.2.2 回中离得远时只转一段，1.2.1 的 pitch 上限写死在 2.7°，1.2.0 的办法挡不住卡顿、退出时 Wi-Fi 会断一下，1.1.0 什么都没做，1.0.0 是 v1.0 协议。
  - 打包：`npm install --no-save --no-package-lock electron@45.5.0`（electron 定在 `%LOCALAPPDATA%\electron\Cache` 里缓存的 45.5.0，不用再下 electron，18 s；不改 `package.json`、不生成 lock），再 `npm run dist:win`（约 3.5 分钟）。安装包那步偶尔报 `Can't open output file`（免安装版这时已经打好，`setup.exe` 只有几百 KB、是坏的），单独重打 `npx electron-builder --win nsis --x64` 就行。命令接了 `| tail` 时退出码是 0，要看输出和文件大小。`node_modules/`、`dist/` 在根目录 `.gitignore` 里。
- 传输三种：「模拟车」「串口 → ESP32 发射端」「UDP → 树莓派」（只有桌面版，经 `Wireless/Pi_Bridge`）。
- 上板：11-29 v1.0 和 Gimbal_test_RS05 两个方向都通，没使能（见 `Gimbal/Gimbal_test_RS05/notes.md` 11-29 那几节）。v1.1 的串口这条还没接过真串口；UDP 这条 12-24 经树莓派接过真 C 板、发过使能的模式，接线加固后跑了十几分钟延迟稳、基本不丢包（掉线的事见 `Wireless/Pi_Bridge/notes.md`）。
- 测试 `node tests/protocol.test.js`（32 项）：
  - [4] 用主机 gcc 把 `tests/c_vectors.c` 和 C 板的 `Shared/Link/pc_link.c` 编在一起比对：C 打的帧和 JS 逐字节一样，C 板能从带噪声、带坏帧的流里解出 JS 打的控制帧、心跳、急停。
  - gcc 不在 PATH 里就设环境变量 `CC`，比如 CLion 自带的 `C:/Program Files/JetBrains/CLion 2026.1/bin/mingw/bin/gcc.exe`。测试会把它的目录加进子进程的 PATH，不加的话 cc1 找不到 DLL，一声不吭地失败。
  - [5] 还查 `firmware/` 下三份旧 Arduino 版头文件一致。那套已经被 `Wireless/ESP-NOW` 取代，里面还是 0x0101 / 0x0301 / 0x0302 的旧协议，不跟着改。

## 2026-12-31 pitch 限位、回中（v1.2.2、v1.2.3）

- 为什么：上位机原来自己存一份 pitch 范围，C 板的上限改成 5.7° 以后上位机还卡在 2.7°。C 板的 `Gimbal_AxisControl` 在编码器、IMU 两个模式下都把目标限在软限位里，上位机不用再抄一份。
- 做法：`app.js` 里 `PITCH_MIN` / `PITCH_MAX` 换成超前量 `PITCH_LEAD_MAX = 10°`：输入只能把目标推到比车回的实际角超前 10° 为止。pitch 刻度尺上的两条红线跟着删了。
- 超前量不能整个去掉：推过限位的量会一直累积，往回拉要先退完这段云台才动。现在最多空走 10°；一下甩超过 10° 的部分会被丢掉，嫌短就改大。
- yaw 和 pitch 都走 `limitLead`：只限输入推出去的量，输入之前就更远的目标不往回拽。原来 yaw 直接 `clamp` 在实际角 ±60° 里，回中（B）给的目标离得远会被拽回来，只转 60° 就停（模拟车上 −134° 回中停在 −74°）。
- 模拟车的限位改成和 C 板一样（`transport.js` 的 `SIM.PITCH_MIN` / `PITCH_MAX`），改 C 板限位后它会旧，只影响离线演示。
- 验过（模拟车 + 假手柄）：一直往上推车停在 5.7°、目标停在 15.7°；往回拉云台跟着下；下限停在 −13.9°；yaw 从 −132° 回中到 0°，pitch 从下限回中到 0°。`npm test` 通过。没上车。
- 起本机服务器看页面别用 8765（`.claude/launch.json` 里写的是它）：RM-Tuner 也用 8765，Windows 上 `python -m http.server` 能绑到同一个端口，会抢它的请求。用别的端口，比如 8791。
- 页面的读数靠 `requestAnimationFrame` 刷新，内置浏览器被别的窗口盖住时读到的全是旧值。脚本测页面用 `node_modules/electron/dist/electron.exe` 跑一个离屏窗口（`show: false`、`offscreen: true`、`app.setPath('userData', 临时目录)`），在里面换掉 `navigator.getGamepads`、`document.hidden`。车的状态那一栏 100 ms 才刷新一次，比目标慢。

## 2026-12-31 Wi-Fi 低延迟（v1.2.1）

- 为什么：无线网卡扫别的信道时每次离开热点约 0.12 s、连着几秒，控制帧间隔超过 C 板的 100 ms 就无力一下。查的过程、数据、这个模式要注意的地方在 `Wireless/Pi_Bridge/notes.md`「开车一卡一卡的原因」「扫描怎么压住」。
- 做法：UDP 连上以后 `electron/wlan.js` 起一个 PowerShell 助手 `electron/wlan_stream.ps1`。它按 socket 的本机地址认出无线网卡，用 `WlanSetInterface` 关后台扫描、开流媒体模式，每 2 s 看一次，Wi-Fi 断过、设置掉了就重设。普通权限。走网线、回环时它以退出码 3 结束，什么都不做。
- 收尾不用管：设置跟着助手的句柄走，助手没了系统就恢复。断开时主进程结束助手；RM-Link 退出、崩溃、被强行结束时，助手发现它的进程没了就自己退。
- 顶栏「Wi-Fi」那格：「低延迟」是开着，「普通」是没开上。窗口 1280~1920 宽都放得下。
- 台架验过（本机 AX203。每次先重启网卡，清掉驱动里留下的状态；RM-Link 连树莓派 9100 口上的收包脚本，不经过 `pi_bridge`，没碰车）：

  | 版本 | 每秒发包 | 连上热点后第 180~182 s，每秒最大间隔 |
  |---|---|---|
  | 1.1.0 免安装版 | 105 | 143、127、130 ms |
  | 1.2.1 免安装版 | 105 | 13~28 ms（第 176~190 s 都算上） |
  | 1.2.1 开发版 | 55 | 21~32 ms（同上） |

  - 点连接后约 1 s 开好；断开 Wi-Fi 再连，2 s 内自己重新打开。点断开、`taskkill /F`：助手没留下，设置恢复，Wi-Fi 不断。
- **上车（12-31，使能 7 分钟）**：控制帧间隔最大 69 ms，没有一秒超过 100 ms。途中网卡扫了两阵（11 s、8 s），车都没无力。
- 还有一种停顿它管不了：**主进程自己顿住**。刚点连接时停 100~130 ms，停完攒下的包一下子全到：页面照常在发，卡在主进程转发 UDP 这一步（记了主进程定时器的迟到，和树莓派收包的停顿对得上）。1.1.0 也有，点连接那下 68 ms，之后还有一次 90 ms。电脑认出手柄时停 113 ms 可能是同一类，没单独验。要去掉得把发包挪出主进程，没做；先插好手柄、连上等半分钟再使能就避开了。
- 没验：另一台电脑（别的网卡管不管用不知道）；安装包。
- **1.2.0 的办法不用了**：`netsh wlan set autoconfig enabled=no` 只挡得住 `WlanScan`，挡不住驱动自己的扫描，第 180 s 照样停 128~143 ms。代价还不小：要管理员；关着时搜不到、换不了网络；恢复时 Wi-Fi 会断一下；设置存盘，没恢复的话重启也还是关着。
- `npm test` 里的 `tests/wlan.test.js`（7 项）：一项起真助手认回环，其余用假助手，不碰网卡。

## 2026-12-26 接相机画面

- UDP 传输连上后从同一台树莓派取画面：`http://<树莓派 IP>:8080/video`，IP 用 UDP 解析出来的那个，不加设置项。树莓派那头是 `Device_Test/Camera` 的 `gige-live` 服务（开机自启），640×512。
- 新文件 `js/video.js`：`fetch` 读 MJPEG，按 Content-Length 切帧，只解最新一张（`createImageBitmap`）；3 s 没数据断开重连。服务端回 `Access-Control-Allow-Origin: *`，file:// 的页面才能跨源读。
- 界面（`app.js`）：有画面时等比铺满中间、左右留黑，场地图缩到右下角（让开 pitch 刻度尺，窗口太矮就不画），HUD 不变，左上多一行「图传 N 帧 / 无图传」。0.5 s 没新画面就压暗、标“画面停了”，3 s 换回场地图。场地图的画法拆成 `drawScene(区域)`，大图小图共用。
- 验过（开发版和打包版；端口填 9999，控制帧发到没人收的端口，画面照样是真的）：图传 65 帧，渲染 180 帧/秒（屏幕刷新率）；停相机服务 → 压暗 → 场地图，服务重启后自己恢复；`npm test` 通过。车在线时小图跟着转没看过。
- 窗口没焦点（多半是被盖住了）时渲染降到约 1 帧/秒，断开图传也一样；用脚本量帧率要在窗口有焦点时量。

## 2026-12-24 加 UDP → 树莓派（Pi_Bridge 第 4 步）

- 页面里发不了 UDP：`electron/main.js` 用 `dgram` 开一个 connect 过的 socket（只收树莓派这一个对端），`electron/preload.js` 暴露 `window.rmUdp`（open / send / close / onData），`js/transport.js` 的 `UdpTransport` 和串口同一套接口，`app.js` 的收发没改。一次 `write` 一个包 = 一整帧。网页版里这一项禁用。
- 界面：传输方式下拉框加一项，选它时波特率框换成主机名（默认 `ywt-desktop`）和端口（默认 9000），存进设置。连接时先解析主机名，按钮显示“解析中…”并锁住，免得点出第二个连接。
- `pi_bridge` 没开、网络不通都没有报错（发到没人收的端口也一样，实测），只显示“车辆离线”，横幅写要查什么，恢复后不用重连。所以 UDP 传输不会自己断开。
- 经树莓派没有 `LINK_STATUS`，选 UDP 时顶栏 RSSI、丢包两格收起来。不收的话逻辑宽 1536 时胶囊被裁 138 px；串口布局本来就裁 39 px、1280 时裁 129 px（没改）。
- 验证：假 `pi_bridge` + 脚本走了一遍 UDP（对面没开 / 开 / 停 / 再开、断开、主机名不存在）、模拟车、串口（假串口对象）；真车经树莓派连了约 25 s，数在 `Wireless/Pi_Bridge/notes.md` 第 4 步记录。串口这条没接 ESP32 试。
- 测开发版的办法（不动自己存的设置）：`npm start -- --remote-debugging-port=9223 --user-data-dir=<临时目录>`，脚本经 `http://127.0.0.1:9223/json/list` 连 DevTools 协议读页面。开发版和 exe 默认共用 `%APPDATA%\RM-Link` 的设置。连着时关窗口或重载页面会弹确认框，脚本会卡在那。
- `node_modules/electron` 里没有 `dist/` 时（Electron 45 装包时不下运行时），跑一次 `node node_modules/electron/install.js`，从 `%LOCALAPPDATA%\electron\Cache` 解出来，不用联网。

## 2026-12-21 按 C 板改成 v1.1

先对照 Gimbal_test_JM 的 `robot_cmd.c`、`gimbal_config.h`、Chassis_JM 的 `chassis_config.h` 逐项核对，再改。原来的问题和改法：

1. **目标同步**：原来只在上位机自己选了无力或急停时，才拿 CAR_STATUS 的云台角同步 yaw / pitch 目标。下面几种情况车回的是无力，上位机照样累加鼠标：选了 AUTO（固件当无力）；IMU 升温或标定时就选了模式；云台电机掉过线被锁住；急停只锁在车端。车一进闭环，云台就转到攒下来的目标。
   - 改成 `controlTick` 里分两层：`want` 是这边选了模式、没急停，控制帧带 ENABLE；`control` 是车也回了 ENABLE。
   - 没有 `control` 时速度给 0，目标跟着车回的实际角走。yaw 按 `wrap180` 的差值累加，目标保持连续，不会跳 360°。
2. **pitch 目标范围**：原来是 −20° ~ +35°，固件软限位是编码器角 −10.8° ~ +5.8°，多出来的是死区。当时改成和 `gimbal_config.h` 一样的固定范围；1.2.2 起上位机不再存范围，见最上面「2026-12-31 pitch 限位」。
3. **模式**：只留无力 / 跟随 / 小陀螺 / 不跟随（INDEPENDENT 改叫「不跟随」），键是 V Z F X 和 1~4。
   - 删了精准（固件当跟随、不限速）和自主（固件当无力）。
   - Q / E 旋转、手柄 LB / RB、「最大角速度」删了，wz 固定发 0。
4. **参数卡**：只留上位机自己算的四项——最大速度（默认 1600，范围 300 ~ 2000）、加速度（默认 3000，范围 500 ~ 3000）、灵敏度、发送频率（下限 20 Hz）。
   - 小陀螺转速、失控保护、「下发到车」、连接时自动下发都删了（0x0301，C 板不收）。
   - localStorage 里存的旧配置只认现在还有的键；超出滑条范围的值，加载时由滑条限到范围里。
5. **删掉的帧和位**：「发送原始键鼠」（0x0101）、右键自瞄（flags bit3），`protocol.js` 的 RC_INPUT / PARAM_SET / KEY_BITS / PARAM。
6. **急停**：
   - ACK 改成 0x0407，按 seq 认急停帧的应答，每次进入或解除只记一次「车已应答…」。
   - 状态一变先连发 3 帧。这次连接里按过急停的话，车回的急停位和这边对不上就每个控制周期补发，解除帧丢了也能解开。
   - 进急停时模式切回无力，解除后要重新选模式才动。
   - 连上时车上急停还锁着（上次留下的），这边也进急停，按一次 Space 就能解。
7. **状态显示**：只放 C 板回的——模式、底盘航向、云台 Y/P（一位小数）、云台相对底盘（gimbal_yaw − heading）；芯片是「电机离线（云台/发射）」「急停锁存」「已使能」。
   - 删了电池、温度、CPU、里程、vx / vy / wz 三个表、HUD 上的速度和坐标，以及场地上的轨迹、障碍、子弹动画和视角按钮。
   - 场地上车固定在中间，只按回来的航向、云台角转（20 Hz 的角度插值显示）；车回的是使能的小陀螺时画转动的弧。
8. **曲线**：换成云台的目标对车回的实际角，上面 yaw（对地角），下面 pitch（编码器角）。每收到一帧 CAR_STATUS 记一个点，上下两格各自自动缩放。HUD 的 pitch 刻度尺上画了软限位（红线）和目标（空心三角）。
9. **横幅**：
   - 选了模式、车回的模式对不上超过 0.3 s，出「车没进「X」」，下面一行写原因：车上急停锁着；或 IMU 在升温 / 标定、云台锁住（按 V），有电机离线时再加一句。
   - 车离线时按 LINK_STATUS 的 peer_online 分两种：「车端 ESP32 在线、C 板没回状态」和「桥端收不到车端 ESP32 的包」。
10. **模拟车**照 robot_cmd 重写：
    - 无力条件和 C 板一样：100 ms 超时、急停锁存、mode 1 ~ 4 才动；急停帧回 0x0407 应答。
    - 连上后 2 s IMU 才算好。
    - 云台 100 °/s 斜坡、pitch 软限位；底盘跟随 KP 3、最快 180 °/s，小陀螺 250 °/s。
    - CAR_STATUS 只填 C 板填的字段。
11. `docs/PROTOCOL.md`、`README.md` 按现在的协议改了，版本号改成 1.1.0（`package.json`、页面标题、资源的 `?v=`）。固件这头只改注释：`Shared/Link/pc_link.h` 的「RM-Link 的 6 种模式」「pitch 对地目标」，三个云台工程 `robot_cmd.c` 里讲 RM-Link 怎么显示的一段（「电机正常」「电池显示 0.0 V」），Gimbal_test_JM 重编只有别的对话删的 `gimbal.c` 特判那处变了。

在 Claude 的内置浏览器里用模拟车验过：
- IMU 没好时选跟随会出横幅，2 s 后进跟随；
- 急停进入、解除都对；解除后车上还锁着时自动补发了 3 帧、解开后不再发；连上时车上锁着会自动进急停；
- pitch 推过头贴在 +5.8°，往回拉直接到 −10.8°；yaw 甩 90°，车按斜坡转过去、底盘跟着转。

没接真串口，没上车。

### 还没做 / 要知道的

- UDP 这条的失控保护（断链后无力）还没专门测（Pi_Bridge 第 5 步）。
- 网页版切到后台时，浏览器可能把定时器降频，控制帧跟着降、车会一会儿有力一会儿无力（推的，没试）；exe 的 `electron/main.js` 设了 `backgroundThrottling: false`。
- C 板还缺、要改 `robot_cmd.c` 的（模块接口，先定接口、自己写第一版）：
  - CAR_STATUS 的 flags 按发射实际模式填 FRICTION / FIRE；
  - err_code 加位：IMU 未就绪（`RobotCmd_Update` 里有 `imu->valid`）、云台锁住要先无力；发射离线和云台离线分开。
  - 有了这些，横幅能说准原因，「摩擦轮」状态也能显示回来。
- pitch 的角：Gimbal_test_JM 上 pitch 目标和 CAR_STATUS.gimbal_pitch 都是编码器角，Gimbal_test_RS05、Gimbal_F405_JM 是对地角。RM-Link 两种都按「目标和车回的是同一种角」处理，限位在各工程的 C 板上，换云台工程上位机不用改。
- 固件这头：
  - 切回 robot_cmd 以后，`tools/` 的脚本都用不了（都要 `gimbal_test`，`gimbal_watch.py` 启动时找不到这个符号就退出）。
  - yaw 加速度前馈遇到台阶目标会在 ±0.43 A 之间跳（仿真看到的，没上板）；正弦测试要 test_cmd 固件。
  - JM 的 CLEAR_FAULT 没做，出力时 C 板复位会闩锁，只能断电。
  - 发射 3000 / 1000 rpm 没验过。
  - 云台斜坡最快 100 °/s。
  - RM-Tuner 的调参帧 12-22 在 Gimbal_test_JM 接上了（`App/tuner`，在车上用过）。两个上位机一次只开一个；C 板一收到 RM-Link 的控制帧，调参就退出。
  - 详见 `Gimbal/Gimbal_test_JM/notes.md`。

## 2026-12-21 加手柄方案（墨将 彩虹2 PRO）

在 v1.1 上加了一个可选的操控方案，选「键鼠」时和原来一模一样（原来的辅助手柄映射也没动）。

- 新文件 `js/gamepad.js`：只认 Gamepad API 的 `standard` 映射（XInput）；圆形死区 + expo 曲线；按键的按下 / 松开 / 长按（800 ms）事件；断开时补松开；震动。`tests/gamepad.test.js` 27 项，用假手柄对象测，`npm test` 跟在协议测试后面跑。
- `app.js`：`cfg.scheme`（`kbm` / `pad`，`?scheme=pad` 也行），新配置键 `padYaw` `padPitch` `padDz` `padExpo` `padInvY` `rumble`。手柄方案的输入并进原来的 `controlTick`，`want` / `control`、pitch 软限位、急停这些都照旧走。
- 键位：RB（M2）开火、LB（M1）瞄准（云台速率 ×0.5，C 板没有自瞄位）、L3 / R3（M3 / M4）加速 / 减速、A 摩擦轮、Y 小陀螺、X 无力（原来是循环切模式，← → 和 Y 已经覆盖了，改成无力）、B 回中、十字 ↑↓ 档位 ←→ 跟随 / 不跟随、View 急停（急停中长按解除）、Menu 使能（长按无力）。LT / RT 左转 / 右转：转云台 yaw（模拟量，和右摇杆左右叠加），跟随模式下底盘跟过去；C 板不收 wz，所以没走底盘旋转，wz 照旧发 0。
- 安全：手柄断开或变成非 standard 映射时切无力；`document.hidden` 时手柄输入当作零；急停和 Menu 的长按要看按下那一刻的状态，按下触发急停后继续按住不会解除。
- `input.js` 只改了一处：VirtualStick 在画布被隐藏（宽 0）时不画，原来会抛异常把整个面板刷新打断（手柄方案下虚拟摇杆卡片是隐藏的）。
- 资源的 `?v=` 改成 `1.1.0-pad3`，免得浏览器用缓存里的旧 `app.js`；`package.json` 版本没改（仍是 `1.1.0`）。12-21 已用 `npm run dist:win` 重新打包覆盖 `dist/RM-Link-1.1.0-portable.exe` 和 `dist/RM-Link-1.1.0-setup.exe`（`app.asar` 已确认含 `gamepad.js` 与 `1.1.0-pad3`），未双击实测运行。
- 在内置浏览器里用假手柄 + 模拟车走过一遍：使能、摩擦轮、平移、RB 开火、LB 减速、pitch 贴 +5.8°、LT / RT 转 yaw 不发开火、急停进入 / 长按解除 / 再使能、Menu 长按无力、拔手柄切无力。没接真手柄、没上车。
- 在 `C:\Project\RM_Infantry\PC\Upper_Computer` 下跑 `node tests/protocol.test.js`（32/32，需设 `CC` 指向 CLion MinGW gcc）和 `node tests/gamepad.test.js`（27/27）全部通过。

