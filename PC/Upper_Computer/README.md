# RM-Link 上位机

RoboMaster 风格的遥控上位机：键盘 + 鼠标 (FPS 式鼠标锁定) / 虚拟摇杆 / 手柄输入，经 **两块 ESP32 (ESP-NOW)** 或 **树莓派 (Wi-Fi，只有桌面版)** 把控制帧发给车上的 C 板。

```
PC (本软件, Web Serial) ──USB 921600──▶ 桥端 ESP32 ══ESP-NOW══▶ 车端 ESP32 ──UART 921600──▶ C 板 (pc_link + robot_cmd)
PC (桌面版)             ═══════════════ UDP (Wi-Fi) ═══════════▶ 树莓派 pi_bridge ──USB (虚拟串口)──▶ C 板
```

功能照 C 板云台工程（`Gimbal/Gimbal_test_JM`）的 `App/robot_cmd`：4 个模式，云台 yaw 给对地角、pitch 给编码器角，摩擦轮和开火。底盘最高速度、加速度、小陀螺转速在底盘板上定，上位机不下发参数。协议见 [docs/PROTOCOL.md](docs/PROTOCOL.md)。

## 运行

**桌面版 (推荐)**：双击 `dist/RM-Link-1.2.3-portable.exe`，免安装、可离线；`dist/RM-Link-1.2.3-setup.exe` 是安装包。`dist/` 里旧的别用：1.2.2 回中离得远时只转一段，1.2.1 的 pitch 上限写死在 2.7°，1.2.0 关扫描的办法挡不住卡顿、退出时还会断一下 Wi-Fi，1.1.0 什么都没做，1.0.0 是旧协议（6 个模式、RC_INPUT、PARAM_SET），和 C 板对不上。传输方式选串口时点"连接"会弹出串口选择框；F11 全屏，F12 开发者工具。桌面版关了后台降频，窗口不在前台控制循环也照常跑。

重新打包 exe（要联网；在 Windows 上执行同时得到便携版和安装包）：

```bash
npm install
npm run dist:win
```

**网页版**：纯前端，无依赖、可离线。需要 **Chrome / Edge 桌面版**（Web Serial）。网页里发不了 UDP，没有树莓派这种传输方式。

- Windows：双击 `start.bat`（启动本地服务并打开浏览器）
- 其他：`python -m http.server 8765` 后打开 <http://localhost:8765>

网页版的控制循环是页面里的定时器，浏览器会给后台标签页降频，控制帧发不满 50 Hz，C 板 100 ms 收不到就无力。遥控时网页留在前台，或者用桌面版。

没有硬件时选 **"模拟车"** 点连接。模拟车走真实协议字节流 (随机分包、1% 丢包)，照 C 板的 robot_cmd 做：100 ms 收不到控制帧无力、急停锁存并回 ACK、连上 2 s 后 IMU 才算好、云台斜坡 100°/s、pitch 软限位、跟随 / 小陀螺 / 不跟随时底盘怎么转；不模拟平移和电机离线。

## 经树莓派 (UDP)

两块 ESP32 换成一台树莓派：Pi 上的 `pi_bridge`（`Wireless/Pi_Bridge`）在 UDP 和 C 板的 USB 虚拟串口（micro USB 口）之间按帧透传。固件要带 `Shared/Link/pc_link_usb`。

1. 电脑连树莓派自己开的 5 GHz 热点 `RM-PI5`，主机名用默认的 `ywt-desktop` 就行（解析不了再填 `10.44.0.1`）。热点用 `Wireless/Pi_Bridge/tools/pi5_hotspot.sh` 建一次（用法在脚本开头，`keep` 设成开机自动开）；不开热点就让树莓派和电脑连同一个局域网，主机名一样。再用**能传数据的** micro USB 线接树莓派的 USB 口和 C 板。
2. 在树莓派上启动桥。装一次开机自启，以后树莓派上电桥就在跑（不用 sudo，取消把 `install` 换成 `remove`）：

   ```bash
   sh ~/RM_Infantry/Wireless/Pi_Bridge/tools/pi_bridge_usb.sh install
   ```

   没装就每次手动起：同一条命令去掉 `install`（装了以后这么运行只是看桥的输出）。脚本起桥前会停掉上次没收尾的旧桥、关掉蓝牙：它和 Wi-Fi 共用天线，开着时包会成串到；重启后蓝牙会自己打开。一直停在「等 C 板的虚拟串口」就换一根确定能传数据的线、插到底：只能充电的线什么都认不到。

3. 上位机传输方式选 **UDP → 树莓派**，主机名默认 `ywt-desktop`、端口默认 9000（和 `pi_bridge` 的一样），点连接。

- 树莓派上跑着相机服务（`Device_Test/Camera/tools/camera_service.sh`，开机自启）时，连上后中间显示相机画面（`http://<树莓派>:8080/video`，640×512），场地图缩到右下角；没跑就还是场地图。

- 经树莓派没有 `LINK_STATUS`，顶栏的 RSSI、丢包两格收起来；在线看 `CAR_STATUS`，往返时间看 C 板回的心跳。
- `pi_bridge` 没开、网络不通都**不报错**，只显示"车辆离线"；恢复以后不用重连，自己接上。
- 两台电脑同时连时，回包跟着最后发包的那台走，会来回跳。

**Wi-Fi 低延迟自动打开。** 无线网卡隔一阵会扫一遍别的信道，平时每次离开热点约 0.12 s，连着几秒；控制帧间隔超过 100 ms 整车就无力一下，开车时一卡一卡。所以经 Wi-Fi 连上树莓派时，RM-Link 会让这块网卡进 Windows 自带的流媒体模式，每次只离开约 0.05 s。不用管理员权限，不改系统设置，断开或退出 RM-Link 就恢复。

- 顶栏「Wi-Fi」那一格：「低延迟」是开着，「普通」是没开上（Wi-Fi 断了，或者网卡不支持）。走网线时不出现。
- Wi-Fi 断了再连回来，2 s 内自己重新打开。
- 只在 Intel AX203 上测过，别的网卡管不管用没试。

## 操作 (按 ` 键查看)

| 键 | 功能 | 键 | 功能 |
|---|---|---|---|
| WASD | 平移 (云台系) | 鼠标 | 云台 yaw / pitch (先点画面锁定鼠标) |
| Shift / Ctrl | 速度 ×1.5 / ×0.3 | 左键 | 开火 (要先开摩擦轮，按住一直拨) |
| R | 摩擦轮开关 | 右键 | 未用 |
| F | 小陀螺开关 | 滚轮 | 速度档位 ±10% |
| G | 循环 跟随 → 小陀螺 → 不跟随 | Z X V | 跟随 / 不跟随 / 无力 |
| 1–4 | 无力 / 跟随 / 小陀螺 / 不跟随 | B | 云台回中 (yaw 转到底盘正前、pitch 回 0) |
| Space | 急停 (再按解除，解除后是无力) | Esc | 释放鼠标 |

手柄（键鼠方案下的辅助手柄）：左摇杆平移 · 右摇杆云台 · RT 开火 · A 摩擦轮 · Y 小陀螺 · X 切模式 · Start 回到上次的模式 · Back 急停。

- 车回"已使能"之前，速度给 0、云台目标跟着车回的实际角走，车一进闭环不跳。车没进选的模式时画面上会出横幅写原因（IMU 没好、急停锁着、云台锁住要先按 V、电机离线）。
- pitch 限位只在 C 板上（云台工程的 `gimbal_config.h`），改限位、换云台工程都不用动上位机。上位机只限目标比车的实际角超前多少（`app.js` 的 `PITCH_LEAD_MAX` 10°、`YAW_LEAD_MAX` 60°），所以推过限位以后往回拉最多空走 10°。超前量只限鼠标、摇杆推出去的量，回中（B）不受限。
- 比赛操作建议点右上 ⛶ 全屏——启用键盘锁定后 `Ctrl+W` 不会关掉页面。

## 手柄方案 (墨将 彩虹2 PRO)

顶栏「操控方案」选 **手柄 · 彩虹2 PRO**（会记住；也可以直接打开 `index.html?scheme=pad`）。选「键鼠」就和原来完全一样。

1. 手柄切到 **XInput 模式**（Windows 里显示为 Xbox 360 控制器），有线或 2.4G 接收器都行。浏览器要先按一下手柄上任意键才能识别到。D-Input 模式按键序号不固定，上位机会提示并且不启用。
2. 背键 M1–M4 在 XInput 下浏览器读不到，出厂默认是 M1 = A、M2 = B，要先在手柄上重新映射：按住 **FN** 再按背键，指示灯绿色呼吸后按要映射到的键，绿灯闪两下就成功了（也可以用 BIGBIG WON 助手）。映射关系：**M2 → RB（开火）**、**M1 → LB（瞄准）**、M3 → L3（加速）、M4 → R3（减速）。RB 和 M2 不要开 Turbo。
3. 按 **Menu** 使能，**View** 急停。

| 按键 | 功能 | 按键 | 功能 |
|---|---|---|---|
| 左摇杆 LS | 平移 (云台系) | 右摇杆 RS | 云台 yaw / pitch (速率控制) |
| RB / M2 | 开火 (要先开摩擦轮，按住一直拨) | LB / M1 | 瞄准：按住云台速率减半，便于微调 |
| LT / RT | 左转 / 右转 (转云台 yaw，扳得越深越快) | L3 / R3 (M3 / M4) | 加速 ×1.5 / 减速 ×0.3 (按住) |
| A | 摩擦轮 | Y | 小陀螺 |
| X | 无力 (云台锁住后先按它) | B | 云台回中 |
| 十字 ↑ / ↓ | 速度档位 ±10% | 十字 ← / → | 跟随 / 不跟随 |
| View | 急停；急停中**长按约 1 秒**解除 (解除后是无力) | Menu | 使能 (无力 → 上次的模式)；长按切无力 |

- C 板没有自瞄（v1.1 删了 flags bit3），LB 只是让云台转慢一点。
- C 板不收底盘旋转 wz（`robot_cmd.c` 第 5 步），wz 照旧发 0。LT / RT 转的是云台 yaw：跟随模式下底盘跟着云台转，整车就转过去；不跟随模式下只有云台转。
- 手柄断开、或者在 XInput 和 D-Input 之间切换时，自动切到无力；窗口切到后台时手柄输入当作零。触发急停时的那次按住不会接着变成解除。键盘 Space 急停照样有效。
- 左栏「手柄参数」可以调云台速率、摇杆死区、摇杆曲线、pitch 反向，开关震动反馈。

## 目录

```
index.html, css/, js/
  protocol.js     协议 (编码/解析/CRC), 浏览器与 Node 通用
  transport.js    Web Serial 串口 + UDP (树莓派) + 模拟车
  input.js        键鼠 / 摇杆 / 手柄 (键鼠方案下的辅助手柄)
  gamepad.js      手柄方案: 彩虹2 PRO (XInput) 归一化 + 按键事件
  app.js          控制解算 / 收发调度 / 渲染
docs/PROTOCOL.md  协议文档
electron/         桌面版外壳 (UDP 在 main.js 里收发, preload.js 交给页面; wlan.js + wlan_stream.ps1 开 Wi-Fi 低延迟)
firmware/         旧的 Arduino 版两块 ESP32 固件 (v1.0 协议), 已被 Wireless/ESP-NOW 取代, 不再用
tests/
  protocol.test.js            node tests/protocol.test.js
  gamepad.test.js             node tests/gamepad.test.js (手柄层, 假手柄对象)
  wlan.test.js                node tests/wlan.test.js (Wi-Fi 低延迟的主进程半边, 假助手, 不碰网卡)
  c_vectors.c                 链接 C 板的 Shared/Link/pc_link.c, 和 JS 比逐字节打包、解析
  compile_firmware.sh         旧 firmware/ 的语法检查
```

测试第 [4] 项要编 C：PATH 里有 gcc 就行，没有就用环境变量 `CC` 给 gcc.exe 的完整路径（比如 CLion 自带的 MinGW），找不到编译器这一项报失败。

## 固件

- 两块 ESP32：`Wireless/ESP-NOW`（ESP-IDF，一个工程两种角色，`main/link_config.h` 的 `LINK_IS_BRIDGE` 1 编桥端、0 编车端；只透传帧，配对、信道、接线见它的 notes.md）。
- C 板：`Shared/Link/pc_link`（拆帧、打包、急停锁存、100 ms 超时）+ 云台工程的 `App/robot_cmd`（把控制帧翻译成云台、底盘、发射的指令，回 CAR_STATUS、心跳、ACK），USART1 921600 接车端 ESP32；树莓派走 C 板的 USB 虚拟串口（`Shared/Link/pc_link_usb`）。

> 改协议时同步 `js/protocol.js` 和 `Shared/Link/pc_link.h`，跑一遍 `node tests/protocol.test.js`。
