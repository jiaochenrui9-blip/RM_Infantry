# RM-Link 上位机

RoboMaster 风格的遥控上位机：键盘 + 鼠标 (FPS 式鼠标锁定) / 虚拟摇杆 / 手柄输入，经 **两块 ESP32 (ESP-NOW)** 把控制帧发给车上的 C 板。

```
PC (本软件, Web Serial) ──USB 921600──▶ 桥端 ESP32 ══ESP-NOW══▶ 车端 ESP32 ──UART 921600──▶ C 板 (pc_link + robot_cmd)
```

功能照 C 板云台工程（`Gimbal/Gimbal_test_JM`）的 `App/robot_cmd`：4 个模式，云台 yaw 给对地角、pitch 给编码器角，摩擦轮和开火。底盘最高速度、加速度、小陀螺转速在底盘板上定，上位机不下发参数。协议见 [docs/PROTOCOL.md](docs/PROTOCOL.md)。

## 运行

**桌面版 (推荐)**：双击 `dist/RM-Link-1.1.0-portable.exe`，免安装、可离线；`dist/RM-Link-1.1.0-setup.exe` 是安装包。`dist/` 里的 `RM-Link-1.0.0-portable.exe` 是旧协议（6 个模式、RC_INPUT、PARAM_SET），和 C 板对不上，别用。点"连接"会弹出串口选择框；F11 全屏，F12 开发者工具。桌面版关了后台降频，窗口不在前台控制循环也照常跑。

重新打包 exe（要联网；在 Windows 上执行同时得到便携版和安装包）：

```bash
npm install
npm run dist:win
```

**网页版**：纯前端，无依赖、可离线。需要 **Chrome / Edge 桌面版**（Web Serial）。

- Windows：双击 `start.bat`（启动本地服务并打开浏览器）
- 其他：`python -m http.server 8765` 后打开 <http://localhost:8765>

网页版的控制循环是页面里的定时器，浏览器会给后台标签页降频，控制帧发不满 50 Hz，C 板 100 ms 收不到就无力。遥控时网页留在前台，或者用桌面版。

没有硬件时选 **"模拟车"** 点连接。模拟车走真实协议字节流 (随机分包、1% 丢包)，照 C 板的 robot_cmd 做：100 ms 收不到控制帧无力、急停锁存并回 ACK、连上 2 s 后 IMU 才算好、云台斜坡 100°/s、pitch 软限位、跟随 / 小陀螺 / 不跟随时底盘怎么转；不模拟平移和电机离线。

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

手柄：左摇杆平移 · 右摇杆云台 · RT 开火 · A 摩擦轮 · Y 小陀螺 · X 切模式 · Start 回到上次的模式 · Back 急停。

- 车回"已使能"之前，速度给 0、云台目标跟着车回的实际角走，车一进闭环不跳。车没进选的模式时画面上会出横幅写原因（IMU 没好、急停锁着、云台锁住要先按 V、电机离线）。
- pitch 目标限在 −10.8° ~ +5.8°（`app.js` 的 `PITCH_MIN` / `PITCH_MAX`），是 Gimbal_test_JM `gimbal_config.h` 里的软限位（编码器角）；接别的云台工程要跟着改。
- 比赛操作建议点右上 ⛶ 全屏——启用键盘锁定后 `Ctrl+W` 不会关掉页面。

## 目录

```
index.html, css/, js/
  protocol.js     协议 (编码/解析/CRC), 浏览器与 Node 通用
  transport.js    Web Serial 串口 + 模拟车
  input.js        键鼠 / 摇杆 / 手柄
  app.js          控制解算 / 收发调度 / 渲染
docs/PROTOCOL.md  协议文档
electron/         桌面版外壳
firmware/         旧的 Arduino 版两块 ESP32 固件 (v1.0 协议), 已被 Wireless/ESP-NOW 取代, 不再用
tests/
  protocol.test.js            node tests/protocol.test.js
  c_vectors.c                 链接 C 板的 Shared/Link/pc_link.c, 和 JS 比逐字节打包、解析
  compile_firmware.sh         旧 firmware/ 的语法检查
```

测试第 [4] 项要编 C：PATH 里有 gcc 就行，没有就用环境变量 `CC` 给 gcc.exe 的完整路径（比如 CLion 自带的 MinGW），找不到编译器这一项报失败。

## 固件

- 两块 ESP32：`Wireless/ESP-NOW`（ESP-IDF，一个工程两种角色，`main/link_config.h` 的 `LINK_IS_BRIDGE` 1 编桥端、0 编车端；只透传帧，配对、信道、接线见它的 notes.md）。
- C 板：`Shared/Link/pc_link`（拆帧、打包、急停锁存、100 ms 超时）+ 云台工程的 `App/robot_cmd`（把控制帧翻译成云台、底盘、发射的指令，回 CAR_STATUS、心跳、ACK），USART1 921600 接车端 ESP32。

> 改协议时同步 `js/protocol.js` 和 `Shared/Link/pc_link.h`，跑一遍 `node tests/protocol.test.js`。
