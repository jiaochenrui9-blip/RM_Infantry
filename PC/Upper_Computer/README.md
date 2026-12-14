# RM-Link 上位机

RoboMaster 风格的车辆遥控上位机：键盘 + 鼠标 (FPS 式鼠标锁定) / 虚拟摇杆 / 手柄输入，多种运动模式，经 **两块 ESP32 (ESP-NOW)** 无线控制小车。

```
PC (本软件, Web Serial) ──USB──▶ ESP32 发射端 ──ESP-NOW──▶ ESP32 车载端 ──▶ 电机
```

## 运行

**桌面版 (推荐)**：直接双击 `dist/RM-Link-1.0.0-portable.exe`，免安装、可离线。点"连接"会弹出串口选择框；F11 全屏，F12 开发者工具。

重新打包 exe (在 Windows 上执行可同时得到便携版和安装包)：

```bash
npm install
npm run dist:win
```

**网页版**：纯前端，无依赖、可离线。需要 **Chrome / Edge 桌面版**（Web Serial）。

- Windows：双击 `start.bat`（启动本地服务并打开浏览器）
- 其他：`python -m http.server 8765` 后打开 <http://localhost:8765>

没有硬件时选 **"模拟车"** 点连接即可完整体验。模拟车走的是真实协议字节流 (含随机分包与 1% 丢包)，行为与车载固件一致。

## 操作 (按 ` 键查看)

| 键 | 功能 | 键 | 功能 |
|---|---|---|---|
| WASD | 平移 (云台系) | 鼠标 | 云台 yaw/pitch |
| Shift / Ctrl | 加速 / 减速 | 左键 / 右键 | 开火 / 自瞄 |
| Q / E | 底盘自转 (独立模式) | 滚轮 | 速度档位 |
| R | 摩擦轮 | F | 小陀螺 |
| G | 循环模式 | Z X C V | 跟随 / 独立 / 精准 / 无力 |
| 1–6 | 直选模式 | B | 回中 + 复位里程 |
| Space | 急停 (再按解除) | Esc | 释放鼠标 |

模式：无力 · 跟随 · 小陀螺 · 独立 · 精准 · 自主(保留)。
比赛操作建议点右上 ⛶ 全屏——启用键盘锁定后 `Ctrl+W` 不会关掉页面。

## 目录

```
index.html, css/, js/
  protocol.js     协议 (编码/解析/CRC), 浏览器与 Node 通用
  transport.js    Web Serial 串口 + 模拟车
  input.js        键鼠 / 摇杆 / 手柄
  app.js          控制解算 / 收发调度 / 渲染
docs/PROTOCOL.md  协议文档
firmware/
  common/rm_link_protocol.h   C 协议实现 (header-only)
  esp32_bridge/               发射端: 串口 ⇄ ESP-NOW 透明网桥 + 链路状态
  esp32_car/                  车载端: 解析 / 模式 / 失控保护 / 麦轮逆解 / 状态回传
tests/
  protocol.test.js            node tests/protocol.test.js
  compile_firmware.sh         g++ + 桩头文件做固件语法检查
```

## 固件

1. Arduino IDE 安装 esp32 板卡包 (2.x 或 3.x 都可)。
2. 烧 `esp32_car`，串口监视器 115200 记下打印的 MAC。
3. (可选) 把车 MAC 填到 `esp32_bridge.ino` 的 `PEER_MAC`，烧录发射端。默认用广播 + 车端自动锁定第一个发送者。
4. 在 `esp32_car.ino` 中实现 `motorOutput()` / `readGyroZ()` / `readBatteryMv()`（搜 TODO）。若车上已有 STM32/RM C 板，把 `FORWARD_TO_UART` 设为 1，帧会原样转发，C 板直接用同一份 `rm_link_protocol.h` 解析。

> 修改协议时请同步 `firmware/common`、`esp32_bridge`、`esp32_car` 三份头文件 (测试会检查是否一致) 以及 `js/protocol.js`。
