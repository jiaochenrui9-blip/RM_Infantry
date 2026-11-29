# RM-Link 遥控协议 v1.0

上位机 ⇄ 发射端 ESP32 (USB 串口) ⇄ ESP-NOW ⇄ 车载 ESP32 ⇄ (UART/CAN) 主控

```
┌────────────┐  USB-CDC/UART   ┌──────────────┐   ESP-NOW (2.4G)   ┌──────────────┐  UART / 直接驱动  ┌──────────┐
│  上位机 PC  │ ─────────────▶ │ ESP32 发射端  │ ─────────────────▶ │ ESP32 车载端  │ ───────────────▶ │ 电机/主控 │
│ (本软件)    │ ◀───────────── │ (透明网桥)    │ ◀───────────────── │ (解析+失控保护)│ ◀─────────────── │          │
└────────────┘  921600 8N1     └──────────────┘   1 帧 = 1 个包     └──────────────┘                  └──────────┘
```

* **同一种帧格式贯穿整条链路**：发射端只做"串口字节流 ⇄ 完整帧 ⇄ ESP-NOW 包"的转换，不改内容。车载端可以把帧原样转发给 STM32 主控，也可自己执行。
* 一个 ESP-NOW 包只装一帧 (最大 73B，远小于 250B 上限)。
* 发射端额外 **自己生成** `LINK_STATUS(0x0202)` 帧发给 PC，汇报无线质量。

## 1. 帧结构

全部字段 **小端 (Little-Endian)**，与 RoboMaster 裁判系统串口协议同构，CRC 算法也一致，可直接复用 RM 官方 `CRC8/CRC16` 查表代码。

| 偏移 | 长度 | 字段 | 说明 |
|---|---|---|---|
| 0 | 1 | SOF | 固定 `0xA5` |
| 1 | 2 | data_len | data 段长度 n (0–64) |
| 3 | 1 | seq | 包序号，发送方自增回绕 |
| 4 | 1 | CRC8 | 对偏移 0–3 计算 |
| 5 | 2 | cmd_id | 命令码 |
| 7 | n | data | 负载 |
| 7+n | 2 | CRC16 | 对偏移 0 – (6+n) 计算 |

帧长 = n + 9。

* **CRC8**：CRC-8/MAXIM，反射多项式 `0x8C`（正序 0x31），初值 `0xFF`，无输出异或。
* **CRC16**：CRC-16/MCRF4XX，反射多项式 `0x8408`（正序 0x1021），初值 `0xFFFF`，无输出异或。

解析器为字节流状态机：找 SOF → 收满 5 字节校验 CRC8 → 按 data_len 收满 → 校验 CRC16。任何校验失败从下一字节重新找 SOF，可抵抗粘包、半包、噪声。

### 示例 (测试向量，`tests/` 中自动校验)

`HEARTBEAT {timestamp=0x12345678, src=0, state=0}`，seq=0：

```
A5 06 00 00 12 01 00 78 56 34 12 00 00 83 16
│  └─len─┘ │  │  └cmd┘ └──timestamp─┘ │  │  └CRC16┘
SOF       seq CRC8                  src state
```

`CHASSIS_CMD {mode=1, flags=0x03, vx=1500, vy=-800, wz=3000, yaw=-17999, pitch=1250, speed_level=60, shoot=2}`，seq=3：

```
A5 10 00 03 6B 02 01 01 03 DC 05 E0 FC B8 0B B1 B9 E2 04 3C 02 00 00 1B 23
```
全部命令的测试向量见 `node tests/protocol.test.js` 输出。

## 2. 命令一览

| cmd_id | 名称 | 方向 | 长度 | 频率 | 说明 |
|---|---|---|---|---|---|
| 0x0001 | HEARTBEAT | PC⇄Car | 6 | 5 Hz | 车端收到后把 timestamp 原样回显 (src=2)，PC 计算 RTT |
| 0x0002 | ESTOP | PC→Car | 2 | 事件+重复 | 急停/解除，建议连续发 3 次 |
| 0x0101 | RC_INPUT | PC→Car | 12 | 50 Hz | 原始键鼠 (RM 键位位图)，供车端自定义逻辑 |
| 0x0102 | CHASSIS_CMD | PC→Car | 16 | 50 Hz | **主控制帧**，上位机已完成键鼠→速度解算 |
| 0x0201 | CAR_STATUS | Car→PC | 20 | 20 Hz | 状态反馈 |
| 0x0202 | LINK_STATUS | Bridge→PC | 12 | 5 Hz | 无线链路质量 (发射端生成) |
| 0x0301 | PARAM_SET | PC→Car | 6 | 事件 | 写参数，车端回 ACK |
| 0x0302 | ACK | Car→PC | 4 | 事件 | 应答 |

### 0x0001 HEARTBEAT (6B)
| 偏移 | 类型 | 字段 | 说明 |
|---|---|---|---|
| 0 | u32 | timestamp | 发送方 ms 时间戳 |
| 4 | u8 | src | 0=PC 1=Bridge 2=Car |
| 5 | u8 | state | 车端: 0 正常 / 1 失控保护 / 2 急停 |

### 0x0002 ESTOP (2B)
| 0 | u8 | active | 1=急停 0=解除 |
|---|---|---|---|
| 1 | u8 | reason | 0 手动 / 1 窗口失焦 / 2 链路丢失 / 3 其他 |

### 0x0101 RC_INPUT (12B)
| 偏移 | 类型 | 字段 | 说明 |
|---|---|---|---|
| 0 | i16 | mouse_x | 本周期鼠标 X 位移 |
| 2 | i16 | mouse_y | 本周期鼠标 Y 位移 |
| 4 | i16 | mouse_z | 滚轮 |
| 6 | u8 | press_l | 左键 |
| 7 | u8 | press_r | 右键 |
| 8 | u16 | keys | 键位位图 (见下) |
| 10 | u16 | reserved | 0 |

键位位图 (与 RM DBUS / 图传链路完全一致)：

| bit | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 | 13 | 14 | 15 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 键 | W | S | A | D | Shift | Ctrl | Q | E | R | F | G | Z | X | C | V | B |

### 0x0102 CHASSIS_CMD (16B) — 主控制帧
| 偏移 | 类型 | 字段 | 单位 | 说明 |
|---|---|---|---|---|
| 0 | u8 | mode | | 见模式表 |
| 1 | u8 | flags | | bit0 ENABLE, bit1 FRICTION 摩擦轮, bit2 FIRE 开火, bit3 AIM 自瞄, bit4 ESTOP |
| 2 | i16 | vx | mm/s | 前进为正，**云台坐标系** |
| 4 | i16 | vy | mm/s | 左移为正，云台坐标系 |
| 6 | i16 | wz | mrad/s | 逆时针为正 (INDEPENDENT 模式有效，其余模式由车端决定) |
| 8 | i16 | yaw | 0.01° | 云台 yaw 目标，世界系绝对角 (-180°~180°) |
| 10 | i16 | pitch | 0.01° | 云台 pitch 目标 |
| 12 | u8 | speed_level | % | 速度档位 |
| 13 | u8 | shoot | | 0 不发射 / 1 单发 / 2 连发 |
| 14 | u16 | reserved | | 0 |

### 0x0201 CAR_STATUS (20B)
| 偏移 | 类型 | 字段 | 单位 |
|---|---|---|---|
| 0 | u8 | mode | |
| 1 | u8 | flags | 同 CHASSIS_CMD |
| 2 | u16 | battery_mv | mV |
| 4 | i16 | vx | mm/s (云台系) |
| 6 | i16 | vy | mm/s |
| 8 | i16 | wz | mrad/s |
| 10 | i16 | heading | 0.01°，底盘航向 |
| 12 | i16 | gimbal_yaw | 0.01° |
| 14 | i16 | gimbal_pitch | 0.01° |
| 16 | u16 | err_code | bit0 电机离线 / bit1 欠压 / bit2 过温 / bit3 失控保护 |
| 18 | i8 | temp | ℃ |
| 19 | u8 | cpu_load | % |

### 0x0202 LINK_STATUS (12B)
| 偏移 | 类型 | 字段 | 说明 |
|---|---|---|---|
| 0 | i8 | rssi | dBm (最近一次收到车端包) |
| 1 | u8 | channel | WiFi 信道 |
| 2 | u8 | peer_online | 1 = 500ms 内收到过车端数据 |
| 3 | u8 | reserved | |
| 4 | u16 | tx_ok | 发送成功累计 (回绕) |
| 6 | u16 | tx_fail | 发送失败累计 |
| 8 | u16 | rx_count | 接收累计 |
| 10 | u16 | loss_permille | 最近 1s 发送失败率 ‰ |

### 0x0301 PARAM_SET (6B) / 0x0302 ACK (4B)
PARAM_SET: `u16 param_id, i32 value`；ACK: `u16 cmd_id, u8 seq, u8 result(0 OK/1 未知参数/2 越界)`

| param_id | 名称 | 单位 | 默认 |
|---|---|---|---|
| 1 | MAX_SPEED | mm/s | 3000 |
| 2 | MAX_WZ | mrad/s | 6000 |
| 3 | SPIN_WZ | mrad/s | 8000 |
| 4 | ACCEL | mm/s² | 6000 |
| 5 | FAILSAFE_MS | ms | 200 |

## 3. 模式

| 值 | 名称 | 底盘行为 | 上位机热键 |
|---|---|---|---|
| 0 | RELAX 无力 | 所有电机输出 0 | V / 1 |
| 1 | FOLLOW 跟随 | 底盘航向 PID 跟随云台 yaw，WASD 在云台系 | Z / 2 |
| 2 | SPIN 小陀螺 | 底盘以 SPIN_WZ 自转，平移仍按云台系 | F (切换) / 3 |
| 3 | INDEPENDENT 独立 | 底盘不跟随，Q/E 控制 wz | X / 4 |
| 4 | PRECISE 精准 | 同 FOLLOW，速度限制为 30% | C / 5 |
| 5 | AUTO 自主 | 车端自主/自瞄逻辑 (保留) | 6 |

## 4. 安全机制 (车端必须实现)

1. **失控保护**：`FAILSAFE_MS` (默认 200 ms) 内未收到合法 `CHASSIS_CMD` → 速度置 0，`err_code bit3` 置位，HEARTBEAT.state=1。
2. **急停锁存**：收到 `ESTOP active=1` 或 `flags.ESTOP` → 锁存急停，只有 `ESTOP active=0` 才能解除。
3. **ENABLE**：`flags.ENABLE=0` 等价于 RELAX。
4. 上位机窗口失焦时自动释放所有按键 (速度归零)。
5. 发射端串口 500 ms 无数据 → 停止转发 (PC 端崩溃保护)，车端随后进入失控保护。

## 5. ESP-NOW 配对

* 默认使用广播地址 `FF:FF:FF:FF:FF:FF` + 固定信道 (默认 1)。
* 车载端收到第一个合法帧后 **锁定** 发送方 MAC，之后只接受该 MAC 的数据并单播回复。
* 正式比赛/多车场景请在两端代码中填写对方 MAC (`PEER_MAC`)。
