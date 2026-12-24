# RM-Link 遥控协议 v1.1

两条路，帧完全一样，C 板不分（一次只接一条，都走 USART1 / J30）：

* 上位机 ⇄ 桥端 ESP32 (USB 串口) ⇄ ESP-NOW ⇄ 车端 ESP32 ⇄ UART ⇄ C 板（下图）
* 上位机（只有桌面版）⇄ UDP (Wi-Fi，端口 9000) ⇄ 树莓派上的 `pi_bridge` ⇄ CH340 921600 ⇄ C 板。**一个 UDP 包 = 一整帧**：`pi_bridge` 只按长度把关（9~189 B、0xA5 开头、包长 = data_len + 9，不对就整包丢），见 `Wireless/Pi_Bridge/notes.md`

```
┌────────────┐  USB 串口 921600  ┌──────────────┐   ESP-NOW (2.4G)   ┌──────────────┐  UART 921600   ┌──────────────────┐
│  上位机 PC  │ ───────────────▶ │  桥端 ESP32   │ ─────────────────▶ │  车端 ESP32   │ ─────────────▶ │ C 板 (云台工程)    │
│ (本软件)    │ ◀─────────────── │  (透传)       │ ◀───────────────── │  (透传)       │ ◀───────────── │ pc_link+robot_cmd │
└────────────┘                   └──────────────┘                     └──────────────┘                └──────────────────┘
```

* **同一种帧格式贯穿整条链路**：两块 ESP32 只透传、不看内容（`Wireless/ESP-NOW`），C 板 `Shared/Link/pc_link` 拆帧，`App/robot_cmd` 执行。
* 桥端 ESP32 **自己生成** `LINK_STATUS(0x0202)` 发给 PC，报无线这一段的情况。经树莓派时没有这一帧（`pi_bridge` 不生成任何帧）。
* 命令码和 RM-Tuner（调参上位机）合成一张表，见 `Wireless/ESP-NOW/notes.md`；`0x04xx` 是 RM-Tuner 的调参帧，这里不列。

## 1. 帧结构

全部字段 **小端 (Little-Endian)**，与 RoboMaster 裁判系统串口协议同构，CRC 算法也一致。

| 偏移 | 长度 | 字段 | 说明 |
|---|---|---|---|
| 0 | 1 | SOF | 固定 `0xA5` |
| 1 | 2 | data_len | data 段长度 n。RM-Link 的帧都 ≤ 64，上位机解析器超过 64 当错帧；C 板上限 180（RM-Tuner 的） |
| 3 | 1 | seq | 包序号，发送方自增回绕 |
| 4 | 1 | CRC8 | 对偏移 0–3 计算 |
| 5 | 2 | cmd_id | 命令码 |
| 7 | n | data | 负载 |
| 7+n | 2 | CRC16 | 对偏移 0 – (6+n) 计算 |

帧长 = n + 9。

* **CRC8**：CRC-8/MAXIM，反射多项式 `0x8C`（正序 0x31），初值 `0xFF`，无输出异或。
* **CRC16**：CRC-16/MCRF4XX，反射多项式 `0x8408`（正序 0x1021），初值 `0xFFFF`，无输出异或。

解析器为字节流状态机：找 SOF → 收满 5 字节校验 CRC8 → 按 data_len 收满 → 校验 CRC16。帧头校验失败（或 data_len 超上限）从后面的字节里重新找 SOF。CRC16 错：C 板整帧丢掉；上位机丢掉第一个字节，从后面重新找。

### 示例 (测试向量，`tests/` 中自动校验，C 板的 `pc_link.c` 打出来逐字节一样)

`HEARTBEAT {timestamp=0x12345678, src=0, state=0}`，seq=0：

```
A5 06 00 00 12 01 00 78 56 34 12 00 00 83 16
│  └─len─┘ │  │  └cmd┘ └──timestamp─┘ │  │  └CRC16┘
SOF       seq CRC8                  src state
```

`CHASSIS_CMD {mode=1, flags=0x03, vx=1500, vy=-800, wz=3000, yaw=-17999, pitch=1250, speed_level=60, shoot=2}`，seq=2：

```
A5 10 00 02 35 02 01 01 03 DC 05 E0 FC B8 0B B1 B9 E2 04 3C 02 00 00 F8 B1
```
全部命令的测试向量见 `node tests/protocol.test.js` 输出。

## 2. 命令一览

| cmd_id | 名称 | 方向 | 长度 | 频率 | 说明 |
|---|---|---|---|---|---|
| 0x0001 | HEARTBEAT | PC⇄Car | 6 | 5 Hz | 车端收到 src=0 的心跳，把 timestamp 原样回显 (src=2)，PC 计算 RTT |
| 0x0002 | ESTOP | PC→Car | 2 | 事件+补发 | 急停 / 解除，车端回 ACK |
| 0x0102 | CHASSIS_CMD | PC→Car | 16 | 50 Hz | **控制帧**（C 板里叫 ROBOT），上位机已完成键鼠→速度解算 |
| 0x0201 | CAR_STATUS | Car→PC | 20 | 20 Hz | 状态 |
| 0x0202 | LINK_STATUS | Bridge→PC | 12 | 5 Hz | 无线链路质量 (桥端生成) |
| 0x0407 | ACK | Car→PC | 4 | 事件 | 应答，和 RM-Tuner 共用；C 板只应答 ESTOP |

删掉的：`0x0101` RC_INPUT（原始键鼠）、`0x0301` PARAM_SET（MAX_SPEED 这类参数）、`0x0302` ACK（并进 0x0407）。

### 0x0001 HEARTBEAT (6B)
| 偏移 | 类型 | 字段 | 说明 |
|---|---|---|---|
| 0 | u32 | timestamp | 发送方 ms 时间戳 |
| 4 | u8 | src | 0=PC 2=Car |
| 5 | u8 | state | 上位机发：急停时 2，否则 0。C 板回：0 云台在闭环 / 2 无力。Gimbal_test_JM 看云台的实际模式（RM-Tuner 调参时没有控制帧，CAR_STATUS 的 mode 是 0，云台也可能在闭环）；另外两个云台工程按 mode 报，mode 是 0 就是 2 |

### 0x0002 ESTOP (2B)
| 偏移 | 类型 | 字段 | 说明 |
|---|---|---|---|
| 0 | u8 | active | 1=急停 0=解除 |
| 1 | u8 | reason | 0 手动（C 板不看） |

### 0x0102 CHASSIS_CMD (16B) — 控制帧
| 偏移 | 类型 | 字段 | 单位 | 说明 |
|---|---|---|---|---|
| 0 | u8 | mode | | 见模式表 |
| 1 | u8 | flags | | bit0 ENABLE, bit1 FRICTION 摩擦轮, bit2 FIRE 开火, bit4 ESTOP；bit3 不用 |
| 2 | i16 | vx | mm/s | 沿枪口为正，**云台坐标系** |
| 4 | i16 | vy | mm/s | 枪口左边为正，云台坐标系 |
| 6 | i16 | wz | mrad/s | C 板不用，上位机发 0 |
| 8 | i16 | yaw | 0.01° | 云台 yaw 对地目标 (-180°~180°) |
| 10 | i16 | pitch | 0.01° | 云台 pitch 目标，抬头为正，和 CAR_STATUS.gimbal_pitch 同一种角：Gimbal_test_JM 是编码器角，Gimbal_test_RS05、Gimbal_F405_JM 是对地角 |
| 12 | u8 | speed_level | % | 速度档位，上位机已经乘进 vx、vy |
| 13 | u8 | shoot | | 上位机开火时发 2；C 板不看，开火位按住就一直拨 |
| 14 | u16 | reserved | | 0 |

### 0x0201 CAR_STATUS (20B)
| 偏移 | 类型 | 字段 | 单位 | C 板 |
|---|---|---|---|---|
| 0 | u8 | mode | | 整车实际在执行的模式，无力时 0 |
| 1 | u8 | flags | | 只填 ENABLE（在控制中）、ESTOP（急停锁着） |
| 2 | u16 | battery_mv | mV | 0 |
| 4 | i16 | vx | mm/s | 0 |
| 6 | i16 | vy | mm/s | 0 |
| 8 | i16 | wz | mrad/s | 0 |
| 10 | i16 | heading | 0.01° | 底盘对地航向 |
| 12 | i16 | gimbal_yaw | 0.01° | 云台 yaw 对地角 |
| 14 | i16 | gimbal_pitch | 0.01° | 云台 pitch，和控制帧的 pitch 同一种角 |
| 16 | u16 | err_code | | bit0 电机离线（云台 2 台、发射 3 台有一台不在线）；bit1~3 不填 |
| 18 | i8 | temp | ℃ | 0 |
| 19 | u8 | cpu_load | % | 0 |

### 0x0202 LINK_STATUS (12B)
| 偏移 | 类型 | 字段 | 说明 |
|---|---|---|---|
| 0 | i8 | rssi | dBm (最近一次收到车端包；断开 -127) |
| 1 | u8 | channel | WiFi 信道 |
| 2 | u8 | peer_online | 1 = 500ms 内收到过车端 ESP32 的包（和 C 板在不在无关） |
| 3 | u8 | reserved | |
| 4 | u16 | tx_ok | 发送成功累计 (回绕) |
| 6 | u16 | tx_fail | 发送失败累计 |
| 8 | u16 | rx_count | 接收累计 |
| 10 | u16 | loss_permille | 最近 64 次发送的失败率 ‰（桥 → 车方向） |

### 0x0407 ACK (4B)
`u16 cmd_id, u8 seq, u8 result`：被应答帧的命令码和 seq，result 0 = OK。C 板收到 ESTOP 就回一帧。

## 3. 模式

| 值 | 名称 | 底盘行为 | 上位机热键 |
|---|---|---|---|
| 0 | RELAX 无力 | 云台、底盘、发射都无力 | V / 1 |
| 1 | FOLLOW 跟随 | 底盘跟随云台 yaw，WASD 在云台系 | Z / 2 |
| 2 | SPIN 小陀螺 | 底盘定速自转（转速在底盘板 `chassis_config.h`），平移仍按云台系 | F (切换) / 3 |
| 3 | INDEPENDENT 不跟随 | 底盘不转，平移仍按云台系 | X / 4 |

G 在 跟随 → 小陀螺 → 不跟随 之间循环。C 板 mode 1~4 才动，别的值当无力；4 是 PRECISE（协议里定的是限速 30% 的跟随），C 板没做限速、当跟随，上位机不发。

## 4. 安全机制

1. **失控保护**：C 板 100 ms（`PC_LINK_TIMEOUT_MS`）没收到控制帧 → 整车无力，回的模式是 0、心跳 state=2。
2. **急停锁存**：收到 `ESTOP active=1` 或控制帧带 `flags.ESTOP` → 锁存，只有 `ESTOP active=0` 能解除。上位机按急停 / 解除时先连发 3 帧；这次连接里按过以后，车回的急停位和这边对不上就每个控制周期补发一帧。进急停时上位机模式切回无力，解除后要重新选模式。连上时车上急停还锁着，上位机也进急停。
3. **ENABLE**：`flags.ENABLE=0` 等价于 RELAX。C 板另外要 IMU 有效（升温、标定完）、云台实际在 IMU 模式才动：电机掉过线时云台锁在无力，要先让车无力一次（选无力或急停）才解开。
4. **车没回 ENABLE 时**，上位机速度给 0、云台目标跟着车回的实际角走，车一进闭环不跳。
5. 上位机窗口失焦时自动释放所有按键 (速度归零)。

## 5. ESP-NOW 配对

见 `Wireless/ESP-NOW/notes.md`（心跳自动配对、信道、空口包格式）。
