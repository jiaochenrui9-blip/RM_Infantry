# RM-Link（Upper_Computer）笔记

> 控制上位机：键鼠 / 手柄 → 0x0102 控制帧，经桥端 ESP32 ═ESP-NOW═ 车端 ESP32 → C 板 USART1（921600）。帧格式、合并后的命令码表见 `Wireless/ESP-NOW/notes.md`；C 板这头是 `Shared/Link/pc_link` + 云台工程的 `App/robot_cmd`（`Gimbal_test_RS05` 一直在编，`Gimbal_test_JM` 12-21 切回来了）。跨模块约定见 `RM_Infantry/notes.md`。
> 最后更新：2026-12-21 按 Gimbal_test_JM 现在的 C 板改成 v1.1（模式、参数、急停、状态栏、曲线、模拟车、测试），只在模拟车上跑过，没上车，见最后一节。

## 当前状态

- 前端是 `index.html` + `js/`（`protocol.js` 协议、`transport.js` 串口和模拟车、`input.js` 键鼠手柄、`app.js` 解算和界面）。
- 桌面版 12-21 重新打包成 v1.1：`dist/RM-Link-1.1.0-portable.exe`（免安装）、`dist/RM-Link-1.1.0-setup.exe`（安装包），electron 45.5.0、electron-builder 26.18.0，没签名。只核对了包里的页面、`package.json`、`protocol.js` 是 v1.1 的，exe 没双击运行过。旧的 `RM-Link-1.0.0-portable.exe`（11-29，v1.0 协议）还在 `dist/`，别用。
  - 打包：`npm install --no-save --no-package-lock electron@45.5.0`（electron 定在 `%LOCALAPPDATA%\electron\Cache` 里缓存的 45.5.0，不用再下 electron，18 s；不改 `package.json`、不生成 lock），再 `npm run dist:win`（约 3.5 分钟）。`node_modules/`、`dist/` 在根目录 `.gitignore` 里。
- 传输只有「模拟车」和「串口 → ESP32 发射端」。Pi_Bridge 的「UDP → Muse Pi」是 Pi_Bridge 第 4 步，还没做（见 `Wireless/Pi_Bridge/notes.md`）。
- 上板：11-29 v1.0 和 Gimbal_test_RS05 两个方向都通，没使能（见 `Gimbal/Gimbal_test_RS05/notes.md` 11-29 那几节）。v1.1 还没接过真串口。
- 测试 `node tests/protocol.test.js`（32 项）：
  - [4] 用主机 gcc 把 `tests/c_vectors.c` 和 C 板的 `Shared/Link/pc_link.c` 编在一起比对：C 打的帧和 JS 逐字节一样，C 板能从带噪声、带坏帧的流里解出 JS 打的控制帧、心跳、急停。
  - gcc 不在 PATH 里就设环境变量 `CC`，比如 CLion 自带的 `C:/Program Files/JetBrains/CLion 2026.1/bin/mingw/bin/gcc.exe`。测试会把它的目录加进子进程的 PATH，不加的话 cc1 找不到 DLL，一声不吭地失败。
  - [5] 还查 `firmware/` 下三份旧 Arduino 版头文件一致。那套已经被 `Wireless/ESP-NOW` 取代，里面还是 0x0101 / 0x0301 / 0x0302 的旧协议，不跟着改。

## 2026-12-21 按 C 板改成 v1.1

先对照 Gimbal_test_JM 的 `robot_cmd.c`、`gimbal_config.h`、Chassis_JM 的 `chassis_config.h` 逐项核对，再改。原来的问题和改法：

1. **目标同步**：原来只在上位机自己选了无力或急停时，才拿 CAR_STATUS 的云台角同步 yaw / pitch 目标。下面几种情况车回的是无力，上位机照样累加鼠标：选了 AUTO（固件当无力）；IMU 升温或标定时就选了模式；云台电机掉过线被锁住；急停只锁在车端。车一进闭环，云台就转到攒下来的目标。
   - 改成 `controlTick` 里分两层：`want` 是这边选了模式、没急停，控制帧带 ENABLE；`control` 是车也回了 ENABLE。
   - 没有 `control` 时速度给 0，目标跟着车回的实际角走。yaw 按 `wrap180` 的差值累加，目标保持连续，不会跳 360°。
2. **pitch 目标范围**：原来是 −20° ~ +35°，固件软限位是编码器角 −10.8° ~ +5.8°，多出来的是死区。改成 `app.js` 的 `PITCH_MIN` / `PITCH_MAX`，和 `gimbal_config.h` 一样；改软限位时两边要一起改。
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

- 网页版切到后台时，浏览器可能把定时器降频，控制帧跟着降、车会一会儿有力一会儿无力（推的，没试）；exe 的 `electron/main.js` 设了 `backgroundThrottling: false`。
- C 板还缺、要改 `robot_cmd.c` 的（模块接口，先定接口、自己写第一版）：
  - CAR_STATUS 的 flags 按发射实际模式填 FRICTION / FIRE；
  - err_code 加位：IMU 未就绪（`RobotCmd_Update` 里有 `imu->valid`）、云台锁住要先无力；发射离线和云台离线分开。
  - 有了这些，横幅能说准原因，「摩擦轮」状态也能显示回来。
- pitch 的角：Gimbal_test_JM 上 pitch 目标和 CAR_STATUS.gimbal_pitch 都是编码器角，Gimbal_test_RS05、Gimbal_F405_JM 是对地角。RM-Link 两种都按「目标和车回的是同一种角」处理；但 `PITCH_MIN` / `PITCH_MAX`（−10.8° ~ +5.8°）是 JM 版的软限位，接别的云台工程要跟着改。
- 固件这头：
  - 切回 robot_cmd 以后，`tools/` 的脚本都用不了（都要 `gimbal_test`，`gimbal_watch.py` 启动时找不到这个符号就退出）。
  - yaw 加速度前馈遇到台阶目标会在 ±0.43 A 之间跳（仿真看到的，没上板）；正弦测试要 test_cmd 固件。
  - JM 的 CLEAR_FAULT 没做，出力时 C 板复位会闩锁，只能断电。
  - 发射 3000 / 1000 rpm 没验过。
  - 云台斜坡最快 100 °/s。
  - RM-Tuner 现在只有急停和心跳能用。
  - 详见 `Gimbal/Gimbal_test_JM/notes.md`。

## 2026-12-21 加手柄方案（墨将 彩虹2 PRO）

在 v1.1 上加了一个可选的操控方案，选「键鼠」时和原来一模一样（原来的辅助手柄映射也没动）。

- 新文件 `js/gamepad.js`：只认 Gamepad API 的 `standard` 映射（XInput）；圆形死区 + expo 曲线；按键的按下 / 松开 / 长按（800 ms）事件；断开时补松开；震动。`tests/gamepad.test.js` 27 项，用假手柄对象测，`npm test` 跟在协议测试后面跑。
- `app.js`：`cfg.scheme`（`kbm` / `pad`，`?scheme=pad` 也行），新配置键 `padYaw` `padPitch` `padDz` `padExpo` `padInvY` `rumble`。手柄方案的输入并进原来的 `controlTick`，`want` / `control`、pitch 软限位、急停这些都照旧走。
- 键位：RB（M2）开火、LB（M1）瞄准（云台速率 ×0.5，C 板没有自瞄位）、L3 / R3（M3 / M4）加速 / 减速、A 摩擦轮、Y 小陀螺、X 无力 ⇄ 原来的模式（原来是循环切模式，← → 和 Y 已经覆盖了，改成无力；无力时再按回到进无力前的模式，含小陀螺，开机是跟随）、B 回中、十字 ↑↓ 档位 ←→ 跟随 / 不跟随、View 急停（急停中长按解除）、Menu 使能（长按无力）。LT / RT 底盘左转 / 右转：发控制帧的 wz（`padWz`，默认 3000 mrad/s），云台不动；现在的 C 板不用 wz、0x110 也没有 wz 字段，要固件改了才转。
- 安全：手柄断开或变成非 standard 映射时切无力；`document.hidden` 时手柄输入当作零；急停和 Menu 的长按要看按下那一刻的状态，按下触发急停后继续按住不会解除。
- `input.js` 只改了一处：VirtualStick 在画布被隐藏（宽 0）时不画，原来会抛异常把整个面板刷新打断（手柄方案下虚拟摇杆卡片是隐藏的）。
- 资源的 `?v=` 改成 `1.1.0-pad5`，免得浏览器用缓存里的旧 `app.js`；`package.json` 版本没改，`dist/` 里的 exe 还是没有手柄方案的，要重新打包。
- 在内置浏览器里用假手柄 + 模拟车走过一遍：使能、摩擦轮、平移、RB 开火、LB 减速、pitch 贴 +5.8°、LT / RT 发 wz 不动云台、急停进入 / 长按解除 / 再使能、Menu 长按无力、拔手柄切无力。没接真手柄、没上车。
- `node tests/protocol.test.js` 的 [4] 在这个目录跑不过：它按 `../../../Shared/Link` 找 C 板的 `pc_link.c`，这个文件夹不在 RM_Infantry 里面（改之前就是这样）。

### 12-21 上车试过以后改的

- 松开右摇杆云台还接着转、底盘跟着转，响应发肉：手柄 yaw 默认 240 °/s，固件云台斜坡最快 100 °/s（`GIMBAL_RAMP_DEG_PER_MS 0.1`），目标越攒越远，松手后还要追。改成：`padYaw` 默认 100、滑条上限 100（`padPitch` 默认 60、上限 100）；手柄方案下目标最多领先车回的实际角 yaw 12°、pitch 6°（`PAD_YAW_LEAD` / `PAD_PITCH_LEAD`）。模拟车上满推 1 s 松手：原来还转一百多度，现在约 7.5°；反向约 80 ms 开始动；满推 1 s 照样转约 95°。
- LT / RT 改成底盘 wz（原来转的是云台），见上面键位。
- 手柄卡片加了一行原始读数（摇杆、扳机、wz），排查漂移用。
- 资源 `?v=` 改成 `1.1.0-pad5`。网页版换了文件以后浏览器可能还拿缓存的 `index.html`，按 Ctrl+F5 刷新。

