/*
 * RM-Link 车载端 (Car) —— 装在车上的 ESP32
 *
 *   发射端 ESP32 --ESP-NOW--> [本板] --> 电机驱动 (示例: 麦轮逆解 + PWM 接口桩)
 *                                    \-> (可选) UART 原样转发给 STM32/RM C 板
 *
 * 实现:
 *   - 帧校验 / 发送方 MAC 锁定 (配对)
 *   - 模式逻辑: 无力 / 跟随 / 小陀螺 / 独立 / 精准 / 自主(保留)
 *   - 失控保护 (FAILSAFE_MS 内无 CHASSIS_CMD → 停车)、急停锁存
 *   - 心跳回显 (上位机测 RTT)、参数设置 + ACK、20Hz CAR_STATUS 回传
 *
 * 需要你接入的硬件相关函数 (搜索 TODO):
 *   motorOutput()    —— 4 个轮子的目标转速 → 你的电机驱动
 *   readGyroZ()      —— 陀螺仪 z 轴角速度 (没有就用指令值估计)
 *   readBatteryMv()  —— 电池电压
 */
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include <math.h>
#include "rm_link_protocol.h"

/* ================== 配置 ================== */
#define WIFI_CHANNEL     1
#define LED_PIN          2
#define FORWARD_TO_UART  0        // 1 = 把收到的帧原样通过 Serial2 转发给主控 (STM32)
#define UART_TX_PIN      17
#define UART_RX_PIN      16
#define BATTERY_ADC_PIN  -1       // 电池分压 ADC 引脚, -1 = 不读取
#define BATTERY_DIVIDER  11.0f    // 分压比

// 发射端 MAC; 全 FF = 自动锁定第一个合法发送者
static uint8_t BRIDGE_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// 底盘几何 (麦轮)
#define WHEEL_RADIUS_M   0.076f
#define HALF_WHEELBASE_M 0.20f    // 前后轮距/2
#define HALF_TRACK_M     0.20f    // 左右轮距/2

/* ================== 参数 (可被 PARAM_SET 修改) ================== */
static int32_t P_MAX_SPEED = 3000;   // mm/s
static int32_t P_MAX_WZ    = 6000;   // mrad/s
static int32_t P_SPIN_WZ   = 8000;   // mrad/s
static int32_t P_ACCEL     = 6000;   // mm/s^2
static int32_t P_FAILSAFE  = 200;    // ms

/* ================== 状态 ================== */
static rml_chassis_cmd_t g_cmd = {};
static uint32_t g_lastCmdMs = 0;
static bool g_haveCmd = false;
static bool g_estop = false;
static bool g_peerLocked = false;
static uint8_t g_peer[6];
static uint8_t g_seq = 0;

// 车辆状态 (云台坐标系速度; 角度单位 rad)
static float g_vx = 0, g_vy = 0, g_wz = 0;      // 当前输出 (斜坡后)
static float g_heading = 0;                      // 底盘航向 (世界系)
static float g_gYaw = 0, g_gPitch = 0;           // 云台角 (世界系) —— 无云台时等于目标

// ESP-NOW 回调 → loop 环形队列
struct Pkt { uint8_t len; uint8_t mac[6]; uint8_t data[RML_MAX_FRAME]; };
#define RXQ_SIZE 16
static Pkt g_rxq[RXQ_SIZE];
static volatile uint8_t g_rxHead = 0, g_rxTail = 0;

#if FORWARD_TO_UART
HardwareSerial &MainCtrl = Serial2;
#endif

/* ================== 工具 ================== */
static inline float wrapPi(float a) { while (a > PI) a -= 2 * PI; while (a < -PI) a += 2 * PI; return a; }
static inline float approachf(float cur, float tgt, float step) { return cur < tgt ? fminf(tgt, cur + step) : fmaxf(tgt, cur - step); }
static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

/* ================== TODO: 硬件接口 ================== */
// 输入: 四轮线速度 m/s (左前, 右前, 左后, 右后), 正值 = 推动车辆向前
static void motorOutput(float fl, float fr, float rl, float rr) {
  // TODO: 换成你的电机驱动 (PWM / CAN 电调 / DShot ...)
  // 例: rpm = v / (2*PI*WHEEL_RADIUS_M) * 60
  (void)fl; (void)fr; (void)rl; (void)rr;
}
static float readGyroZ() {
  // TODO: 返回 IMU z 轴角速度 rad/s; 无 IMU 时用输出值估计
  return g_wz;
}
static uint16_t readBatteryMv() {
#if BATTERY_ADC_PIN >= 0
  return (uint16_t)(analogReadMilliVolts(BATTERY_ADC_PIN) * BATTERY_DIVIDER);
#else
  return 24000;
#endif
}

/* ================== ESP-NOW ================== */
static void handleRecv(const uint8_t *mac, const uint8_t *data, int len) {
  if (len <= 0 || len > RML_MAX_FRAME) return;
  uint8_t next = (g_rxHead + 1) % RXQ_SIZE;
  if (next == g_rxTail) return;
  Pkt &p = g_rxq[g_rxHead];
  p.len = (uint8_t)len;
  memcpy(p.mac, mac, 6);
  memcpy(p.data, data, len);
  g_rxHead = next;
}
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
static void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) { handleRecv(info->src_addr, data, len); }
#else
static void onRecv(const uint8_t *mac, const uint8_t *data, int len) { handleRecv(mac, data, len); }
#endif

static void addPeer(const uint8_t *mac) {
  if (esp_now_is_peer_exist(mac)) return;
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, mac, 6);
  peer.channel = WIFI_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  esp_now_add_peer(&peer);
}

static void sendFrame(uint16_t cmd, const void *data, uint16_t len) {
  if (!g_peerLocked) return;
  uint8_t buf[RML_MAX_FRAME];
  size_t n = rml_pack(buf, cmd, data, len, g_seq++);
  esp_now_send(g_peer, buf, n);
}

/* ================== 命令处理 ================== */
static void handleFrame(const uint8_t *frame, size_t flen) {
  uint16_t cmd = (uint16_t)(frame[5] | (frame[6] << 8));
  uint16_t len = (uint16_t)(frame[1] | (frame[2] << 8));
  uint8_t seq = frame[3];
  const uint8_t *d = frame + 7;

#if FORWARD_TO_UART
  MainCtrl.write(frame, flen);
#else
  (void)flen;
#endif

  switch (cmd) {
    case RML_CMD_CHASSIS_CMD:
      if (len >= sizeof(rml_chassis_cmd_t)) {
        memcpy(&g_cmd, d, sizeof(g_cmd));
        g_lastCmdMs = millis();
        g_haveCmd = true;
        if (g_cmd.flags & RML_FLAG_ESTOP) g_estop = true;
      }
      break;
    case RML_CMD_ESTOP:
      if (len >= sizeof(rml_estop_t)) g_estop = ((const rml_estop_t *)d)->active != 0;
      break;
    case RML_CMD_HEARTBEAT:
      if (len >= sizeof(rml_heartbeat_t)) {
        rml_heartbeat_t hb;
        memcpy(&hb, d, sizeof(hb));
        hb.src = 2;
        hb.state = g_estop ? 2 : ((millis() - g_lastCmdMs > (uint32_t)P_FAILSAFE) ? 1 : 0);
        sendFrame(RML_CMD_HEARTBEAT, &hb, sizeof(hb));
      }
      break;
    case RML_CMD_PARAM_SET:
      if (len >= sizeof(rml_param_set_t)) {
        rml_param_set_t ps;
        memcpy(&ps, d, sizeof(ps));
        rml_ack_t ack = {RML_CMD_PARAM_SET, seq, 0};
        switch (ps.param_id) {
          case RML_PARAM_MAX_SPEED:   if (ps.value > 0 && ps.value <= 10000) P_MAX_SPEED = ps.value; else ack.result = 2; break;
          case RML_PARAM_MAX_WZ:      if (ps.value > 0 && ps.value <= 20000) P_MAX_WZ = ps.value; else ack.result = 2; break;
          case RML_PARAM_SPIN_WZ:     if (ps.value > 0 && ps.value <= 20000) P_SPIN_WZ = ps.value; else ack.result = 2; break;
          case RML_PARAM_ACCEL:       if (ps.value > 0 && ps.value <= 50000) P_ACCEL = ps.value; else ack.result = 2; break;
          case RML_PARAM_FAILSAFE_MS: if (ps.value >= 50 && ps.value <= 2000) P_FAILSAFE = ps.value; else ack.result = 2; break;
          default: ack.result = 1;
        }
        sendFrame(RML_CMD_ACK, &ack, sizeof(ack));
      }
      break;
    case RML_CMD_RC_INPUT:
      // 原始键鼠: 如需在车端实现自定义按键功能, 在此解析 rml_rc_input_t
      break;
    default: break;
  }
}

/* ================== 控制 ================== */
static void controlStep(float dt) {
  bool failsafe = !g_haveCmd || (millis() - g_lastCmdMs > (uint32_t)P_FAILSAFE);
  bool active = !failsafe && !g_estop && (g_cmd.flags & RML_FLAG_ENABLE) && g_cmd.mode != RML_MODE_RELAX;

  float maxV = P_MAX_SPEED / 1000.0f, maxW = P_MAX_WZ / 1000.0f;
  float tvx = 0, tvy = 0, twz = 0;
  if (active) {
    tvx = clampf(g_cmd.vx / 1000.0f, -maxV, maxV);
    tvy = clampf(g_cmd.vy / 1000.0f, -maxV, maxV);
    if (g_cmd.mode == RML_MODE_PRECISE) { tvx *= 0.3f; tvy *= 0.3f; }

    // 云台目标 (本示例无云台电机: 认为云台立即到位; 有云台时换成编码器/IMU 实测值)
    g_gYaw = wrapPi(g_cmd.yaw / 100.0f * DEG_TO_RAD);
    g_gPitch = g_cmd.pitch / 100.0f * DEG_TO_RAD;

    switch (g_cmd.mode) {
      case RML_MODE_FOLLOW:
      case RML_MODE_PRECISE:
      case RML_MODE_AUTO:
        twz = clampf(6.0f * wrapPi(g_gYaw - g_heading), -maxW, maxW);  // 跟随 P 控制
        break;
      case RML_MODE_SPIN:
        twz = P_SPIN_WZ / 1000.0f;
        break;
      case RML_MODE_INDEPENDENT:
        twz = clampf(g_cmd.wz / 1000.0f, -maxW, maxW);
        break;
    }
  }
  float acc = P_ACCEL / 1000.0f * (active ? 1.0f : 2.5f);  // 失能时更快刹停
  g_vx = approachf(g_vx, tvx, acc * dt);
  g_vy = approachf(g_vy, tvy, acc * dt);
  g_wz = approachf(g_wz, twz, 25.0f * dt);
  g_heading = wrapPi(g_heading + readGyroZ() * dt);

  // 云台系速度 → 底盘系速度 (旋转 -(heading - gimbalYaw))
  float rel = g_gYaw - g_heading;
  float c = cosf(rel), s = sinf(rel);
  float bvx = g_vx * c - g_vy * s;
  float bvy = g_vx * s + g_vy * c;

  // 麦轮逆运动学 (X 型安装)
  float k = HALF_WHEELBASE_M + HALF_TRACK_M;
  float fl = bvx - bvy - k * g_wz;
  float fr = bvx + bvy + k * g_wz;
  float rl = bvx + bvy - k * g_wz;
  float rr = bvx - bvy + k * g_wz;
  if (!active && fabsf(g_vx) < 1e-3f && fabsf(g_vy) < 1e-3f && fabsf(g_wz) < 1e-3f) fl = fr = rl = rr = 0;
  motorOutput(fl, fr, rl, rr);
}

static void sendStatus() {
  bool failsafe = !g_haveCmd || (millis() - g_lastCmdMs > (uint32_t)P_FAILSAFE);
  bool active = !failsafe && !g_estop && (g_cmd.flags & RML_FLAG_ENABLE) && g_cmd.mode != RML_MODE_RELAX;
  rml_car_status_t s = {};
  s.mode = g_cmd.mode;
  s.flags = (active ? RML_FLAG_ENABLE : 0) | (g_cmd.flags & (RML_FLAG_FRICTION | RML_FLAG_FIRE | RML_FLAG_AIM)) | (g_estop ? RML_FLAG_ESTOP : 0);
  s.battery_mv = readBatteryMv();
  s.vx = (int16_t)(g_vx * 1000);
  s.vy = (int16_t)(g_vy * 1000);
  s.wz = (int16_t)(g_wz * 1000);
  s.heading = (int16_t)(g_heading * RAD_TO_DEG * 100);
  s.gimbal_yaw = (int16_t)(g_gYaw * RAD_TO_DEG * 100);
  s.gimbal_pitch = (int16_t)(g_gPitch * RAD_TO_DEG * 100);
  s.err_code = (failsafe ? (1u << 3) : 0) | (s.battery_mv < 22200 ? (1u << 1) : 0);
  s.temp = (int8_t)temperatureRead();
  s.cpu_load = 0;
  sendFrame(RML_CMD_CAR_STATUS, &s, sizeof(s));
}

/* ================== 初始化 / 主循环 ================== */
void setup() {
  Serial.begin(115200);
  if (LED_PIN >= 0) pinMode(LED_PIN, OUTPUT);
#if FORWARD_TO_UART
  MainCtrl.begin(921600, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
#endif
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  Serial.print("[car] MAC: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) { Serial.println("esp_now_init failed"); ESP.restart(); }
  esp_now_register_recv_cb(onRecv);

  static const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  if (memcmp(BRIDGE_MAC, BCAST, 6) != 0) { memcpy(g_peer, BRIDGE_MAC, 6); addPeer(g_peer); g_peerLocked = true; }
}

void loop() {
  // 1) 处理收到的包
  while (g_rxTail != g_rxHead) {
    Pkt &p = g_rxq[g_rxTail];
    size_t flen = rml_check_frame(p.data, p.len);
    if (flen) {
      if (!g_peerLocked) {  // 自动配对: 锁定第一个合法发送者
        memcpy(g_peer, p.mac, 6); addPeer(g_peer); g_peerLocked = true;
        Serial.printf("[car] paired with %02X:%02X:%02X:%02X:%02X:%02X\n", p.mac[0], p.mac[1], p.mac[2], p.mac[3], p.mac[4], p.mac[5]);
      }
      if (memcmp(p.mac, g_peer, 6) == 0) handleFrame(p.data, flen);
    }
    g_rxTail = (g_rxTail + 1) % RXQ_SIZE;
  }

  // 2) 1kHz 控制
  static uint32_t lastUs = micros();
  uint32_t nowUs = micros();
  if (nowUs - lastUs >= 1000) {
    controlStep((nowUs - lastUs) / 1e6f);
    lastUs = nowUs;
  }

  // 3) 20Hz 状态回传
  static uint32_t lastSt = 0;
  uint32_t now = millis();
  if (now - lastSt >= 50) { lastSt = now; sendStatus(); }

  // 4) LED: 正常常亮 / 失控保护快闪 / 急停慢闪
  if (LED_PIN >= 0) {
    bool fs = now - g_lastCmdMs > (uint32_t)P_FAILSAFE;
    digitalWrite(LED_PIN, g_estop ? ((now / 500) & 1) : fs ? ((now / 100) & 1) : HIGH);
  }
}
