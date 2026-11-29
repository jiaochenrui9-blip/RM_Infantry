/*
 * RM-Link 发射端 (Bridge) —— 插在电脑 USB 上的 ESP32
 *
 *   PC  --USB串口(921600)-->  [本板]  --ESP-NOW-->  车载 ESP32
 *   PC  <--------------------  [本板]  <-----------  车载 ESP32
 *
 * 功能:
 *   1. 串口字节流 → 帧解析(CRC 校验) → 一帧一包 ESP-NOW 发出
 *   2. ESP-NOW 收到的帧 → 校验 → 原样写回串口
 *   3. 每 200ms 自己生成 LINK_STATUS(0x0202) 帧给上位机 (RSSI / 丢包 / 计数)
 *
 * 环境: Arduino-ESP32 core 2.x / 3.x 均可 (自动适配回调签名)
 * 板子: ESP32 / ESP32-S3 / ESP32-C3 均可。S3/C3 用原生 USB-CDC 时波特率无意义。
 */
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include "rm_link_protocol.h"

/* ================== 配置 ================== */
#define SERIAL_BAUD   921600
#define WIFI_CHANNEL  1          // 两端必须一致
#define LED_PIN       2          // 板载 LED, 没有可设为 -1
// 车载端 MAC, 全 FF 表示广播 (车端会锁定第一个发送者)。正式使用建议填写真实 MAC。
static uint8_t PEER_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

/* ================== 状态 ================== */
static rml_parser_t g_serialParser;
static uint8_t g_seq = 0;

static volatile uint16_t g_txOk = 0, g_txFail = 0, g_rxCount = 0;
static volatile int8_t   g_rssi = -127;
static volatile uint32_t g_lastPeerRx = 0;

// 最近 64 次发送结果, 用于计算丢包率
static volatile uint64_t g_lossBits = 0;
static volatile uint8_t  g_lossN = 0;

// ESP-NOW 接收回调 → 主循环 的无锁环形队列
struct Pkt { uint8_t len; uint8_t data[RML_MAX_FRAME]; };
#define RXQ_SIZE 16
static Pkt g_rxq[RXQ_SIZE];
static volatile uint8_t g_rxHead = 0, g_rxTail = 0;

/* ================== ESP-NOW 回调 ================== */
static void handleRecv(const uint8_t *mac, const uint8_t *data, int len, int rssi) {
  (void)mac;
  if (len <= 0 || len > RML_MAX_FRAME) return;
  if (!rml_check_frame(data, (size_t)len)) return;
  uint8_t next = (g_rxHead + 1) % RXQ_SIZE;
  if (next == g_rxTail) return;  // 队列满, 丢弃
  g_rxq[g_rxHead].len = (uint8_t)len;
  memcpy(g_rxq[g_rxHead].data, data, len);
  g_rxHead = next;
  g_rxCount++;
  if (rssi > -127) g_rssi = (int8_t)rssi;
  g_lastPeerRx = millis();
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
static void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  handleRecv(info->src_addr, data, len, info->rx_ctrl ? info->rx_ctrl->rssi : -127);
}
#else
static void onRecv(const uint8_t *mac, const uint8_t *data, int len) { handleRecv(mac, data, len, -127); }
#endif

static void handleSent(bool ok) {
  if (ok) g_txOk++; else g_txFail++;
  g_lossBits = (g_lossBits << 1) | (ok ? 0 : 1);
  if (g_lossN < 64) g_lossN++;
}
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
static void onSent(const wifi_tx_info_t *info, esp_now_send_status_t status) { (void)info; handleSent(status == ESP_NOW_SEND_SUCCESS); }
#else
static void onSent(const uint8_t *mac, esp_now_send_status_t status) { (void)mac; handleSent(status == ESP_NOW_SEND_SUCCESS); }
#endif

/* ================== 初始化 ================== */
void setup() {
  Serial.setRxBufferSize(2048);
  Serial.begin(SERIAL_BAUD);
  if (LED_PIN >= 0) pinMode(LED_PIN, OUTPUT);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_ps(WIFI_PS_NONE);  // 关闭省电, 降低延迟
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    while (true) { if (LED_PIN >= 0) digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(100); }
  }
  esp_now_register_recv_cb(onRecv);
  esp_now_register_send_cb(onSent);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, PEER_MAC, 6);
  peer.channel = WIFI_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  rml_parser_init(&g_serialParser);
}

/* ================== 主循环 ================== */
static void sendLinkStatus() {
  rml_link_status_t ls = {};
  bool online = (millis() - g_lastPeerRx) < 500;
  ls.rssi = online ? g_rssi : -127;
  ls.channel = WIFI_CHANNEL;
  ls.peer_online = online ? 1 : 0;
  ls.tx_ok = g_txOk;
  ls.tx_fail = g_txFail;
  ls.rx_count = g_rxCount;
  uint8_t n = g_lossN;
  ls.loss_permille = n ? (uint16_t)(__builtin_popcountll(g_lossBits & (n >= 64 ? ~0ULL : ((1ULL << n) - 1))) * 1000 / n) : 0;
  uint8_t buf[RML_MAX_FRAME];
  size_t len = rml_pack(buf, RML_CMD_LINK_STATUS, &ls, sizeof(ls), g_seq++);
  Serial.write(buf, len);
}

void loop() {
  // 1) 串口 → ESP-NOW
  while (Serial.available()) {
    uint8_t b = (uint8_t)Serial.read();
    if (rml_parser_feed(&g_serialParser, b)) {
      esp_now_send(PEER_MAC, g_serialParser.frame, g_serialParser.frame_len);
    }
  }

  // 2) ESP-NOW → 串口
  while (g_rxTail != g_rxHead) {
    Pkt &p = g_rxq[g_rxTail];
    Serial.write(p.data, p.len);
    g_rxTail = (g_rxTail + 1) % RXQ_SIZE;
  }

  // 3) 链路状态
  static uint32_t lastLs = 0;
  uint32_t now = millis();
  if (now - lastLs >= 200) { lastLs = now; sendLinkStatus(); }

  // 4) LED: 在线常亮, 离线慢闪
  if (LED_PIN >= 0) {
    bool online = (now - g_lastPeerRx) < 500;
    digitalWrite(LED_PIN, online ? HIGH : ((now / 500) & 1));
  }
}
