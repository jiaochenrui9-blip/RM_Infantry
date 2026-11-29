/*
 * RM-Tuner 发射端 (Bridge) —— 插在电脑 USB 上的经典 ESP32
 *
 * 链路结构：
 *   PC (RM-Tuner.exe, 921600 8N1) <--USB串口--> [本板 ESP32] <--ESP-NOW--> 车载 ESP32
 *
 * 主要功能：
 *   1. 串口字节流解析（CRC 校验）后逐帧经 ESP-NOW 发送到车载端
 *   2. ESP-NOW 收到车载端调参应答/波形帧，校验后原样写回 PC 串口
 *   3. 每 200 ms 自发一帧 RMT_CMD_LINK_STATUS (0x0202) 向 PC 汇报 RSSI/丢包率
 *
 * 说明：
 *   - 默认 WiFi 信道为 6，与控制上位机 RM-Link（信道 1）错开，避免同场无线干扰
 *   - 适配经典 ESP32（ESP32-WROOM / DevKit V1），兼容 Arduino-ESP32 core 2.x 与 3.x
 */
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include "rm_tuner_protocol.h"

/* ==================== 用户配置 ==================== */
#define SERIAL_BAUD   921600      /* 串口波特率（经典 ESP32 CP2102/CH340 均支持） */
#define WIFI_CHANNEL  6           /* 调参遥传独立信道（与控制上位机信道 1 区分） */
#define LED_PIN       2           /* 经典 ESP32 板载蓝灯 GPIO2，无 LED 可设为 -1 */

/* 车载端 ESP32 MAC 地址；全 FF 表示广播，车载端自动锁定首个合法发送方。
   多台车同时调试时，建议改为车载端串口打印的真实 MAC 地址。 */
static uint8_t PEER_MAC[6] =
{
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};

/* ==================== 运行状态 ==================== */
static rmt_parser_t g_serialParser;
static uint8_t g_seq = 0;

static volatile uint16_t g_txOk = 0;
static volatile uint16_t g_txFail = 0;
static volatile uint16_t g_rxCount = 0;
static volatile int8_t   g_rssi = -127;
static volatile uint32_t g_lastPeerRx = 0;

/* 最近 64 次发送结果位图，用于统计实时丢包率 */
static volatile uint64_t g_lossBits = 0;
static volatile uint8_t  g_lossN = 0;

/* ESP-NOW 接收回调 -> loop 主循环的无锁环形缓冲区（容纳高频波形） */
struct Pkt
{
    uint8_t len;
    uint8_t data[RMT_MAX_FRAME];
};

#define RXQ_SIZE 32
static Pkt g_rxq[RXQ_SIZE];
static volatile uint8_t g_rxHead = 0;
static volatile uint8_t g_rxTail = 0;

/* ==================== ESP-NOW 回调 ==================== */
static void handleRecv(const uint8_t *mac, const uint8_t *data, int len, int rssi)
{
    (void)mac;
    if ((len <= 0) || (len > (int)RMT_MAX_FRAME))
    {
        return;
    }
    if (!rmt_check_frame(data, (size_t)len))
    {
        return;
    }
    uint8_t next = (uint8_t)((g_rxHead + 1U) % RXQ_SIZE);
    if (next == g_rxTail)
    {
        return;  /* 队列满则丢弃最晚到达的包，防止阻塞 WiFi 任务 */
    }
    g_rxq[g_rxHead].len = (uint8_t)len;
    memcpy(g_rxq[g_rxHead].data, data, (size_t)len);
    g_rxHead = next;
    g_rxCount++;
    if (rssi > -127)
    {
        g_rssi = (int8_t)rssi;
    }
    g_lastPeerRx = millis();
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
static void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    int rssi = (info->rx_ctrl != NULL) ? info->rx_ctrl->rssi : -127;
    handleRecv(info->src_addr, data, len, rssi);
}
#else
static void onRecv(const uint8_t *mac, const uint8_t *data, int len)
{
    handleRecv(mac, data, len, -127);
}
#endif

static void handleSent(bool ok)
{
    if (ok)
    {
        g_txOk++;
    }
    else
    {
        g_txFail++;
    }
    g_lossBits = (g_lossBits << 1) | (ok ? 0ULL : 1ULL);
    if (g_lossN < 64U)
    {
        g_lossN++;
    }
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
static void onSent(const wifi_tx_info_t *info, esp_now_send_status_t status)
{
    (void)info;
    handleSent(status == ESP_NOW_SEND_SUCCESS);
}
#else
static void onSent(const uint8_t *mac, esp_now_send_status_t status)
{
    (void)mac;
    handleSent(status == ESP_NOW_SEND_SUCCESS);
}
#endif

/* ==================== 上报无线链路状态 ==================== */
static void sendLinkStatus(void)
{
    rmt_link_status_t ls = {};
    bool online = ((millis() - g_lastPeerRx) < 600U);
    ls.rssi = online ? g_rssi : -127;
    ls.channel = WIFI_CHANNEL;
    ls.peer_online = online ? 1U : 0U;
    ls.tx_ok = g_txOk;
    ls.tx_fail = g_txFail;
    ls.rx_count = g_rxCount;

    uint8_t n = g_lossN;
    if (n > 0U)
    {
        uint64_t mask = (n >= 64U) ? ~0ULL : ((1ULL << n) - 1ULL);
        ls.loss_permille = (uint16_t)(__builtin_popcountll(g_lossBits & mask) * 1000U / n);
    }
    else
    {
        ls.loss_permille = 0U;
    }

    uint8_t buf[RMT_MAX_FRAME];
    size_t len = rmt_pack(buf, RMT_CMD_LINK_STATUS, &ls, (uint16_t)sizeof(ls), g_seq++);
    if (len > 0U)
    {
        Serial.write(buf, len);
    }
}

/* ==================== 初始化 ==================== */
void setup(void)
{
    Serial.setRxBufferSize(4096);
    Serial.begin(SERIAL_BAUD);
    if (LED_PIN >= 0)
    {
        pinMode(LED_PIN, OUTPUT);
    }

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_ps(WIFI_PS_NONE);  /* 关闭 WiFi 省电以降低调参和波形延迟 */
    esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

    if (esp_now_init() != ESP_OK)
    {
        while (true)
        {
            if (LED_PIN >= 0)
            {
                digitalWrite(LED_PIN, !digitalRead(LED_PIN));
            }
            delay(100);
        }
    }

    esp_now_register_recv_cb(onRecv);
    esp_now_register_send_cb(onSent);

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, PEER_MAC, 6);
    peer.channel = WIFI_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    esp_now_add_peer(&peer);

    rmt_parser_init(&g_serialParser);
}

/* ==================== 主循环 ==================== */
void loop(void)
{
    /* 1. 串口 -> ESP-NOW（转发 PC 发来的调参/读参/激励指令） */
    while (Serial.available())
    {
        uint8_t b = (uint8_t)Serial.read();
        if (rmt_parser_feed(&g_serialParser, b))
        {
            esp_now_send(PEER_MAC, g_serialParser.frame, g_serialParser.frame_len);
        }
    }

    /* 2. ESP-NOW -> 串口（将车载端参数上报/实时波形原样发给 PC） */
    while (g_rxTail != g_rxHead)
    {
        Pkt &p = g_rxq[g_rxTail];
        Serial.write(p.data, p.len);
        g_rxTail = (uint8_t)((g_rxTail + 1U) % RXQ_SIZE);
    }

    /* 3. 每 200 ms 向 PC 发送无线链路状态 */
    static uint32_t lastLs = 0;
    uint32_t now = millis();
    if ((now - lastLs) >= 200U)
    {
        lastLs = now;
        sendLinkStatus();
    }

    /* 4. LED 指示：已连车端常亮，未连车端慢闪 */
    if (LED_PIN >= 0)
    {
        bool online = ((now - g_lastPeerRx) < 600U);
        digitalWrite(LED_PIN, online ? HIGH : (((now / 500U) & 1U) ? HIGH : LOW));
    }
}
