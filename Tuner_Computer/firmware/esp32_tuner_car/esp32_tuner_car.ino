/*
 * RM-Tuner 车载端 (Car) —— 装在车上的经典 ESP32
 *
 * 工作模式由 CAR_BRIDGE_ONLY 宏切换：
 *   - CAR_BRIDGE_ONLY = 1（实车推荐，默认）：
 *       纯高速双向透传桥！ESP-NOW 收到的完整帧直接走 Serial2（921600, GPIO16/17）
 *       发给 STM32 C 板或 F405 板；STM32 回传的参数值/波形帧经 Serial2 收到后立即通过
 *       ESP-NOW 发回 PC。同时车载端自动处理发射端 MAC 配对与心跳兜底。
 *   - CAR_BRIDGE_ONLY = 0（无 STM32 联调演示模式）：
 *       在 ESP32 本地维护全车参数表与一阶/二阶虚拟电机模型，支持直接不接 STM32
 *       验证两块 ESP32 之间的无线调参、参数回读、阶跃响应波形回传。
 *
 * 接线（接 RM C 板 丝印 UART1=USART6 或 UART2=USART1，或 F405 板 USART1/2）：
 *   ESP32 GPIO17 (TX2) -> STM32 RX
 *   ESP32 GPIO16 (RX2) -> STM32 TX
 *   ESP32 GND          -> STM32 GND
 *   ESP32 5V (VIN)     -> 5V 供电（注意：STM32 与 ESP32 串口均为 3.3V TTL，直连即可）
 */
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include <math.h>
#include "rm_tuner_protocol.h"

/* ==================== 用户配置 ==================== */
#define WIFI_CHANNEL     6        /* 必须与发射端 esp32_tuner_bridge 一致 */
#define LED_PIN          2        /* 经典 ESP32 板载 LED */
#define CAR_BRIDGE_ONLY  1        /* 1=实车接 STM32 透传模式；0=板载仿真演示模式 */
#define STM32_UART_BAUD  921600   /* 与 STM32 之间的串口波特率 */
#define STM32_UART_RX    16       /* ESP32 Serial2 RX -> 接 STM32 TX */
#define STM32_UART_TX    17       /* ESP32 Serial2 TX -> 接 STM32 RX */

/* 发射端 MAC；全 FF = 自动锁定第一个收到合法帧的发射端 */
static uint8_t BRIDGE_MAC[6] =
{
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};

/* ==================== 状态与缓冲 ==================== */
static bool g_peerLocked = false;
static uint8_t g_peer[6];
static uint8_t g_seq = 0;
static uint32_t g_lastBridgeRx = 0;

struct Pkt
{
    uint8_t len;
    uint8_t mac[6];
    uint8_t data[RMT_MAX_FRAME];
};

#define RXQ_SIZE 32
static Pkt g_rxq[RXQ_SIZE];
static volatile uint8_t g_rxHead = 0;
static volatile uint8_t g_rxTail = 0;

static rmt_parser_t g_uartParser;

/* ==================== ESP-NOW 收发封装 ==================== */
static void handleRecv(const uint8_t *mac, const uint8_t *data, int len)
{
    if ((len <= 0) || (len > (int)RMT_MAX_FRAME))
    {
        return;
    }
    uint8_t next = (uint8_t)((g_rxHead + 1U) % RXQ_SIZE);
    if (next == g_rxTail)
    {
        return;
    }
    Pkt &p = g_rxq[g_rxHead];
    p.len = (uint8_t)len;
    memcpy(p.mac, mac, 6);
    memcpy(p.data, data, (size_t)len);
    g_rxHead = next;
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
static void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    handleRecv(info->src_addr, data, len);
}
#else
static void onRecv(const uint8_t *mac, const uint8_t *data, int len)
{
    handleRecv(mac, data, len);
}
#endif

static void addPeer(const uint8_t *mac)
{
    if (esp_now_is_peer_exist(mac))
    {
        return;
    }
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = WIFI_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    esp_now_add_peer(&peer);
}

static void sendFrameToBridge(uint16_t cmd, const void *data, uint16_t len)
{
    if (!g_peerLocked)
    {
        return;
    }
    uint8_t buf[RMT_MAX_FRAME];
    size_t n = rmt_pack(buf, cmd, data, len, g_seq++);
    if (n > 0U)
    {
        esp_now_send(g_peer, buf, n);
    }
}

#if !CAR_BRIDGE_ONLY
/* ==================== 本地演示模式（不接 STM32 时验证链路） ==================== */
static float g_demoYawAngKp = 8.0f;
static float g_demoYawSpdKp = 0.013f;
static float g_demoYawSpdKi = 0.12f;
static float g_demoYawAngle = 0.0f;
static float g_demoYawRate  = 0.0f;
static float g_demoYawInt   = 0.0f;
static float g_demoTarget   = 0.0f;
static bool  g_demoWaveOn   = true;
static uint8_t g_demoWaveGroup = 0;

static void handleDemoFrame(const uint8_t *frame, size_t flen)
{
    (void)flen;
    uint16_t cmd = (uint16_t)(frame[5] | ((uint16_t)frame[6] << 8));
    uint16_t len = (uint16_t)(frame[1] | ((uint16_t)frame[2] << 8));
    uint8_t  seq = frame[3];
    const uint8_t *d = frame + 7U;

    if ((cmd == RMT_CMD_HEARTBEAT) && (len >= sizeof(rmt_heartbeat_t)))
    {
        rmt_heartbeat_t hb;
        memcpy(&hb, d, sizeof(hb));
        hb.src = 2U;
        hb.state = 1U;  /* 1=演示模式 */
        sendFrameToBridge(RMT_CMD_HEARTBEAT, &hb, (uint16_t)sizeof(hb));
    }
    else if ((cmd == RMT_CMD_PARAM_SET) && (len >= sizeof(rmt_param_set_t)))
    {
        rmt_param_set_t ps;
        memcpy(&ps, d, sizeof(ps));
        rmt_param_value_t pv = { ps.param_id, ps.value, RMT_STATUS_OK };
        if (ps.param_id == RMT_P_YAW_ANG_KP)
        {
            g_demoYawAngKp = ps.value;
        }
        else if (ps.param_id == RMT_P_YAW_SPD_KP)
        {
            g_demoYawSpdKp = ps.value;
        }
        else if (ps.param_id == RMT_P_YAW_SPD_KI)
        {
            g_demoYawSpdKi = ps.value;
        }
        sendFrameToBridge(RMT_CMD_PARAM_VALUE, &pv, (uint16_t)sizeof(pv));
        rmt_ack_t ack = { cmd, seq, RMT_STATUS_OK };
        sendFrameToBridge(RMT_CMD_ACK, &ack, (uint16_t)sizeof(ack));
    }
    else if ((cmd == RMT_CMD_STEP_TEST) && (len >= sizeof(rmt_step_test_t)))
    {
        rmt_step_test_t st;
        memcpy(&st, d, sizeof(st));
        g_demoTarget = (st.wave_type == RMT_EXCITE_STOP) ? 0.0f : st.amplitude;
        rmt_ack_t ack = { cmd, seq, RMT_STATUS_OK };
        sendFrameToBridge(RMT_CMD_ACK, &ack, (uint16_t)sizeof(ack));
    }
    else if ((cmd == RMT_CMD_SYS_CTRL) && (len >= sizeof(rmt_sys_ctrl_t)))
    {
        rmt_sys_ctrl_t sc;
        memcpy(&sc, d, sizeof(sc));
        if (sc.action == RMT_SYS_WAVE_START)
        {
            g_demoWaveOn = true;
            g_demoWaveGroup = sc.arg;
        }
        else if (sc.action == RMT_SYS_WAVE_STOP)
        {
            g_demoWaveOn = false;
        }
        rmt_ack_t ack = { cmd, seq, RMT_STATUS_OK };
        sendFrameToBridge(RMT_CMD_ACK, &ack, (uint16_t)sizeof(ack));
    }
}

static void stepDemoModel(float dt)
{
    float err_ang = g_demoTarget - g_demoYawAngle;
    float tgt_rate = g_demoYawAngKp * err_ang;
    if (tgt_rate > 200.0f) tgt_rate = 200.0f;
    if (tgt_rate < -200.0f) tgt_rate = -200.0f;

    float err_spd = tgt_rate - g_demoYawRate;
    g_demoYawInt += g_demoYawSpdKi * err_spd * dt;
    if (g_demoYawInt > 0.5f) g_demoYawInt = 0.5f;
    if (g_demoYawInt < -0.5f) g_demoYawInt = -0.5f;

    float cur = g_demoYawSpdKp * err_spd + g_demoYawInt;
    if (cur > 1.0f) cur = 1.0f;
    if (cur < -1.0f) cur = -1.0f;

    /* 简易 RS05 转动惯量 J=0.02 kg·m², Kt=0.67 N·m/A */
    float acc_dps2 = (cur * 0.67f / 0.02f) * 57.29578f - 1.5f * g_demoYawRate;
    g_demoYawRate += acc_dps2 * dt;
    g_demoYawAngle += g_demoYawRate * dt;
}
#endif

/* ==================== 初始化 ==================== */
void setup(void)
{
    Serial.begin(115200);
    if (LED_PIN >= 0)
    {
        pinMode(LED_PIN, OUTPUT);
    }

    /* Serial2 接 STM32 主控串口 */
    Serial2.setRxBufferSize(4096);
    Serial2.begin(STM32_UART_BAUD, SERIAL_8N1, STM32_UART_RX, STM32_UART_TX);
    rmt_parser_init(&g_uartParser);

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

    Serial.print("[RM-Tuner Car] MAC: ");
    Serial.println(WiFi.macAddress());
    Serial.printf("[RM-Tuner Car] Channel: %d, Mode: %s\n",
                  WIFI_CHANNEL,
                  CAR_BRIDGE_ONLY ? "STM32_BRIDGE" : "LOCAL_DEMO");

    if (esp_now_init() != ESP_OK)
    {
        Serial.println("[RM-Tuner Car] esp_now_init failed, restarting...");
        delay(500);
        ESP.restart();
    }
    esp_now_register_recv_cb(onRecv);

    static const uint8_t BCAST[6] =
    {
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
    };
    if (memcmp(BRIDGE_MAC, BCAST, 6) != 0)
    {
        memcpy(g_peer, BRIDGE_MAC, 6);
        addPeer(g_peer);
        g_peerLocked = true;
    }
}

/* ==================== 主循环 ==================== */
void loop(void)
{
    uint32_t now = millis();

    /* 1. 处理来自发射端 ESP-NOW 的调参指令帧 */
    while (g_rxTail != g_rxHead)
    {
        Pkt &p = g_rxq[g_rxTail];
        size_t flen = rmt_check_frame(p.data, p.len);
        if (flen > 0U)
        {
            if (!g_peerLocked)
            {
                memcpy(g_peer, p.mac, 6);
                addPeer(g_peer);
                g_peerLocked = true;
                Serial.printf("[RM-Tuner Car] Paired with Bridge %02X:%02X:%02X:%02X:%02X:%02X\n",
                              p.mac[0], p.mac[1], p.mac[2], p.mac[3], p.mac[4], p.mac[5]);
            }
            if (memcmp(p.mac, g_peer, 6) == 0)
            {
                g_lastBridgeRx = now;
#if CAR_BRIDGE_ONLY
                /* 实车透传模式：原样发给 STM32；心跳帧若 STM32 未在线，也可在此直接回显 */
                uint16_t cmd = (uint16_t)(p.data[5] | ((uint16_t)p.data[6] << 8));
                uint16_t dlen = (uint16_t)(p.data[1] | ((uint16_t)p.data[2] << 8));
                if ((cmd == RMT_CMD_HEARTBEAT) && (dlen >= sizeof(rmt_heartbeat_t)))
                {
                    rmt_heartbeat_t hb;
                    memcpy(&hb, p.data + 7U, sizeof(hb));
                    hb.src = 2U;
                    hb.state = 0U;
                    sendFrameToBridge(RMT_CMD_HEARTBEAT, &hb, (uint16_t)sizeof(hb));
                }
                Serial2.write(p.data, flen);
#else
                handleDemoFrame(p.data, flen);
#endif
            }
        }
        g_rxTail = (uint8_t)((g_rxTail + 1U) % RXQ_SIZE);
    }

#if CAR_BRIDGE_ONLY
    /* 2. 实车透传模式：STM32 Serial2 -> ESP-NOW（参数回读、ACK、实时波形） */
    while (Serial2.available())
    {
        uint8_t b = (uint8_t)Serial2.read();
        if (rmt_parser_feed(&g_uartParser, b))
        {
            if (g_peerLocked)
            {
                esp_now_send(g_peer, g_uartParser.frame, g_uartParser.frame_len);
            }
        }
    }
#else
    /* 2. 演示模式：1 kHz 步进模型，50 Hz 发送实时波形 */
    static uint32_t lastModelUs = micros();
    uint32_t nowUs = micros();
    if ((nowUs - lastModelUs) >= 1000U)
    {
        stepDemoModel((nowUs - lastModelUs) / 1e6f);
        lastModelUs = nowUs;
    }
    static uint32_t lastWaveMs = 0;
    if (g_demoWaveOn && g_peerLocked && ((now - lastWaveMs) >= 20U))
    {
        lastWaveMs = now;
        rmt_wave_data_t w = {};
        w.timestamp_ms = now;
        w.group_id = g_demoWaveGroup;
        w.ch_count = 4U;
        w.ch[0] = g_demoTarget;
        w.ch[1] = g_demoYawAngle;
        w.ch[2] = g_demoYawRate;
        w.ch[3] = g_demoTarget - g_demoYawAngle;
        sendFrameToBridge(RMT_CMD_WAVE_DATA, &w, (uint16_t)(6U + 4U * sizeof(float)));
    }
#endif

    /* 3. LED 指示：已配对并活跃常亮，等待配对慢闪 */
    if (LED_PIN >= 0)
    {
        bool active = g_peerLocked && ((now - g_lastBridgeRx) < 1500U);
        digitalWrite(LED_PIN, active ? HIGH : (((now / 400U) & 1U) ? HIGH : LOW));
    }
}
