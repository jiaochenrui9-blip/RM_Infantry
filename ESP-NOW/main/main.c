#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "frame.h"
#include "link_config.h"

/*
 * 电脑 ─USB 921600─ 桥端 ESP32 ═ESP-NOW═ 车端 ESP32 ─UART2 921600─ C 板 USART1
 *
 * 两块板做的事一样：串口收到的字节拆成帧（两个 CRC 都对的才要），一帧装一个空口包发给对面；
 * 收到对面的帧原样写串口。帧里的 cmd、data 不看，上位机的心跳由 C 板自己回。
 * 桥端另外每 LINK_STATUS_MS 给电脑发一帧 LINK_STATUS（0x0202），报无线这一段的情况。
 *
 * 空口包：magic(u32) | type(u8) | 一整帧（只有 DATA 带）
 *   HEARTBEAT  车端 → 桥端，每 LINK_HEARTBEAT_MS 一个。没连上时广播，连上了单播给桥端
 *   PAIR       桥端 → 车端，每个心跳回一个。车端没连上时收到它，就认发它的这个桥端
 *   DATA       两个方向都有，一帧串口帧
 * 两边都是 LINK_PEER_TIMEOUT_MS 没收到对面的包算断开。车端断开后回到广播，换一块桥端也能连上；
 * 桥端只在原来那台车断开以后才认别的车的心跳，同信道有两台车时不来回跳。
 */

#define AIR_MAGIC       0x4B4C4D52U     /* 小端存下来是 "RMLK"。空口格式改了就换一个，免得和旧固件的板子连上 */
#define AIR_HEADER_LEN  5U              /* magic 4 + type 1 */

_Static_assert(AIR_HEADER_LEN + FRAME_MAX_LEN <= ESP_NOW_MAX_DATA_LEN, "一个空口包要装得下最长的帧");

typedef enum
{
    AIR_HEARTBEAT = 1,
    AIR_PAIR,
    AIR_DATA
} Air_Type_e;

/* 接收回调（在 Wi-Fi 任务里）收到的包，经队列交给链路任务 */
typedef struct
{
    uint8_t mac[ESP_NOW_ETH_ALEN];  /* 谁发的 */
    int8_t rssi;                    /* dBm */
    uint8_t type;                   /* Air_Type_e */
    uint16_t frame_len;             /* DATA 带的帧长，别的包是 0 */
    uint8_t frame[FRAME_MAX_LEN];
} AirRx_t;

#define LINK_CMD_STATUS 0x0202U

/* 无线这一段的情况。桥端打成 0x0202 LINK_STATUS 发给电脑（布局和两个上位机一样），车端每秒打一行日志。
   发送失败率两边各看各的方向：桥端的是桥 → 车，车端的是车 → 桥 */
typedef struct __attribute__((packed))
{
    int8_t rssi;                /* dBm，对面最近一个包的；断开时 -127 */
    uint8_t channel;
    uint8_t peer_online;        /* 1 = LINK_PEER_TIMEOUT_MS 内收到过对面的包 */
    uint8_t reserved;
    uint16_t tx_ok;             /* 发送成功累计，回绕 */
    uint16_t tx_fail;           /* 发送失败累计 */
    uint16_t rx_count;          /* 收到对面的包累计 */
    uint16_t loss_permille;     /* 最近 64 次发送的失败率，‰ */
} LinkStatus_t;

_Static_assert(sizeof(LinkStatus_t) == 12U, "LINK_STATUS 12 B");

#if LINK_IS_BRIDGE
#define LINK_UART   UART_NUM_0      /* DevKit 的 USB 转串口芯片接在 UART0（GPIO1 TX、GPIO3 RX） */
#else
#define LINK_UART   UART_NUM_2
#endif

static const char *TAG = "link";

static QueueHandle_t air_rx_queue;

/* 对面（只有链路任务读写） */
static uint8_t link_peer[ESP_NOW_ETH_ALEN];
static uint8_t link_has_peer;           /* 车端：连着桥端；桥端：认过一台车（不会清） */
static uint32_t link_peer_rx_ms;        /* 最后一次收到对面的包 */
static int8_t link_rssi;                /* 对面最近一个包的 RSSI */
static uint16_t link_rx_count;          /* 收到对面的包累计 */

/* 发送结果：发送回调（Wi-Fi 任务）和链路任务都会改，用自旋锁 */
static portMUX_TYPE link_tx_lock = portMUX_INITIALIZER_UNLOCKED;
static uint16_t link_tx_ok;
static uint16_t link_tx_fail;
static uint64_t link_tx_history;        /* 最近 64 次发送，1 = 失败，最新的在最低位 */
static uint8_t link_tx_count;           /* history 里有几次，到 64 不再加 */

#if LINK_IS_BRIDGE
static uint32_t bridge_status_ms;       /* 上次发 LINK_STATUS */
#else
static const uint8_t air_broadcast[ESP_NOW_ETH_ALEN] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
static uint32_t car_beat_ms;            /* 上次发心跳 */
static uint32_t car_log_ms;             /* 上次打日志 */
/* 下面三个每秒打一次日志，打完清零 */
static uint32_t car_uart_bytes;         /* C 板发来的字节 */
static uint16_t car_uart_frames;        /* 从里面拆出来的帧 */
static uint16_t car_air_frames;         /* 桥端发来、写给 C 板的帧 */
#endif

static uint32_t Link_NowMs(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static uint8_t Link_IsOnline(uint32_t now)
{
    return ((link_has_peer != 0U) && ((now - link_peer_rx_ms) < LINK_PEER_TIMEOUT_MS)) ? 1U : 0U;
}

/* 记一次发送结果。单播：对面在 MAC 层收到了才算成功；广播没有应答，成功不说明对面收到了 */
static void Link_CountTx(uint8_t ok)
{
    taskENTER_CRITICAL(&link_tx_lock);
    if (ok != 0U)
    {
        link_tx_ok++;
    }
    else
    {
        link_tx_fail++;
    }
    link_tx_history = (link_tx_history << 1) | ((ok != 0U) ? 0U : 1U);
    if (link_tx_count < 64U)
    {
        link_tx_count++;
    }
    taskEXIT_CRITICAL(&link_tx_lock);
}

/* ---------------- 空口 ---------------- */

static void Air_SendCb(const esp_now_send_info_t *tx_info, esp_now_send_status_t status)
{
    (void)tx_info;
    Link_CountTx((status == ESP_NOW_SEND_SUCCESS) ? 1U : 0U);
}

/* 在 Wi-Fi 任务里跑，只做检查和拷贝 */
static void Air_RecvCb(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    AirRx_t rx;
    uint32_t magic;

    if ((len < (int)AIR_HEADER_LEN) || (len > (int)(AIR_HEADER_LEN + FRAME_MAX_LEN)))
    {
        return;
    }
    memcpy(&magic, data, sizeof(magic));
    if (magic != AIR_MAGIC)
    {
        return;     /* 同信道别的 ESP-NOW 设备 */
    }
    memcpy(rx.mac, info->src_addr, ESP_NOW_ETH_ALEN);
    rx.rssi = (int8_t)info->rx_ctrl->rssi;
    rx.type = data[4];
    rx.frame_len = (uint16_t)(len - (int)AIR_HEADER_LEN);
    memcpy(rx.frame, &data[AIR_HEADER_LEN], rx.frame_len);
    (void)xQueueSend(air_rx_queue, &rx, 0);     /* 满了就丢，不能卡住 Wi-Fi 任务 */
}

/* 单播之前要把对面加进 ESP-NOW 的 peer 表，广播地址也一样 */
static void Air_AddPeer(const uint8_t *mac)
{
    esp_now_peer_info_t peer = { 0 };

    memcpy(peer.peer_addr, mac, ESP_NOW_ETH_ALEN);
    peer.channel = LINK_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));
}

/* 只在链路任务里调 */
static void Air_Send(const uint8_t *mac, Air_Type_e type, const uint8_t *frame, uint16_t frame_len)
{
    static uint8_t pkt[AIR_HEADER_LEN + FRAME_MAX_LEN];    /* esp_now_send 会拷走，返回后就能再用 */
    uint32_t magic = AIR_MAGIC;

    memcpy(pkt, &magic, sizeof(magic));
    pkt[4] = (uint8_t)type;
    if (frame_len > 0U)
    {
        memcpy(&pkt[AIR_HEADER_LEN], frame, frame_len);
    }
    if (esp_now_send(mac, pkt, AIR_HEADER_LEN + frame_len) != ESP_OK)
    {
        Link_CountTx(0U);   /* 没进发送队列，不会有发送回调；多半是发得太快（ESP_ERR_ESPNOW_NO_MEM） */
    }
}

/* ---------------- 链路 ---------------- */

/* 换对面：新的加进 peer 表，旧的删掉 */
static void Link_SetPeer(const uint8_t *mac)
{
    if (memcmp(mac, link_peer, ESP_NOW_ETH_ALEN) != 0)
    {
        if (esp_now_is_peer_exist(link_peer))
        {
            ESP_ERROR_CHECK(esp_now_del_peer(link_peer));
        }
        memcpy(link_peer, mac, ESP_NOW_ETH_ALEN);
        Air_AddPeer(link_peer);
    }
    link_has_peer = 1U;
}

/* 处理一个收到的空口包 */
static void Link_HandleRx(const AirRx_t *rx, uint32_t now)
{
    if ((link_has_peer == 0U) || (memcmp(rx->mac, link_peer, ESP_NOW_ETH_ALEN) != 0))
    {
#if LINK_IS_BRIDGE
        /* 不是现在这台车：只有心跳能换车，而且现在这台已经断开了 */
        if ((rx->type != AIR_HEARTBEAT) || (Link_IsOnline(now) != 0U))
        {
            return;
        }
#else
        /* 没连上时只认桥端回的 PAIR；连上了只认这个桥端 */
        if ((rx->type != AIR_PAIR) || (link_has_peer != 0U))
        {
            return;
        }
#endif
        Link_SetPeer(rx->mac);
        ESP_LOGI(TAG, "连上 " MACSTR, MAC2STR(rx->mac));
    }

    link_peer_rx_ms = now;
    link_rssi = rx->rssi;
    link_rx_count++;

    if (rx->type == AIR_DATA)
    {
        (void)uart_write_bytes(LINK_UART, rx->frame, rx->frame_len);
#if !LINK_IS_BRIDGE
        car_air_frames++;
#endif
    }
#if LINK_IS_BRIDGE
    if (rx->type == AIR_HEARTBEAT)
    {
        Air_Send(link_peer, AIR_PAIR, NULL, 0U);    /* 每个都回：车端靠它知道桥端还在 */
    }
#endif
}

/* 串口 → 空口：收到的字节拆成帧，一帧一个包发给对面。最多等 1 个 tick（FREERTOS_HZ 1000 时 1 ms） */
static void Link_PollUart(void)
{
    static uint8_t buf[256];
    int n = uart_read_bytes(LINK_UART, buf, sizeof(buf), 1);

    for (int i = 0; i < n; i++)
    {
        uint16_t len = Frame_RxByte(buf[i]);

        if (len == 0U)
        {
            continue;
        }
#if !LINK_IS_BRIDGE
        car_uart_frames++;
#endif
        if (link_has_peer != 0U)
        {
            Air_Send(link_peer, AIR_DATA, Frame_Get(), len);
        }
    }
#if !LINK_IS_BRIDGE
    if (n > 0)
    {
        car_uart_bytes += (uint32_t)n;
    }
#endif
}

static void Link_GetStatus(LinkStatus_t *st, uint32_t now)
{
    uint64_t history;
    uint8_t count;

    memset(st, 0, sizeof(*st));
    st->peer_online = Link_IsOnline(now);
    st->rssi = (st->peer_online != 0U) ? link_rssi : -127;
    st->channel = LINK_CHANNEL;
    st->rx_count = link_rx_count;

    taskENTER_CRITICAL(&link_tx_lock);
    st->tx_ok = link_tx_ok;
    st->tx_fail = link_tx_fail;
    history = link_tx_history;
    count = link_tx_count;
    taskEXIT_CRITICAL(&link_tx_lock);

    if (count > 0U)
    {
        /* history 从 0 开始左移，还没满 64 次时高位都是 0，直接数 1 的个数 */
        st->loss_permille = (uint16_t)((uint32_t)__builtin_popcountll(history) * 1000U / count);
    }
}

#if LINK_IS_BRIDGE

static void Bridge_Periodic(uint32_t now)
{
    LinkStatus_t st;
    uint8_t frame[sizeof(LinkStatus_t) + FRAME_OVERHEAD];

    if ((now - bridge_status_ms) >= LINK_STATUS_MS)
    {
        bridge_status_ms = now;
        Link_GetStatus(&st, now);
        (void)uart_write_bytes(LINK_UART, frame, Frame_Pack(frame, LINK_CMD_STATUS, &st, sizeof(st)));
    }
}

#else

static void Car_Log(uint32_t now)
{
    LinkStatus_t st;

    Link_GetStatus(&st, now);
    /* 串口有字节、拆不出帧：波特率或线序不对；一个字节都没有：C 板 TX 没接上或没在发 */
    ESP_LOGI(TAG, "%s RSSI %d | 发送成功 %u 失败 %u，最近 64 次失败 %u‰ | 收到 %u 包 | "
             "C 板发来 %lu B、%u 帧 | 写给 C 板 %u 帧",
             (st.peer_online != 0U) ? "连着桥端" : "广播找桥端", st.rssi,
             st.tx_ok, st.tx_fail, st.loss_permille, st.rx_count,
             (unsigned long)car_uart_bytes, car_uart_frames, car_air_frames);
    car_uart_bytes = 0U;
    car_uart_frames = 0U;
    car_air_frames = 0U;
}

static void Car_Periodic(uint32_t now)
{
    if ((link_has_peer != 0U) && (Link_IsOnline(now) == 0U))
    {
        link_has_peer = 0U;
        ESP_LOGW(TAG, "桥端 %u ms 没回话，回到广播", (unsigned)LINK_PEER_TIMEOUT_MS);
    }
    if ((now - car_beat_ms) >= LINK_HEARTBEAT_MS)
    {
        car_beat_ms = now;
        Air_Send((link_has_peer != 0U) ? link_peer : air_broadcast, AIR_HEARTBEAT, NULL, 0U);
    }
    if ((now - car_log_ms) >= 1000U)
    {
        car_log_ms = now;
        Car_Log(now);
    }
}

#endif

/* ---------------- 初始化和任务 ---------------- */

static void Link_UartInit(void)
{
    const uart_config_t cfg =
    {
        .baud_rate = LINK_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    /* 收发环形缓冲各 2 KB，921600 下约 22 ms 的数据 */
    ESP_ERROR_CHECK(uart_driver_install(LINK_UART, 2048, 2048, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(LINK_UART, &cfg));
#if !LINK_IS_BRIDGE
    ESP_ERROR_CHECK(uart_set_pin(LINK_UART, LINK_CAR_TX_PIN, LINK_CAR_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
#endif
}

static void Link_WifiInit(void)
{
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));    /* Wi-Fi 配置不写 flash */
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));          /* 用 STA 接口收发 ESP-NOW，不连路由器 */
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));             /* 关掉 modem sleep，射频一直开着 */
    ESP_ERROR_CHECK(esp_wifi_set_channel(LINK_CHANNEL, WIFI_SECOND_CHAN_NONE));

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_send_cb(Air_SendCb));
    ESP_ERROR_CHECK(esp_now_register_recv_cb(Air_RecvCb));
}

static void Link_Task(void *arg)
{
    AirRx_t rx;
    uint32_t now;

    (void)arg;
    Link_UartInit();    /* 在这个任务里装驱动，串口中断就跟着在核 1 */

    for (;;)
    {
        Link_PollUart();

        /* 空口 → 串口 */
        now = Link_NowMs();
        while (xQueueReceive(air_rx_queue, &rx, 0) == pdTRUE)
        {
            Link_HandleRx(&rx, now);
        }

#if LINK_IS_BRIDGE
        Bridge_Periodic(now);
#else
        Car_Periodic(now);
#endif
        (void)gpio_set_level(LINK_LED_PIN, (Link_IsOnline(now) != 0U) ? 1U : ((now / 500U) & 1U));
    }
}

void app_main(void)
{
    esp_err_t err;

#if LINK_IS_BRIDGE
    /* UART0 就是给电脑的数据口，日志会混进帧里，全关掉。上电时 ROM、bootloader 打的几行关不掉，上位机拆帧会跳过 */
    esp_log_level_set("*", ESP_LOG_NONE);
#endif

    /* Wi-Fi 初始化要用 NVS（射频校准数据存在里面） */
    err = nvs_flash_init();
    if ((err == ESP_ERR_NVS_NO_FREE_PAGES) || (err == ESP_ERR_NVS_NEW_VERSION_FOUND))
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(gpio_reset_pin(LINK_LED_PIN));
    ESP_ERROR_CHECK(gpio_set_direction(LINK_LED_PIN, GPIO_MODE_OUTPUT));

    air_rx_queue = xQueueCreate(16, sizeof(AirRx_t));      /* 要在注册接收回调之前建好 */
    Link_WifiInit();

#if !LINK_IS_BRIDGE
    {
        uint8_t mac[ESP_NOW_ETH_ALEN];

        Air_AddPeer(air_broadcast);     /* 没连上时广播心跳 */
        ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_STA));
        ESP_LOGI(TAG, "车端 MAC " MACSTR "，信道 %d", MAC2STR(mac), LINK_CHANNEL);
    }
#endif

    /* 链路任务放核 1：Wi-Fi 在核 0。921600 下 128 字节的串口硬件 FIFO 1.4 ms 就满，串口中断别和 Wi-Fi 抢 */
    xTaskCreatePinnedToCore(Link_Task, "link", 4096, NULL, 5, NULL, 1);
}
