#pragma once
#include <stdint.h>
typedef int esp_err_t;
#define ESP_OK 0
typedef enum { WIFI_PS_NONE } wifi_ps_type_t;
typedef enum { WIFI_SECOND_CHAN_NONE } wifi_second_chan_t;
typedef enum { WIFI_IF_STA } wifi_interface_t;
typedef struct { signed rssi : 8; } wifi_pkt_rx_ctrl_t;
typedef struct { const uint8_t *des_addr; } wifi_tx_info_t;
inline esp_err_t esp_wifi_set_ps(wifi_ps_type_t) { return 0; }
inline esp_err_t esp_wifi_set_channel(uint8_t, wifi_second_chan_t) { return 0; }
