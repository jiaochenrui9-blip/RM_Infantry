#ifndef LINK_CONFIG_H
#define LINK_CONFIG_H

/* 1 = 桥端：插电脑 USB，数据走 UART0；0 = 车端：UART2 接 C 板。两块板各烧一次，烧之前改这里 */
#define LINK_IS_BRIDGE          1

#define LINK_CHANNEL            1       /* Wi-Fi 信道，两块板要一样 */
#define LINK_UART_BAUD          921600  /* 和两个上位机、C 板 USART1 一样 */

/* 车端 UART2 接 C 板 USART1（丝印 UART2）：C 板 PA9（TX）→ GPIO16，PB7（RX）← GPIO17，共地。
   WROOM 模组这两个脚空着；WROVER 模组接了 PSRAM，不能这么用 */
#define LINK_CAR_RX_PIN         16
#define LINK_CAR_TX_PIN         17

#define LINK_LED_PIN            2       /* DevKit 板载蓝灯，高电平亮：常亮 = 连着对面，1 Hz 闪 = 没连上 */

#define LINK_HEARTBEAT_MS       100U    /* 车端发心跳的周期，桥端每个都回 */
#define LINK_PEER_TIMEOUT_MS    500U    /* 这么久没收到对面的包算断开，LINK_STATUS 的 peer_online 也按它 */
#define LINK_STATUS_MS          200U    /* 桥端给电脑发 LINK_STATUS 的周期 */

#endif /* LINK_CONFIG_H */
