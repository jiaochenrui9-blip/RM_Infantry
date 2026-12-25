#ifndef __USBD_CDC_IF_H__
#define __USBD_CDC_IF_H__

/* 在电脑上编 Shared/Link/pc_link_usb.c 用的：只有它用到的类型和函数，USB 的行为在 fake.c 里 */

#include <stdint.h>

#define USBD_OK                 0U
#define USBD_BUSY               1U
#define USBD_FAIL               3U
#define USBD_STATE_DEFAULT      1U
#define USBD_STATE_CONFIGURED   3U

typedef struct
{
    uint32_t TxState;               /* 1 = 正在发，还没被取走 */
} USBD_CDC_HandleTypeDef;

typedef struct
{
    uint8_t dev_state;
    void *pClassData;               /* 没插、复位时是 NULL */
} USBD_HandleTypeDef;

uint8_t CDC_Transmit_FS(uint8_t *Buf, uint16_t Len);
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *pdev);

#endif /* __USBD_CDC_IF_H__ */
