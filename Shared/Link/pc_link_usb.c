#include "pc_link_usb.h"

#include <string.h>

#include "pc_link.h"
#include "usbd_cdc_if.h"    /* CubeMX 生成：CDC_Transmit_FS；也带进 USBD_CDC_ReceivePacket */

/* 发送缓冲一块多大，和串口那路一样：放得下一帧波形（177 B）加二十来个参数值 */
#define PC_LINK_USB_TX_LEN  512U

extern USBD_HandleTypeDef hUsbDeviceFS;                 /* CubeMX 生成，定义在 usb_device.c */

static PcLink_Parser_t pc_link_usb_parser;
static const uint8_t *volatile pc_link_usb_rx_data;     /* 收到、还没处理的一包，NULL = 没有 */
static volatile uint32_t pc_link_usb_rx_len;            /* 这一包几个字节。可以是 0（USB 允许空包），所以有没有包不看它 */
/* 两块轮流：一块 USB 正在发，不能碰；要发的先攒进另一块，前一块发完再换过来 */
static uint8_t pc_link_usb_tx_buffer[2][PC_LINK_USB_TX_LEN];
static uint8_t pc_link_usb_tx_fill;                     /* 正在攒的是哪一块 */
static uint16_t pc_link_usb_tx_len;                     /* 攒了几个字节 */

void PcLink_USB_RxCallback(const uint8_t *data, uint32_t len)
{
    pc_link_usb_rx_len = len;
    pc_link_usb_rx_data = data;
}

/* USB 连着、上一块发完了、又攒了东西就发出去，换另一块接着攒。
   TxState 是 ST 库的：开始发置 1，对面取完在 USB 中断里清 0；没人来取就一直是 1。
   从检查到提交之间关着 USB 中断：拔插时库会在中断里复位、把 CDC 的数据指针清空，CDC_Transmit_FS 不查它就用 */
static void PcLink_USB_Flush(void)
{
    if (pc_link_usb_tx_len == 0U)
    {
        return;
    }
    HAL_NVIC_DisableIRQ(OTG_FS_IRQn);
    if ((hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED) &&
        (((const USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData)->TxState == 0U) &&
        (CDC_Transmit_FS(pc_link_usb_tx_buffer[pc_link_usb_tx_fill], pc_link_usb_tx_len) == USBD_OK))
    {
        pc_link_usb_tx_fill ^= 1U;
        pc_link_usb_tx_len = 0U;
    }
    HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
}

void PcLink_USB_Process(void)
{
    const uint8_t *data = pc_link_usb_rx_data;

    PcLink_USB_Flush();

    if (data == NULL)
    {
        return;
    }
    for (uint32_t i = 0U; i < pc_link_usb_rx_len; i++)
    {
        PcLink_RxByte(&pc_link_usb_parser, data[i]);
    }

    /* 处理完才让 USB 收下一包。要先清指针再放行：一放行，下一包随时会来，后清就把它的清掉了 */
    pc_link_usb_rx_data = NULL;
    HAL_NVIC_DisableIRQ(OTG_FS_IRQn);
    (void)USBD_CDC_ReceivePacket(&hUsbDeviceFS);        /* 正好拔掉了会失败，不用管：重新插上时库自己会放行第一包 */
    HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
}

void PcLink_USB_Send(const uint8_t *data, uint16_t len)
{
    if (len > (PC_LINK_USB_TX_LEN - pc_link_usb_tx_len))
    {
        return;     /* 整段丢掉，不能只放进去半帧 */
    }
    memcpy(&pc_link_usb_tx_buffer[pc_link_usb_tx_fill][pc_link_usb_tx_len], data, len);
    pc_link_usb_tx_len = (uint16_t)(pc_link_usb_tx_len + len);
    PcLink_USB_Flush();
}
