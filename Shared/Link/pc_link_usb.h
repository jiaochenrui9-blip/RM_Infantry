#ifndef PC_LINK_USB_H
#define PC_LINK_USB_H

#include "main.h"

/*
 * pc_link 的 USB 部分：C 板的 micro USB 当虚拟串口（CDC），直接接树莓派这类小电脑。帧和串口那路（pc_link_dma）一样，
 * 波特率设多少都不影响。
 *   收：USB 中断里收下一包（最多 64 B），主循环处理完它才让 USB 收下一包。没处理完时后面的数据留在对面排队，不会丢。
 *   发：先攒进缓冲，等 USB 空了一起发。对面来取之前数据一直留在缓冲里，它隔多久取一次都不会丢字节。
 * .ioc 里要开：USB_OTG_FS 的 Device_Only、USB_DEVICE 的 CDC。OTG_FS 的中断优先级要比 BMI088 的 SPI 和 DMA 低：
 * 比它们高的时候，插上 USB 后 BMI088 的采样停过。
 * usbd_cdc_if.c 的 CDC_Receive_FS 里只调 PcLink_USB_RxCallback，不再调 USBD_CDC_ReceivePacket。
 * 虚拟串口只有一个，给 pc_link 用了就不能再发 VOFA。
 */

/* USB 中断里（CDC_Receive_FS）调：收到一包。data 指的缓冲在 PcLink_USB_Process 处理完之前不会变 */
void PcLink_USB_RxCallback(const uint8_t *data, uint32_t len);

/* 主循环每周期调：把攒着没发的发出去，再把收到的一包交给 PcLink_RxByte。一个周期最多处理一包 */
void PcLink_USB_Process(void);

/* 发一段数据（会先拷一份）。USB 空着马上发；上一段还没被取走就先攒着，攒满了（512 B）这一段整个丢掉。
   USB 没插、对面没有程序打开这个串口时一直没人来取，打开以后先收到的是攒下的那点旧数据 */
void PcLink_USB_Send(const uint8_t *data, uint16_t len);

#endif /* PC_LINK_USB_H */
