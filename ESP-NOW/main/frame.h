#ifndef FRAME_H
#define FRAME_H

#include <stdint.h>

/*
 * 串口帧，和 RM-Link（Upper_Computer）、RM-Tuner（Tuner_Computer）、C 板 Shared/Link/pc_link 同一格式：
 *   SOF 0xA5 | data_len(u16) | seq(u8) | CRC8 | cmd(u16) | data(n) | CRC16，小端，帧长 n + 9
 * CRC 和裁判系统一样：CRC8 反射多项式 0x8C、初值 0xFF，校验前 4 字节；
 * CRC16 反射多项式 0x8408、初值 0xFFFF，校验 CRC16 之前的全部字节。
 * ESP32 只按帧切开转发，cmd 和 data 不看。
 */
#define FRAME_SOF           0xA5U   /* 帧的第一个字节 */
#define FRAME_MAX_DATA_LEN  180U    /* RM-Tuner 的上限，和 C 板的 PC_LINK_MAX_DATA_LEN 一样 */
#define FRAME_OVERHEAD      9U      /* 帧头 5 + cmd 2 + CRC16 2 */
#define FRAME_MAX_LEN       (FRAME_MAX_DATA_LEN + FRAME_OVERHEAD)

/* 串口收到一个字节就调一次。收齐一帧、两个 CRC 都对时返回帧长，帧在 Frame_Get() 里，
   下次调之前有效；别的时候返回 0 */
uint16_t Frame_RxByte(uint8_t byte);
const uint8_t *Frame_Get(void);

/* 打包一帧写进 out（要有 len + FRAME_OVERHEAD 字节），seq 自己加，返回帧长；len 超过上限返回 0 */
uint16_t Frame_Pack(uint8_t *out, uint16_t cmd, const void *data, uint16_t len);

#endif /* FRAME_H */
