#ifndef ELRS_CRSF_H
#define ELRS_CRSF_H

#include <stdint.h>

/* ELRS CRSF 协议常量定义 */
#define ELRS_CRSF_CHANNEL_COUNT       16U
#define ELRS_CRSF_ONLINE_TIMEOUT_MS   200U      /* 超过该时间未收到有效通道帧则判离线（ms） */

/* CRSF 11-bit 通道原始值范围（典型值 172 ~ 1811，中位 992） */
#define ELRS_CRSF_VALUE_MIN           172U
#define ELRS_CRSF_VALUE_MID           992U
#define ELRS_CRSF_VALUE_MAX           1811U

/* 初始化 CRSF 解析状态与通道缓存（通道默认置中位） */
void ELRS_CRSF_Init(void);
/* 逐字节喂入串口收到的 CRSF 数据流 */
void ELRS_CRSF_UART_RxCallback(uint8_t byte);

/* 判断遥控是否在线（依据最近一次有效通道帧时间戳） */
uint8_t ELRS_CRSF_IsOnline(uint32_t now_tick);
/* 获取指定通道原始值（ch 范围 1~16） */
uint16_t ELRS_CRSF_GetChannel(uint8_t ch);
/* 原子拷贝全部 16 个通道原始值，确保同一控制周期使用同一帧数据 */
void ELRS_CRSF_GetChannels(uint16_t ch[ELRS_CRSF_CHANNEL_COUNT]);
/* 获取统计与状态信息，便于调试观察 */
uint32_t ELRS_CRSF_GetLastUpdateTime(void);
uint32_t ELRS_CRSF_GetValidFrameCount(void);
uint32_t ELRS_CRSF_GetCrcErrorCount(void);

/* 通道原始值转换为脉宽（1000~2000 us）或归一化值（-1.0 ~ 1.0） */
uint16_t ELRS_CRSF_RawToUs(uint16_t raw);
float ELRS_CRSF_RawToNormalized(uint16_t raw);

#endif /* ELRS_CRSF_H */
