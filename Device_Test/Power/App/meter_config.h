#ifndef METER_CONFIG_H
#define METER_CONFIG_H

/* INA228：A0、A1 接地，七位地址 0x40 */
#define INA228_ADDRESS             0x40U
#define INA228_I2C_TIMEOUT_MS      5U
/* 分流电阻 R5：2 mΩ 5 W（HoSS3920-5W-2mR-1%，原理图上标的 1 mΩ 不对）。ADCRANGE = 0 时量程 ±81.92 A，
   持续电流受电阻额定限制，约 50 A */
#define INA228_SHUNT_OHM           0.002f
/* 连续转换分流压差和母线电压，各 540 µs、平均 16 次，一个窗口 17.28 ms（手册 7.6.1.2） */
#define INA228_ADC_CONFIG_VALUE    0xB922U

/* 底盘 CAN1 上要听的 JM 帧（格式见 Shared/Devices/JM/jm.c）。轮子节点号 1~4，和 Chassis_JM 的 chassis_config.h 一致 */
#define METER_JM_FEEDBACK_ID       0x300U   /* + 节点号，电机回帧：Byte4~5 速度 int16，0.1 rad/s */
#define METER_JM_IQ_ID             0x4C0U   /* + 节点号，F405 的指令：Byte0~1 Iq int16，mA */
#define METER_WHEEL_COUNT          4U
/* 一个窗口里每个轮子至少有这么多对“指令 + 回帧”才算全程在出力。F405 每 2 ms 给每个轮子发一帧，
   一个窗口 8~9 次，其中最多一次被问状态顶掉 */
#define METER_WHEEL_MIN_REPLIES    7U

/* 发出的帧：标准帧，高字节在前。Σ 是四个轮子各自在窗口里取平均后相加。
   四个轮子没全程出力时只发前 2 字节 */
#define METER_CAN_ID               0x0F0U
#define METER_POWER_LSB_W          0.1f     /* Byte0~1 int16：母线功率，往回送电为负 */
#define METER_SUM_IW_LSB           0.05f    /* Byte2~3 int16：Σ I·ω，A·rad/s */
#define METER_SUM_II_LSB           0.05f    /* Byte4~5 uint16：Σ I²，A² */
#define METER_SUM_W_LSB            0.01f    /* Byte6~7 uint16：Σ |ω|，rad/s */

#define METER_ALERT_TIMEOUT_MS     100U     /* 这么久没有 ALERT 就重新配置 INA228 */
#define METER_LED_TOGGLE_WINDOWS   29U      /* LED 约 0.5 s 翻一次 */

#endif
