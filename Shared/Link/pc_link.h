#ifndef PC_LINK_H
#define PC_LINK_H

#include <stdint.h>

/*
 * 上位机 ⇄ 桥端 ESP32 ═ESP-NOW═ 车端 ESP32 ⇄ 串口 ⇄ 本板。两块 ESP32 只透传，不看内容。
 * 这个文件只管协议：一个字节一个字节地拆帧（PcLink_RxByte），拆出来的帧存好结果，供别人来取。
 * 串口和 DMA 在 pc_link_dma.c，它把收到的字节交给 PcLink_RxByte。
 *
 * 帧和 RM-Link（Upper_Computer）、RM-Tuner（Tuner_Computer）一样，命令码两边合成一张表（见 ESP-NOW/notes.md）：
 *   SOF 0xA5 | data_len(u16) | seq(u8) | CRC8 | cmd(u16) | data(n) | CRC16，小端，帧长 n + 9
 * CRC 和裁判系统一样：CRC8 反射多项式 0x8C、初值 0xFF，校验前 4 字节；
 * CRC16 反射多项式 0x8408、初值 0xFFFF，校验 CRC16 之前的全部字节。
 */
#define PC_LINK_MAX_DATA_LEN    180U    /* RM-Tuner 的上限；RM-Link 自己的帧都在 64 B 以内 */
#define PC_LINK_OVERHEAD        9U      /* 帧头 5 + cmd 2 + CRC16 2 */

/* 上位机 50 Hz 发控制帧，这么久没收到就算掉线（连丢 5 帧） */
#define PC_LINK_TIMEOUT_MS      100U

/* 命令码（这版只有控制要用的几个；调参的 0x04xx 接调参时再加） */
#define PC_LINK_CMD_HEARTBEAT   0x0001U     /* PC ⇄ 车：车端把 timestamp 原样回显，PC 算往返时间 */
#define PC_LINK_CMD_ESTOP       0x0002U     /* PC → 车：data[0] 1 急停 / 0 解除，data[1] 原因（不用）；车端回 ACK */
#define PC_LINK_CMD_ROBOT       0x0102U     /* PC → 车：控制帧（RM-Link 里叫 CHASSIS_CMD），50 Hz */
#define PC_LINK_CMD_CAR_STATUS  0x0201U     /* 车 → PC：状态 */
#define PC_LINK_CMD_ACK         0x0407U     /* 车 → PC：应答 */

/* 心跳的 src、state */
#define PC_LINK_SRC_PC          0U
#define PC_LINK_SRC_CAR         2U
#define PC_LINK_STATE_NORMAL    0U
#define PC_LINK_STATE_RELAX     2U          /* 无力：急停、没收到控制帧、上位机没使能都算 */

#define PC_LINK_RESULT_OK       0U

/* 控制帧的 mode，数值是协议内容。RM-Link 只发 0~3 */
#define PC_LINK_MODE_RELAX          0U
#define PC_LINK_MODE_FOLLOW         1U      /* 底盘跟随云台 */
#define PC_LINK_MODE_SPIN           2U      /* 小陀螺 */
#define PC_LINK_MODE_INDEPENDENT    3U      /* 底盘不转（上位机的 wz 这版不用） */
#define PC_LINK_MODE_PRECISE        4U      /* 协议里是限速 30% 的跟随，RM-Link 不发 */
                                            /* 5 AUTO 保留，本板当无力 */

/* 控制帧的 flags */
#define PC_LINK_FLAG_ENABLE     (1U << 0)
#define PC_LINK_FLAG_FRICTION   (1U << 1)
#define PC_LINK_FLAG_FIRE       (1U << 2)
                                            /* bit3 AIM（自瞄）这版不用 */
#define PC_LINK_FLAG_ESTOP      (1U << 4)

/* CAR_STATUS 的 err_code（bit1 欠压、bit2 过温、bit3 失控保护本板不填） */
#define PC_LINK_ERR_MOTOR_OFFLINE   (1U << 0)

/* 下面几个是帧里 data 段的布局，和两个上位机逐字节一致。按 1 字节对齐、直接 memcpy，靠的是 STM32 和 PC 都是小端 */

typedef struct __attribute__((packed))
{
    uint8_t mode;           /* PC_LINK_MODE_* */
    uint8_t flags;          /* PC_LINK_FLAG_* */
    int16_t vx;             /* mm/s，云台朝向坐标系，沿枪口为正 */
    int16_t vy;             /* mm/s，枪口左边为正 */
    int16_t wz;             /* mrad/s，逆时针为正，只在 INDEPENDENT 有意义 */
    int16_t yaw;            /* 0.01°，云台 yaw 对地目标，-180°~180° */
    int16_t pitch;          /* 0.01°，云台 pitch 目标，抬头为正。对地角还是编码器角看云台工程，和 CAR_STATUS 的 gimbal_pitch 同一种 */
    uint8_t speed_level;    /* %，上位机已经乘进 vx、vy 了 */
    uint8_t shoot;          /* 0 不发 / 1 单发 / 2 连发 */
    uint16_t reserved;
} PcLink_RobotCmd_t;        /* 0x0102 控制帧，16 B */

typedef struct __attribute__((packed))
{
    uint8_t mode;
    uint8_t flags;
    uint16_t battery_mv;
    int16_t vx;             /* mm/s */
    int16_t vy;
    int16_t wz;             /* mrad/s */
    int16_t heading;        /* 0.01°，底盘对地航向 */
    int16_t gimbal_yaw;     /* 0.01°，云台 yaw 对地角 */
    int16_t gimbal_pitch;   /* 0.01° */
    uint16_t err_code;
    int8_t temp;            /* ℃ */
    uint8_t cpu_load;       /* % */
} PcLink_CarStatus_t;       /* 0x0201 状态，20 B */

typedef struct __attribute__((packed))
{
    uint32_t timestamp_ms;  /* 发送方的 ms 时间戳 */
    uint8_t src;            /* PC_LINK_SRC_* */
    uint8_t state;          /* PC_LINK_STATE_* */
} PcLink_Heartbeat_t;       /* 0x0001 心跳，6 B */

typedef struct __attribute__((packed))
{
    uint16_t cmd;           /* 被应答的命令码 */
    uint8_t seq;            /* 被应答帧的 seq */
    uint8_t result;         /* PC_LINK_RESULT_* */
} PcLink_Ack_t;             /* 0x0407 应答，4 B */

/* ---- 收 ---- */

/* 收到一个字节就调一次（pc_link_dma.c 在主循环里调）。收齐一帧、校验都对，就按命令码存结果 */
void PcLink_RxByte(uint8_t byte);

/* 取最新的控制帧。在线（PC_LINK_TIMEOUT_MS 内收到过）且没急停返回 1，否则返回 0 */
uint8_t PcLink_GetRobotCmd(PcLink_RobotCmd_t *cmd);

/* 急停锁着返回 1：急停帧 active=1 或控制帧带 ESTOP 位就锁上，只有急停帧 active=0 能解 */
uint8_t PcLink_IsEstop(void);

/* 有一个心跳要回就返回 1 并给出它的 timestamp；取一次就清掉 */
uint8_t PcLink_TakeHeartbeat(uint32_t *timestamp_ms);

/* 有一个急停帧要应答就返回 1 并给出它的 seq；取一次就清掉 */
uint8_t PcLink_TakeEstopAck(uint8_t *seq);

/* ---- 发 ---- */

/* 打包一帧写进 out，返回帧长；out_size 不够返回 0 */
uint16_t PcLink_Pack(uint8_t *out, uint16_t out_size, uint16_t cmd, const void *data, uint16_t len);

#endif /* PC_LINK_H */
