#ifndef PC_LINK_H
#define PC_LINK_H

#include <stdint.h>

/*
 * 上位机到本板有两条路，帧一样，可以同时接着，中间的 ESP32、树莓派只透传：
 *   桥端 ESP32 ═ESP-NOW═ 车端 ESP32 ⇄ 串口 ⇄ 本板（pc_link_dma.c）
 *   Wi-Fi ═UDP═ 树莓派 pi_bridge ⇄ USB 虚拟串口 ⇄ 本板（pc_link_usb.c）
 * 这个文件只管协议：一个字节一个字节地拆帧（PcLink_RxByte），拆出来的帧存好结果，供别人来取。
 * 两条路各拆各的帧，结果只存一份，后到的盖掉先到的。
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

/* 命令码。0x04xx 是调参（RM-Tuner），这里只收下排队，App/tuner 来取；没有 App/tuner 的工程等于不认 */
#define PC_LINK_CMD_HEARTBEAT   0x0001U     /* PC ⇄ 车：车端把 timestamp 原样回显，PC 算往返时间 */
#define PC_LINK_CMD_ESTOP       0x0002U     /* PC → 车：data[0] 1 急停 / 0 解除，data[1] 原因（不用）；车端回 ACK */
#define PC_LINK_CMD_ROBOT       0x0102U     /* PC → 车：控制帧（RM-Link 里叫 CHASSIS_CMD），50 Hz */
#define PC_LINK_CMD_CAR_STATUS  0x0201U     /* 车 → PC：状态 */
#define PC_LINK_CMD_PARAM_SET   0x0401U     /* PC → 车：写一个参数；车端回 PARAM_VALUE，不另回 ACK */
#define PC_LINK_CMD_PARAM_GET   0x0402U     /* PC → 车：data 是参数 ID（u16）。读一个回 PARAM_VALUE；读全部逐个回，发完回 ACK */
#define PC_LINK_CMD_PARAM_VALUE 0x0403U     /* 车 → PC：一个参数现在的值 */
#define PC_LINK_CMD_STEP_TEST   0x0405U     /* PC → 车：激励；车端回 ACK */
#define PC_LINK_CMD_SYS_CTRL    0x0406U     /* PC → 车：波形开关、恢复默认、云台使能、小陀螺；车端回 ACK */
#define PC_LINK_CMD_ACK         0x0407U     /* 车 → PC：应答 */
#define PC_LINK_CMD_WAVE_BATCH  0x0408U     /* 车 → PC：波形，一帧装几个采样（0x0404 一帧一个采样，本板不发） */

/* 心跳的 src、state */
#define PC_LINK_SRC_PC          0U
#define PC_LINK_SRC_CAR         2U
#define PC_LINK_STATE_NORMAL    0U
#define PC_LINK_STATE_RELAX     2U          /* 无力：急停、上位机掉线、没使能、云台电机掉线都算 */

/* ACK 的 result、PARAM_VALUE 的 status */
#define PC_LINK_RESULT_OK           0U
#define PC_LINK_RESULT_UNKNOWN      1U      /* 没有这个参数、波形组、激励对象 */
#define PC_LINK_RESULT_OUT_OF_RANGE 2U      /* 数值超范围，激励会走出软限位 */
#define PC_LINK_RESULT_READONLY     3U      /* 现在不许：有的参数闭环时不许改；没使能不许发激励；急停、RM-Link 在控时不许使能；
                                               云台没用 IMU 使能时不许开小陀螺 */
#define PC_LINK_RESULT_ERROR        4U      /* 做不了：电机掉线、IMU 没好时使能；不认识的 action */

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

/* PARAM_GET 的参数 ID 填它就是读全部 */
#define PC_LINK_PARAM_ALL           0xFFFFU

/* SYS_CTRL 的 action（3 存 Flash 本板没做，回 ERROR；4 作废） */
#define PC_LINK_SYS_WAVE_STOP       0U
#define PC_LINK_SYS_WAVE_START      1U      /* arg 是波形组：0 yaw，1 pitch，4 IMU */
#define PC_LINK_SYS_RESET_PARAMS    2U      /* 全部参数恢复成编译时的值 */
#define PC_LINK_SYS_GIMBAL_MODE     5U      /* 调参时云台的使能，arg：0 无力，1 编码器模式，2 IMU 模式（同 GimbalMode_e） */
#define PC_LINK_SYS_CHASSIS_SPIN    6U      /* 调参时的小陀螺，arg：0 停，1 转 */

/* STEP_TEST 的 type */
#define PC_LINK_EXCITE_STOP         0U
#define PC_LINK_EXCITE_STEP         1U
#define PC_LINK_EXCITE_SQUARE       2U
#define PC_LINK_EXCITE_SINE         3U

/* 一帧波形装多少：168 B 的 data，离上限 180 B 不够再装一个采样 */
#define PC_LINK_WAVE_CHANNELS       8U
#define PC_LINK_WAVE_SAMPLES        5U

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

typedef struct __attribute__((packed))
{
    uint16_t id;
    float value;
} PcLink_ParamSet_t;        /* 0x0401 写参数，6 B */

typedef struct __attribute__((packed))
{
    uint16_t id;
    float value;            /* 现在生效的值；没写成时就是原来的值 */
    uint8_t status;         /* PC_LINK_RESULT_* */
} PcLink_ParamValue_t;      /* 0x0403 参数值，7 B */

typedef struct __attribute__((packed))
{
    uint8_t axis;           /* 0 yaw，1 pitch（2 底盘、3 摩擦轮、4 拨弹本板没接） */
    uint8_t type;           /* PC_LINK_EXCITE_* */
    float amplitude;        /* deg，在停住的角上加这么多；方波、正弦是正负两边 */
    float freq_hz;          /* 方波、正弦用 */
    uint32_t duration_ms;   /* 到时间回到原来的角 */
} PcLink_StepTest_t;        /* 0x0405 激励，14 B */

typedef struct __attribute__((packed))
{
    uint8_t action;         /* PC_LINK_SYS_* */
    uint8_t arg;
} PcLink_SysCtrl_t;         /* 0x0406 系统控制，2 B */

/* 不写 packed：字段本来就是对齐的，写了反而不能把 ch 的地址传出去 */
typedef struct
{
    uint32_t first_ms;      /* 第一个采样的 HAL tick */
    uint8_t group;          /* 0 yaw，1 pitch，4 IMU */
    uint8_t channels;       /* 每个采样几个通道 */
    uint8_t samples;        /* 这一帧几个采样 */
    uint8_t period_ms;      /* 相邻两个采样隔多久，上位机用它推后面几个的时刻 */
    float ch[PC_LINK_WAVE_SAMPLES][PC_LINK_WAVE_CHANNELS];
} PcLink_WaveBatch_t;       /* 0x0408 波形，168 B */

/* 收到的一帧调参帧，不是协议里的布局 */
typedef struct
{
    uint16_t cmd;                               /* PC_LINK_CMD_* */
    uint8_t seq;                                /* 回 ACK 用 */
    uint8_t len;                                /* data 段长度 */
    uint8_t data[sizeof(PcLink_StepTest_t)];    /* 上位机发来的几种里激励最长 */
} PcLink_TunerFrame_t;

/* 一条路的拆帧状态，全 0 就是初始状态。每条路自己存一份：两条路的字节混进同一份，两边的帧都会坏 */
typedef struct
{
    uint8_t frame[PC_LINK_MAX_DATA_LEN + PC_LINK_OVERHEAD];     /* 收到的原始字节，CRC 要按原样算 */
    uint16_t pos;                                               /* frame 里已有的字节数，0 = 在找帧头 */
} PcLink_Parser_t;

/* ---- 收 ---- */

/* 收到一个字节就调一次（pc_link_dma.c、pc_link_usb.c 在主循环里调），parser 是这条路自己的那份。
   收齐一帧、校验都对，就按命令码存结果 */
void PcLink_RxByte(PcLink_Parser_t *parser, uint8_t byte);

/* 取最新的控制帧。在线（PC_LINK_TIMEOUT_MS 内收到过）且没急停返回 1，否则返回 0 */
uint8_t PcLink_GetRobotCmd(PcLink_RobotCmd_t *cmd);

/* 急停锁着返回 1：急停帧 active=1 或控制帧带 ESTOP 位就锁上，只有急停帧 active=0 能解 */
uint8_t PcLink_IsEstop(void);

/* 有一个心跳要回就返回 1 并给出它的 timestamp；取一次就清掉 */
uint8_t PcLink_TakeHeartbeat(uint32_t *timestamp_ms);

/* 有一个急停帧要应答就返回 1 并给出它的 seq；取一次就清掉 */
uint8_t PcLink_TakeEstopAck(uint8_t *seq);

/* 取一帧调参帧（PARAM_SET、PARAM_GET、STEP_TEST、SYS_CTRL），按收到的先后；没有了返回 0。每周期取到没有为止 */
uint8_t PcLink_TakeTunerFrame(PcLink_TunerFrame_t *frame);

/* timeout_ms 内收到过上位机的心跳或调参帧返回 1。RM-Tuner 不发控制帧，它断没断开看这个 */
uint8_t PcLink_IsPcAlive(uint32_t timeout_ms);

/* ---- 发 ---- */

/* 打包一帧写进 out，返回帧长；out_size 不够返回 0 */
uint16_t PcLink_Pack(uint8_t *out, uint16_t out_size, uint16_t cmd, const void *data, uint16_t len);

#endif /* PC_LINK_H */
