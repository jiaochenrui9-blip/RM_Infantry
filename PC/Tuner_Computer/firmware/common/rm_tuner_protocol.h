/*
 * rm_tuner_protocol.h —— RM-Tuner 无线调参协议（C/C++ 单头文件实现）
 *
 * 适用平台：经典 ESP32 (Arduino / ESP-IDF)、PC 端测试。STM32 用的是 Shared/Link/pc_link.h，布局逐字节一样。
 * 帧格式和控制上位机 RM-Link 相同；命令码和 RM-Link 合成一张表（见 Wireless/ESP-NOW/notes.md），
 * 0x0001 心跳、0x0002 急停、0x0201 车状态、0x0202 链路状态两边共用。
 *
 * 帧结构（小端）：
 *   SOF(1)=0xA5 | data_len(2) | seq(1) | CRC8(1) | cmd_id(2) | data(n) | CRC16(2)
 *   帧总长 = n + 9，最大单帧 189 字节（小于 ESP-NOW 250 字节上限）。
 *
 * 注意：Arduino IDE 不便于跨目录 include，因此 common / esp32_tuner_bridge /
 *       esp32_tuner_car 三个目录下各保留一份相同拷贝，修改时须同步。
 */
#ifndef RM_TUNER_PROTOCOL_H
#define RM_TUNER_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define RMT_SOF           0xA5U
#define RMT_HEADER_LEN    5U
#define RMT_OVERHEAD      9U
#define RMT_MAX_DATA_LEN  180U
#define RMT_MAX_FRAME     (RMT_MAX_DATA_LEN + RMT_OVERHEAD)
#define RMT_WAVE_MAX_CH   8U

/* ==================== 命令码定义 ==================== */
enum
{
    RMT_CMD_HEARTBEAT   = 0x0001U,  /* PC <-> Car：心跳回显测 RTT */
    RMT_CMD_ESTOP       = 0x0002U,  /* PC -> Car：急停 / 解除（和 RM-Link 共用这个命令码和布局） */
    RMT_CMD_CAR_STATUS  = 0x0201U,  /* Car -> PC：车状态（和 RM-Link 共用），调参只看其中的急停位 */
    RMT_CMD_LINK_STATUS = 0x0202U,  /* Bridge -> PC：ESP-NOW 链路状态（5 Hz） */
    RMT_CMD_PARAM_SET   = 0x0401U,  /* PC -> Car：写入单个浮点参数 */
    RMT_CMD_PARAM_GET   = 0x0402U,  /* PC -> Car：读取单个或全部参数（0xFFFF 为全部） */
    RMT_CMD_PARAM_VALUE = 0x0403U,  /* Car -> PC：上报单个参数值 */
    RMT_CMD_WAVE_DATA   = 0x0404U,  /* Car -> PC：多通道实时波形，一帧一个采样 */
    RMT_CMD_STEP_TEST   = 0x0405U,  /* PC -> Car：阶跃 / 正弦激励测试指令 */
    RMT_CMD_SYS_CTRL    = 0x0406U,  /* PC -> Car：系统控制（波形开关/恢复默认/云台使能/小陀螺） */
    RMT_CMD_ACK         = 0x0407U,  /* Car -> PC：通用应答 */
    RMT_CMD_WAVE_BATCH  = 0x0408U   /* Car -> PC：多通道实时波形，一帧几个采样 */
};

/* ==================== 特殊参数 ID 与状态码 ==================== */
#define RMT_PARAM_ID_ALL        0xFFFFU  /* 读取全部参数时使用 */

enum
{
    RMT_STATUS_OK          = 0U,    /* 成功 */
    RMT_STATUS_UNKNOWN_ID  = 1U,    /* 未知参数 ID */
    RMT_STATUS_OUT_OF_RANGE = 2U,   /* 数值越界 */
    RMT_STATUS_READONLY    = 3U,    /* 只读或当前模式不可写 */
    RMT_STATUS_ERROR       = 4U     /* 其他错误 */
};

/* 系统控制子命令（RMT_CMD_SYS_CTRL） */
enum
{
    RMT_SYS_WAVE_STOP      = 0U,    /* 停止发送波形 */
    RMT_SYS_WAVE_START     = 1U,    /* 开始发送波形 */
    RMT_SYS_RESET_DEFAULT  = 2U,    /* 恢复默认参数 */
    RMT_SYS_SAVE_FLASH     = 3U,    /* 保存参数到 Flash（若车端支持） */
    /* 4 作废，急停用 RMT_CMD_ESTOP */
    RMT_SYS_GIMBAL_MODE    = 5U,    /* 调参时云台的使能，arg：0 无力，1 编码器模式，2 IMU 模式 */
    RMT_SYS_CHASSIS_SPIN   = 6U     /* 调参时的小陀螺，arg：0 停，1 转；云台用 IMU 模式使能着才能转 */
};

/* 激励波形类型（RMT_CMD_STEP_TEST） */
enum
{
    RMT_EXCITE_STOP        = 0U,    /* 停止激励 */
    RMT_EXCITE_STEP        = 1U,    /* 阶跃信号 */
    RMT_EXCITE_SQUARE      = 2U,    /* 方波信号 */
    RMT_EXCITE_SINE        = 3U     /* 正弦信号 */
};

/* ==================== 参数 ID 表（按整车模块分组） ==================== */
enum
{
    /* 0x01xx：云台 Yaw */
    RMT_P_YAW_ANG_KP        = 0x0101U,
    RMT_P_YAW_ANG_KI        = 0x0102U,
    RMT_P_YAW_ANG_KD        = 0x0103U,
    RMT_P_YAW_SPD_KP        = 0x0104U,
    RMT_P_YAW_SPD_KI        = 0x0105U,
    RMT_P_YAW_SPD_KD        = 0x0106U,
    RMT_P_YAW_INERTIA       = 0x0107U,
    RMT_P_YAW_FRICTION_FF   = 0x0108U,
    RMT_P_YAW_VISCOUS_FF    = 0x0109U,
    RMT_P_YAW_FRICTION_BAND = 0x010AU,
    RMT_P_YAW_ZERO_RAD      = 0x010BU,
    RMT_P_YAW_MIN_DEG       = 0x010CU,
    RMT_P_YAW_MAX_DEG       = 0x010DU,

    /* 0x02xx：云台 Pitch */
    RMT_P_PITCH_ANG_KP      = 0x0201U,
    RMT_P_PITCH_ANG_KI      = 0x0202U,
    RMT_P_PITCH_ANG_KD      = 0x0203U,
    RMT_P_PITCH_SPD_KP      = 0x0204U,
    RMT_P_PITCH_SPD_KI      = 0x0205U,
    RMT_P_PITCH_SPD_KD      = 0x0206U,
    RMT_P_PITCH_GRAVITY_FF  = 0x0207U,
    RMT_P_PITCH_INERTIA     = 0x0208U,
    RMT_P_PITCH_ZERO_RAD    = 0x0209U,
    RMT_P_PITCH_MIN_DEG     = 0x020AU,
    RMT_P_PITCH_MAX_DEG     = 0x020BU,
    RMT_P_PITCH_FRIC_FF     = 0x020CU,
    RMT_P_PITCH_FRIC_BAND   = 0x020DU,

    /* 0x03xx：云台共用参数 */
    RMT_P_GIMBAL_CUR_LIM    = 0x0301U,
    RMT_P_GIMBAL_SPD_LIM    = 0x0302U,
    RMT_P_GIMBAL_RAMP_SPD   = 0x0303U,
    RMT_P_GIMBAL_RAMP_ACC   = 0x0304U,
    RMT_P_GIMBAL_SPD_FF     = 0x0305U,

    /* 0x04xx：底盘（4x M3508 全向轮，Chassis/Chassis_3508） */
    RMT_P_CHASSIS_SPD_KP    = 0x0401U,
    RMT_P_CHASSIS_SPD_KI    = 0x0402U,
    RMT_P_CHASSIS_SPD_KD    = 0x0403U,
    RMT_P_CHASSIS_CUR_LIM   = 0x0404U,
    RMT_P_CHASSIS_MAX_RPM   = 0x0405U,
    RMT_P_CHASSIS_FOLLOW_KP = 0x0406U,
    RMT_P_CHASSIS_FOLLOW_MX = 0x0407U,
    RMT_P_CHASSIS_SPIN_DPS  = 0x0408U,
    RMT_P_CHASSIS_ACC_MPS2  = 0x0409U,
    RMT_P_CHASSIS_WZ_ACC    = 0x040AU,
    RMT_P_CHASSIS_WHEEL_R   = 0x040BU,
    RMT_P_CHASSIS_ROT_R     = 0x040CU,

    /* 0x05xx：发射机构（2x M3508 摩擦轮 + 1x M2006 拨弹轮） */
    RMT_P_FRIC_SPD_KP       = 0x0501U,
    RMT_P_FRIC_SPD_KI       = 0x0502U,
    RMT_P_FRIC_SPD_KD       = 0x0503U,
    RMT_P_FRIC_CUR_LIM      = 0x0504U,
    RMT_P_FRIC_READY_ERR    = 0x0505U,
    RMT_P_FRIC_READY_MS     = 0x0506U,
    RMT_P_FEED_SPD_KP       = 0x0507U,
    RMT_P_FEED_SPD_KI       = 0x0508U,
    RMT_P_FEED_SPD_KD       = 0x0509U,
    RMT_P_FEED_POS_KP       = 0x050AU,
    RMT_P_FEED_POS_KI       = 0x050BU,
    RMT_P_FEED_POS_KD       = 0x050CU,
    RMT_P_FEED_POS_SPDLIM   = 0x050DU,
    RMT_P_FEED_CUR_LIM      = 0x050EU,
    RMT_P_JAM_CUR           = 0x050FU,
    RMT_P_JAM_RPM           = 0x0510U,
    RMT_P_JAM_DETECT_MS     = 0x0511U,
    RMT_P_JAM_REV_DEG       = 0x0512U,

    /* 0x06xx：IMU 恒温（BMI088） */
    RMT_P_INS_TEMP_TARGET   = 0x0601U,
    RMT_P_INS_TEMP_KP       = 0x0602U,
    RMT_P_INS_TEMP_KI       = 0x0603U
};

/* ==================== 负载结构体（1 字节对齐，小端） ==================== */
#pragma pack(push, 1)

/* 0x0001 心跳帧（6 B） */
typedef struct
{
    uint32_t timestamp_ms;  /* 发送方 ms 时间戳，车端原样回显 */
    uint8_t  src;           /* 0=PC, 1=Bridge, 2=Car */
    uint8_t  state;         /* 0=正常, 1=仿真/演示模式, 2=故障/无力 */
} rmt_heartbeat_t;

/* 0x0002 急停帧（2 B） */
typedef struct
{
    uint8_t  active;        /* 1=进入急停（无力并锁住），0=解除（解除后仍无力，要重新使能） */
    uint8_t  reason;        /* 0=手动（RM-Tuner 只发 0），1=失焦，2=链路丢失，3=其他 */
} rmt_estop_t;

/* 0x0202 无线链路状态帧（12 B，发射端 ESP32 自报） */
typedef struct
{
    int8_t   rssi;          /* 最近收到车端包的 RSSI (dBm) */
    uint8_t  channel;       /* WiFi 信道 */
    uint8_t  peer_online;   /* 1=最近 600ms 内收到车端数据 */
    uint8_t  reserved;
    uint16_t tx_ok;         /* ESP-NOW 发送成功累计 */
    uint16_t tx_fail;       /* ESP-NOW 发送失败累计 */
    uint16_t rx_count;      /* ESP-NOW 接收累计 */
    uint16_t loss_permille; /* 最近 64 包发送失败率（千分比） */
} rmt_link_status_t;

/* 0x0401 写参数帧（6 B） */
typedef struct
{
    uint16_t param_id;      /* 参数 ID */
    float    value;         /* IEEE-754 单精度浮点值 */
} rmt_param_set_t;

/* 0x0402 读参数帧（2 B） */
typedef struct
{
    uint16_t param_id;      /* 指定参数 ID，或 0xFFFF 表示读取全部 */
} rmt_param_get_t;

/* 0x0403 参数值上报帧（7 B） */
typedef struct
{
    uint16_t param_id;      /* 参数 ID */
    float    value;         /* 当前生效值 */
    uint8_t  status;        /* RMT_STATUS_* */
} rmt_param_value_t;

/* 0x0404 多通道波形帧头（6 B + ch_count * 4 B） */
typedef struct
{
    uint32_t timestamp_ms;  /* 车端时间戳 (ms) */
    uint8_t  group_id;      /* 当前波形组：0=Yaw, 1=Pitch, 2=底盘, 3=发射, 4=IMU */
    uint8_t  ch_count;      /* 有效通道数（1..8） */
    float    ch[RMT_WAVE_MAX_CH]; /* 最多 8 通道浮点数据 */
} rmt_wave_data_t;

/* 0x0408 一帧几个采样的波形帧头（8 B），后面是 float ch[sample_count][ch_count] */
typedef struct
{
    uint32_t first_ms;      /* 第一个采样的车端时间戳 (ms) */
    uint8_t  group_id;      /* 同 rmt_wave_data_t */
    uint8_t  ch_count;      /* 每个采样几个通道（1..8） */
    uint8_t  sample_count;  /* 这一帧几个采样 */
    uint8_t  period_ms;     /* 相邻两个采样隔多久 */
} rmt_wave_batch_t;

/* 0x0405 阶跃 / 激励测试指令（14 B） */
typedef struct
{
    uint8_t  target_axis;   /* 0=Yaw, 1=Pitch, 2=底盘轮速, 3=摩擦轮, 4=拨弹轮 */
    uint8_t  wave_type;     /* RMT_EXCITE_* */
    float    amplitude;     /* 目标幅值（deg 或 rpm） */
    float    freq_hz;       /* 频率 Hz（方波/正弦有效） */
    uint32_t duration_ms;   /* 持续时间 ms */
} rmt_step_test_t;

/* 0x0406 系统控制帧（2 B） */
typedef struct
{
    uint8_t  action;        /* RMT_SYS_* */
    uint8_t  arg;           /* 附加参数（如波形组 ID 或频率档位） */
} rmt_sys_ctrl_t;

/* 0x0407 通用应答帧（4 B） */
typedef struct
{
    uint16_t cmd_id;        /* 被应答的命令码 */
    uint8_t  seq;           /* 被应答帧的序号 */
    uint8_t  result;        /* RMT_STATUS_* */
} rmt_ack_t;

#pragma pack(pop)

/* 编译期结构体长度校验 */
typedef char rmt_chk_hb[(sizeof(rmt_heartbeat_t) == 6) ? 1 : -1];
typedef char rmt_chk_es[(sizeof(rmt_estop_t) == 2) ? 1 : -1];
typedef char rmt_chk_ls[(sizeof(rmt_link_status_t) == 12) ? 1 : -1];
typedef char rmt_chk_ps[(sizeof(rmt_param_set_t) == 6) ? 1 : -1];
typedef char rmt_chk_pg[(sizeof(rmt_param_get_t) == 2) ? 1 : -1];
typedef char rmt_chk_pv[(sizeof(rmt_param_value_t) == 7) ? 1 : -1];
typedef char rmt_chk_wb[(sizeof(rmt_wave_batch_t) == 8) ? 1 : -1];
typedef char rmt_chk_st[(sizeof(rmt_step_test_t) == 14) ? 1 : -1];
typedef char rmt_chk_sc[(sizeof(rmt_sys_ctrl_t) == 2) ? 1 : -1];
typedef char rmt_chk_ak[(sizeof(rmt_ack_t) == 4) ? 1 : -1];

/* ==================== CRC8 / CRC16（与 RM 裁判系统一致） ==================== */
static inline uint8_t rmt_crc8(const uint8_t *p, size_t n, uint8_t c)
{
    while (n--)
    {
        c ^= *p++;
        for (int b = 0; b < 8; b++)
        {
            c = (c & 1U) ? (uint8_t)((c >> 1) ^ 0x8CU) : (uint8_t)(c >> 1);
        }
    }
    return c;
}

static inline uint16_t rmt_crc16(const uint8_t *p, size_t n, uint16_t c)
{
    while (n--)
    {
        c ^= *p++;
        for (int b = 0; b < 8; b++)
        {
            c = (c & 1U) ? (uint16_t)((c >> 1) ^ 0x8408U) : (uint16_t)(c >> 1);
        }
    }
    return c;
}

/* ==================== 打包函数 ==================== */
static inline size_t rmt_pack(uint8_t *out, uint16_t cmd, const void *data, uint16_t len, uint8_t seq)
{
    if (len > RMT_MAX_DATA_LEN)
    {
        return 0;
    }
    out[0] = (uint8_t)RMT_SOF;
    out[1] = (uint8_t)(len & 0xFFU);
    out[2] = (uint8_t)(len >> 8);
    out[3] = seq;
    out[4] = rmt_crc8(out, 4U, 0xFFU);
    out[5] = (uint8_t)(cmd & 0xFFU);
    out[6] = (uint8_t)(cmd >> 8);
    if ((len > 0U) && (data != NULL))
    {
        memcpy(out + 7U, data, len);
    }
    uint16_t crc = rmt_crc16(out, (size_t)(7U + len), 0xFFFFU);
    out[7U + len] = (uint8_t)(crc & 0xFFU);
    out[8U + len] = (uint8_t)(crc >> 8);
    return (size_t)len + RMT_OVERHEAD;
}

/* ==================== 字节流状态机解析器 ==================== */
typedef struct
{
    uint8_t  frame[RMT_MAX_FRAME];
    uint16_t idx;
    uint16_t need;
    /* 解析成功后的结果字段 */
    uint16_t cmd;
    uint16_t len;
    uint8_t  seq;
    const uint8_t *data;
    uint16_t frame_len;
    /* 错误统计 */
    uint32_t ok;
    uint32_t crc8_err;
    uint32_t crc16_err;
    uint32_t len_err;
} rmt_parser_t;

static inline void rmt_parser_init(rmt_parser_t *p)
{
    memset(p, 0, sizeof(*p));
}

/* 逐字节喂入解析器，返回 1 表示收到一帧合法数据 */
static inline int rmt_parser_feed(rmt_parser_t *p, uint8_t b)
{
    if (p->idx == 0U)
    {
        if (b != RMT_SOF)
        {
            return 0;
        }
        p->frame[p->idx++] = b;
        return 0;
    }

    p->frame[p->idx++] = b;
    if (p->idx == RMT_HEADER_LEN)
    {
        uint16_t len = (uint16_t)(p->frame[1] | ((uint16_t)p->frame[2] << 8));
        if (rmt_crc8(p->frame, 4U, 0xFFU) != p->frame[4])
        {
            p->crc8_err++;
            p->idx = 0U;
            return 0;
        }
        if (len > RMT_MAX_DATA_LEN)
        {
            p->len_err++;
            p->idx = 0U;
            return 0;
        }
        p->need = (uint16_t)(len + RMT_OVERHEAD);
        return 0;
    }

    if ((p->idx > RMT_HEADER_LEN) && (p->idx == p->need))
    {
        uint16_t len = (uint16_t)(p->need - RMT_OVERHEAD);
        uint16_t calc_crc = rmt_crc16(p->frame, (size_t)(7U + len), 0xFFFFU);
        uint16_t recv_crc = (uint16_t)(p->frame[7U + len] | ((uint16_t)p->frame[8U + len] << 8));
        p->idx = 0U;
        if (calc_crc != recv_crc)
        {
            p->crc16_err++;
            return 0;
        }
        p->cmd = (uint16_t)(p->frame[5] | ((uint16_t)p->frame[6] << 8));
        p->len = len;
        p->seq = p->frame[3];
        p->data = p->frame + 7U;
        p->frame_len = p->need;
        p->ok++;
        return 1;
    }

    return 0;
}

/* 一次性校验完整数据包（ESP-NOW 回调使用），合法返回帧长度，否则返回 0 */
static inline size_t rmt_check_frame(const uint8_t *buf, size_t n)
{
    if ((n < RMT_OVERHEAD) || (buf[0] != RMT_SOF))
    {
        return 0;
    }
    if (rmt_crc8(buf, 4U, 0xFFU) != buf[4])
    {
        return 0;
    }
    uint16_t len = (uint16_t)(buf[1] | ((uint16_t)buf[2] << 8));
    if ((len > RMT_MAX_DATA_LEN) || (n < (size_t)len + RMT_OVERHEAD))
    {
        return 0;
    }
    uint16_t calc_crc = rmt_crc16(buf, (size_t)(7U + len), 0xFFFFU);
    uint16_t recv_crc = (uint16_t)(buf[7U + len] | ((uint16_t)buf[8U + len] << 8));
    if (calc_crc != recv_crc)
    {
        return 0;
    }
    return (size_t)len + RMT_OVERHEAD;
}

#ifdef __cplusplus
}
#endif

#endif /* RM_TUNER_PROTOCOL_H */
