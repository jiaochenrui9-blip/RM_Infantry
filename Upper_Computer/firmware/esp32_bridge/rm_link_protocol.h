/*
 * rm_link_protocol.h —— RM-Link 遥控协议 (C 实现, header-only)
 *
 * 适用: ESP32 (Arduino / ESP-IDF)、STM32、PC 端测试。与 js/protocol.js 字节级一致。
 * 详细说明见 docs/PROTOCOL.md
 *
 * 帧格式 (小端):
 *   SOF(1)=0xA5 | data_len(2) | seq(1) | CRC8(1) | cmd_id(2) | data(n) | CRC16(2)
 *   CRC8 : CRC-8/MAXIM  (反射多项式 0x8C, init 0xFF) 覆盖帧头前 4 字节
 *   CRC16: CRC-16/MCRF4XX (反射多项式 0x8408, init 0xFFFF) 覆盖 CRC16 之前全部字节
 *   (与 RoboMaster 裁判系统串口协议的 CRC 算法相同)
 *
 * 注意: firmware/esp32_bridge 与 firmware/esp32_car 下各有一份本文件的拷贝
 *       (Arduino IDE 不方便跨目录 include), 修改时请同步三份。
 */
#ifndef RM_LINK_PROTOCOL_H
#define RM_LINK_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RML_SOF          0xA5
#define RML_HEADER_LEN   5
#define RML_OVERHEAD     9
#define RML_MAX_DATA_LEN 64
#define RML_MAX_FRAME    (RML_MAX_DATA_LEN + RML_OVERHEAD)

/* ---------------- 命令码 ---------------- */
enum {
  RML_CMD_HEARTBEAT   = 0x0001, /* PC<->Car  心跳, 车端回显 timestamp 测 RTT */
  RML_CMD_ESTOP       = 0x0002, /* PC->Car   急停 / 解除                     */
  RML_CMD_RC_INPUT    = 0x0101, /* PC->Car   原始键鼠 (RM 键位位图)          */
  RML_CMD_CHASSIS_CMD = 0x0102, /* PC->Car   运动指令 (主控制帧, 50Hz)       */
  RML_CMD_CAR_STATUS  = 0x0201, /* Car->PC   状态反馈 (20Hz)                 */
  RML_CMD_LINK_STATUS = 0x0202, /* Bridge->PC 链路状态 (5Hz)                 */
  RML_CMD_PARAM_SET   = 0x0301, /* PC->Car   参数设置                        */
  RML_CMD_ACK         = 0x0302, /* Car->PC   应答                            */
};

/* ---------------- 模式 ---------------- */
enum {
  RML_MODE_RELAX       = 0, /* 无力       */
  RML_MODE_FOLLOW      = 1, /* 底盘跟随云台 */
  RML_MODE_SPIN        = 2, /* 小陀螺     */
  RML_MODE_INDEPENDENT = 3, /* 底盘独立   */
  RML_MODE_PRECISE     = 4, /* 精准低速   */
  RML_MODE_AUTO        = 5, /* 自主 (保留) */
};

/* ---------------- 标志位 (CHASSIS_CMD.flags / CAR_STATUS.flags) ---------------- */
#define RML_FLAG_ENABLE   (1u << 0)
#define RML_FLAG_FRICTION (1u << 1)
#define RML_FLAG_FIRE     (1u << 2)
#define RML_FLAG_AIM      (1u << 3)
#define RML_FLAG_ESTOP    (1u << 4)

/* ---------------- 键位位图 (与 RM 遥控/图传链路一致) ---------------- */
#define RML_KEY_W     (1u << 0)
#define RML_KEY_S     (1u << 1)
#define RML_KEY_A     (1u << 2)
#define RML_KEY_D     (1u << 3)
#define RML_KEY_SHIFT (1u << 4)
#define RML_KEY_CTRL  (1u << 5)
#define RML_KEY_Q     (1u << 6)
#define RML_KEY_E     (1u << 7)
#define RML_KEY_R     (1u << 8)
#define RML_KEY_F     (1u << 9)
#define RML_KEY_G     (1u << 10)
#define RML_KEY_Z     (1u << 11)
#define RML_KEY_X     (1u << 12)
#define RML_KEY_C     (1u << 13)
#define RML_KEY_V     (1u << 14)
#define RML_KEY_B     (1u << 15)

/* ---------------- 参数 ID ---------------- */
enum {
  RML_PARAM_MAX_SPEED   = 1, /* mm/s    */
  RML_PARAM_MAX_WZ      = 2, /* mrad/s  */
  RML_PARAM_SPIN_WZ     = 3, /* mrad/s  */
  RML_PARAM_ACCEL       = 4, /* mm/s^2  */
  RML_PARAM_FAILSAFE_MS = 5, /* ms      */
};

/* ---------------- 负载结构 (packed, 小端) ---------------- */
#pragma pack(push, 1)
typedef struct {
  uint32_t timestamp; /* 发送方 ms 时间戳, 车端原样回显            */
  uint8_t  src;       /* 0=PC 1=Bridge 2=Car                       */
  uint8_t  state;     /* 发送方状态 (车端: 0 正常 1 失控保护 2 急停) */
} rml_heartbeat_t;

typedef struct {
  uint8_t active;     /* 1=急停 0=解除 */
  uint8_t reason;     /* 0=手动 1=失焦 2=链路丢失 3=其他 */
} rml_estop_t;

typedef struct {
  int16_t  mouse_x;   /* 本周期鼠标位移 (像素 × 灵敏度) */
  int16_t  mouse_y;
  int16_t  mouse_z;   /* 滚轮 */
  uint8_t  press_l;
  uint8_t  press_r;
  uint16_t keys;      /* RML_KEY_* 位图 */
  uint16_t reserved;
} rml_rc_input_t;

typedef struct {
  uint8_t  mode;        /* RML_MODE_*                                */
  uint8_t  flags;       /* RML_FLAG_*                                */
  int16_t  vx;          /* mm/s,   前进为正 (云台坐标系)             */
  int16_t  vy;          /* mm/s,   左移为正                          */
  int16_t  wz;          /* mrad/s, 逆时针为正 (独立模式下有效)       */
  int16_t  yaw;         /* 0.01°,  云台 yaw 目标 (世界系绝对角度)    */
  int16_t  pitch;       /* 0.01°,  云台 pitch 目标                   */
  uint8_t  speed_level; /* 0-100 %, 速度档位                         */
  uint8_t  shoot;       /* 0=不发射 1=单发 2=连发                    */
  uint16_t reserved;
} rml_chassis_cmd_t;

typedef struct {
  uint8_t  mode;
  uint8_t  flags;
  uint16_t battery_mv;
  int16_t  vx;          /* 实测 mm/s   (云台坐标系) */
  int16_t  vy;
  int16_t  wz;          /* 实测 mrad/s */
  int16_t  heading;     /* 0.01°, 底盘航向 (世界系)  */
  int16_t  gimbal_yaw;  /* 0.01°, 云台 yaw (世界系)  */
  int16_t  gimbal_pitch;/* 0.01° */
  uint16_t err_code;    /* bit0 电机离线 bit1 欠压 bit2 过温 bit3 失控保护 */
  int8_t   temp;        /* ℃ */
  uint8_t  cpu_load;    /* % */
} rml_car_status_t;

typedef struct {
  int8_t   rssi;          /* dBm */
  uint8_t  channel;       /* WiFi 信道 */
  uint8_t  peer_online;   /* 1=最近 500ms 内收到车端数据 */
  uint8_t  reserved;
  uint16_t tx_ok;         /* 累计 (回绕) */
  uint16_t tx_fail;
  uint16_t rx_count;
  uint16_t loss_permille; /* 最近 1s 发送失败率 ‰ */
} rml_link_status_t;

typedef struct {
  uint16_t param_id;
  int32_t  value;
} rml_param_set_t;

typedef struct {
  uint16_t cmd_id;  /* 被应答的命令 */
  uint8_t  seq;     /* 被应答帧的 seq */
  uint8_t  result;  /* 0=OK 1=未知参数 2=越界 */
} rml_ack_t;
#pragma pack(pop)

/* 编译期检查结构大小 (与 JS SCHEMA 一致) */
typedef char rml_chk_hb[(sizeof(rml_heartbeat_t) == 6) ? 1 : -1];
typedef char rml_chk_es[(sizeof(rml_estop_t) == 2) ? 1 : -1];
typedef char rml_chk_rc[(sizeof(rml_rc_input_t) == 12) ? 1 : -1];
typedef char rml_chk_cc[(sizeof(rml_chassis_cmd_t) == 16) ? 1 : -1];
typedef char rml_chk_cs[(sizeof(rml_car_status_t) == 20) ? 1 : -1];
typedef char rml_chk_ls[(sizeof(rml_link_status_t) == 12) ? 1 : -1];
typedef char rml_chk_ps[(sizeof(rml_param_set_t) == 6) ? 1 : -1];
typedef char rml_chk_ak[(sizeof(rml_ack_t) == 4) ? 1 : -1];

/* ---------------- CRC ---------------- */
static inline uint8_t rml_crc8(const uint8_t *p, size_t n, uint8_t c) {
  while (n--) {
    c ^= *p++;
    for (int b = 0; b < 8; b++) c = (c & 1) ? (uint8_t)((c >> 1) ^ 0x8C) : (uint8_t)(c >> 1);
  }
  return c;
}

static inline uint16_t rml_crc16(const uint8_t *p, size_t n, uint16_t c) {
  while (n--) {
    c ^= *p++;
    for (int b = 0; b < 8; b++) c = (c & 1) ? (uint16_t)((c >> 1) ^ 0x8408) : (uint16_t)(c >> 1);
  }
  return c;
}

/* ---------------- 打包 ----------------
 * 返回帧长度, out 至少 len+9 字节; 失败返回 0 */
static inline size_t rml_pack(uint8_t *out, uint16_t cmd, const void *data, uint16_t len, uint8_t seq) {
  if (len > RML_MAX_DATA_LEN) return 0;
  out[0] = RML_SOF;
  out[1] = (uint8_t)(len & 0xFF);
  out[2] = (uint8_t)(len >> 8);
  out[3] = seq;
  out[4] = rml_crc8(out, 4, 0xFF);
  out[5] = (uint8_t)(cmd & 0xFF);
  out[6] = (uint8_t)(cmd >> 8);
  if (len) memcpy(out + 7, data, len);
  uint16_t c = rml_crc16(out, 7 + len, 0xFFFF);
  out[7 + len] = (uint8_t)(c & 0xFF);
  out[8 + len] = (uint8_t)(c >> 8);
  return (size_t)len + RML_OVERHEAD;
}

/* ---------------- 流式解析器 ----------------
 * 用法:
 *   rml_parser_t p; rml_parser_init(&p);
 *   for each byte b: if (rml_parser_feed(&p, b)) { 使用 p.cmd / p.data / p.len / p.seq / p.frame / p.frame_len }
 */
typedef struct {
  uint8_t  frame[RML_MAX_FRAME];
  uint16_t idx;
  uint16_t need;
  /* 解析完成后有效 */
  uint16_t cmd;
  uint16_t len;
  uint8_t  seq;
  const uint8_t *data;
  uint16_t frame_len;
  /* 统计 */
  uint32_t ok, crc8_err, crc16_err, len_err;
} rml_parser_t;

static inline void rml_parser_init(rml_parser_t *p) { memset(p, 0, sizeof(*p)); }

/* 返回 1 表示刚收到一帧完整且校验通过的数据 */
static inline int rml_parser_feed(rml_parser_t *p, uint8_t b) {
  if (p->idx == 0) {
    if (b != RML_SOF) return 0;
    p->frame[p->idx++] = b;
    return 0;
  }
  p->frame[p->idx++] = b;
  if (p->idx == RML_HEADER_LEN) {
    uint16_t len = (uint16_t)(p->frame[1] | (p->frame[2] << 8));
    if (rml_crc8(p->frame, 4, 0xFF) != p->frame[4]) { p->crc8_err++; p->idx = 0; return 0; }
    if (len > RML_MAX_DATA_LEN) { p->len_err++; p->idx = 0; return 0; }
    p->need = (uint16_t)(len + RML_OVERHEAD);
    return 0;
  }
  if (p->idx > RML_HEADER_LEN && p->idx == p->need) {
    uint16_t len = (uint16_t)(p->need - RML_OVERHEAD);
    uint16_t c = rml_crc16(p->frame, 7 + len, 0xFFFF);
    uint16_t rc = (uint16_t)(p->frame[7 + len] | (p->frame[8 + len] << 8));
    p->idx = 0;
    if (c != rc) { p->crc16_err++; return 0; }
    p->cmd = (uint16_t)(p->frame[5] | (p->frame[6] << 8));
    p->len = len;
    p->seq = p->frame[3];
    p->data = p->frame + 7;
    p->frame_len = p->need;
    p->ok++;
    return 1;
  }
  return 0;
}

/* 一次性校验一个完整缓冲 (例如一个 ESP-NOW 包), 成功返回帧长度 */
static inline size_t rml_check_frame(const uint8_t *buf, size_t n) {
  if (n < RML_OVERHEAD || buf[0] != RML_SOF) return 0;
  if (rml_crc8(buf, 4, 0xFF) != buf[4]) return 0;
  uint16_t len = (uint16_t)(buf[1] | (buf[2] << 8));
  if (len > RML_MAX_DATA_LEN || n < (size_t)len + RML_OVERHEAD) return 0;
  uint16_t c = rml_crc16(buf, 7 + len, 0xFFFF);
  if ((uint16_t)(buf[7 + len] | (buf[8 + len] << 8)) != c) return 0;
  return (size_t)len + RML_OVERHEAD;
}

#ifdef __cplusplus
}
#endif
#endif /* RM_LINK_PROTOCOL_H */
