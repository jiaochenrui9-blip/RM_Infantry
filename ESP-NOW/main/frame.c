#include "frame.h"

#include <string.h>

#define FRAME_SOF   0xA5U

/* 拆帧的状态：下一个字节应该是帧里的哪个字段，顺序就是帧的顺序（和 C 板 PcLink_RxByte 一样） */
typedef enum
{
    FRAME_WAIT_SOF = 0,     /* 找帧头 0xA5 */
    FRAME_LEN_L,            /* data_len 低字节 */
    FRAME_LEN_H,            /* data_len 高字节 */
    FRAME_SEQ,
    FRAME_CRC8,             /* 收到它就校验帧头 */
    FRAME_CMD_L,
    FRAME_CMD_H,
    FRAME_DATA,             /* 收 data_len 个字节 */
    FRAME_CRC16_L,
    FRAME_CRC16_H           /* 收到它就校验整帧 */
} Frame_State_e;

static Frame_State_e frame_state;
static uint8_t frame_buf[FRAME_MAX_LEN];    /* 收到的原始字节，CRC 要按原样算，转发也是原样 */
static uint16_t frame_pos;                  /* frame_buf 里已有的字节数 */
static uint16_t frame_len;                  /* 这一帧的 data_len */

static uint8_t frame_tx_seq;                /* Frame_Pack 打出去的帧的序号 */

/* 按位算，不用查表：帧最长 189 B，按位算也就一千多次移位 */
static uint8_t Frame_Crc8(const uint8_t *p, uint16_t n)
{
    uint8_t c = 0xFFU;

    while (n-- > 0U)
    {
        c ^= *p++;
        for (uint8_t b = 0U; b < 8U; b++)
        {
            c = ((c & 1U) != 0U) ? (uint8_t)((c >> 1) ^ 0x8CU) : (uint8_t)(c >> 1);
        }
    }
    return c;
}

static uint16_t Frame_Crc16(const uint8_t *p, uint16_t n)
{
    uint16_t c = 0xFFFFU;

    while (n-- > 0U)
    {
        c ^= *p++;
        for (uint8_t b = 0U; b < 8U; b++)
        {
            c = ((c & 1U) != 0U) ? (uint16_t)((c >> 1) ^ 0x8408U) : (uint16_t)(c >> 1);
        }
    }
    return c;
}

/* 帧头校验没过：开头那个 0xA5 是假的（噪声，或者数据里正好有个 0xA5）。
   真帧的 SOF 可能就在后面 4 个字节里，回到 WAIT_SOF，把这 4 个字节重新喂一遍。
   4 个字节最多走到“等 CRC8”，不会再触发校验、也拼不出一帧，所以递归只有一层、返回值不用看。 */
static void Frame_Resync(void)
{
    uint8_t rest[4];

    memcpy(rest, &frame_buf[1], sizeof(rest));
    frame_state = FRAME_WAIT_SOF;
    for (uint8_t i = 0U; i < sizeof(rest); i++)
    {
        (void)Frame_RxByte(rest[i]);
    }
}

uint16_t Frame_RxByte(uint8_t byte)
{
    /* 除了 WAIT_SOF 丢掉的字节，每个字节都按原样存一份 */
    if (frame_state == FRAME_WAIT_SOF)
    {
        if (byte != FRAME_SOF)
        {
            return 0U;
        }
        frame_pos = 0U;
    }
    frame_buf[frame_pos++] = byte;

    switch (frame_state)
    {
    case FRAME_WAIT_SOF:
        frame_state = FRAME_LEN_L;
        break;

    case FRAME_LEN_L:
        frame_len = byte;
        frame_state = FRAME_LEN_H;
        break;

    case FRAME_LEN_H:
        frame_len = (uint16_t)(frame_len | ((uint16_t)byte << 8));
        frame_state = FRAME_SEQ;
        break;

    case FRAME_SEQ:
        frame_state = FRAME_CRC8;
        break;

    case FRAME_CRC8:
        /* 长度也要查：超过上限 frame_buf 装不下 */
        if ((Frame_Crc8(frame_buf, 4U) != byte) || (frame_len > FRAME_MAX_DATA_LEN))
        {
            Frame_Resync();
            break;
        }
        frame_state = FRAME_CMD_L;
        break;

    case FRAME_CMD_L:
        frame_state = FRAME_CMD_H;
        break;

    case FRAME_CMD_H:
        frame_state = (frame_len > 0U) ? FRAME_DATA : FRAME_CRC16_L;
        break;

    case FRAME_DATA:
        /* data 从第 7 个字节开始，收满 data_len 个才往下走 */
        if (frame_pos == (uint16_t)(7U + frame_len))
        {
            frame_state = FRAME_CRC16_L;
        }
        break;

    case FRAME_CRC16_L:
        frame_state = FRAME_CRC16_H;
        break;

    case FRAME_CRC16_H:
    {
        /* 帧头过了 CRC8，长度可信；CRC16 错就是这一帧坏了，整帧丢掉 */
        uint16_t crc = (uint16_t)(frame_buf[7U + frame_len] | ((uint16_t)byte << 8));

        frame_state = FRAME_WAIT_SOF;
        if (Frame_Crc16(frame_buf, (uint16_t)(7U + frame_len)) == crc)
        {
            return frame_pos;
        }
        break;
    }

    default:
        frame_state = FRAME_WAIT_SOF;
        break;
    }
    return 0U;
}

const uint8_t *Frame_Get(void)
{
    return frame_buf;
}

uint16_t Frame_Pack(uint8_t *out, uint16_t cmd, const void *data, uint16_t len)
{
    uint16_t crc;

    if (len > FRAME_MAX_DATA_LEN)
    {
        return 0U;
    }
    out[0] = FRAME_SOF;
    out[1] = (uint8_t)len;
    out[2] = (uint8_t)(len >> 8);
    out[3] = frame_tx_seq++;
    out[4] = Frame_Crc8(out, 4U);
    out[5] = (uint8_t)cmd;
    out[6] = (uint8_t)(cmd >> 8);
    if (len > 0U)
    {
        memcpy(&out[7], data, len);
    }
    crc = Frame_Crc16(out, (uint16_t)(7U + len));
    out[7U + len] = (uint8_t)crc;
    out[8U + len] = (uint8_t)(crc >> 8);
    return (uint16_t)(len + FRAME_OVERHEAD);
}
