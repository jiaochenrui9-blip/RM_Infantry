#include "frame.h"

#include <string.h>

#define FRAME_SOF           0xA5U
#define FRAME_HEADER_LEN    5U      /* SOF、data_len、seq、CRC8 */

/* 拆帧用（和 C 板 PcLink_RxByte 一样）。字段在帧里的位置：[0] SOF，[1][2] data_len，[3] seq，[4] CRC8，
   [5][6] cmd，[7] 起是 data，最后 2 个字节是 CRC16。收到第几个字节就知道它是哪个字段，所以只记收了几个 */
static uint8_t frame_buf[FRAME_MAX_LEN];    /* 收到的原始字节，CRC 要按原样算，转发也是原样 */
static uint16_t frame_pos;                  /* frame_buf 里已有的字节数，0 = 在找帧头 */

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
   真帧的 SOF 可能就在后面 4 个字节里：从其中第一个 0xA5 起挪到开头接着收，没有就重新找帧头。
   挪过来的最多 4 个字节，帧头还没收齐，不用马上再校验 */
static void Frame_Resync(void)
{
    uint16_t i = 1U;

    while ((i < FRAME_HEADER_LEN) && (frame_buf[i] != FRAME_SOF))
    {
        i++;
    }
    frame_pos = (uint16_t)(FRAME_HEADER_LEN - i);
    memmove(frame_buf, &frame_buf[i], frame_pos);
}

uint16_t Frame_RxByte(uint8_t byte)
{
    uint16_t len;

    /* 找帧头：不是 0xA5 就丢。找到以后每个字节都按原样存 */
    if ((frame_pos == 0U) && (byte != FRAME_SOF))
    {
        return 0U;
    }
    frame_buf[frame_pos++] = byte;
    if (frame_pos < FRAME_HEADER_LEN)
    {
        return 0U;
    }

    len = (uint16_t)(frame_buf[1] | ((uint16_t)frame_buf[2] << 8));
    if (frame_pos == FRAME_HEADER_LEN)
    {
        /* 帧头收齐：校验 CRC8。长度也要查，超过上限 frame_buf 装不下 */
        if ((Frame_Crc8(frame_buf, 4U) != byte) || (len > FRAME_MAX_DATA_LEN))
        {
            Frame_Resync();
        }
    }
    else if (frame_pos == (uint16_t)(len + FRAME_OVERHEAD))
    {
        /* 整帧收齐。帧头过了 CRC8，长度可信；CRC16 错就是这一帧坏了，整帧丢掉。
           pos 清 0 不动 frame_buf，下一个 0xA5 来之前 Frame_Get() 拿到的还是这一帧 */
        uint16_t crc = (uint16_t)(frame_buf[7U + len] | ((uint16_t)byte << 8));

        frame_pos = 0U;
        if (Frame_Crc16(frame_buf, (uint16_t)(7U + len)) == crc)
        {
            return (uint16_t)(len + FRAME_OVERHEAD);
        }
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
