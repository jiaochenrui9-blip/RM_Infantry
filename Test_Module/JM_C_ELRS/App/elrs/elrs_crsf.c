#include "elrs_crsf.h"

#include "stm32f4xx_hal.h"
#include <string.h>

/* CRSF 帧结构常量 */
#define CRSF_ADDRESS_FLIGHT_CONTROLLER     0xC8U    /* 接收机发往飞控/主控的地址字节 */
#define CRSF_FRAMETYPE_RC_CHANNELS_PACKED  0x16U    /* 16 通道打包帧类型 */
#define CRSF_MAX_FRAME_SIZE                64U
#define CRSF_MIN_LENGTH                    2U
#define CRSF_MAX_LENGTH                    62U
#define CRSF_RC_PAYLOAD_SIZE               22U      /* 16 通道 × 11 bit = 176 bit = 22 字节 */
#define CRSF_CRC_POLY                      0xD5U    /* CRC8-DVB-S2 多项式 */

/* CRSF 字节流解析状态机 */
typedef enum
{
    CRSF_STATE_WAIT_ADDRESS = 0,
    CRSF_STATE_WAIT_LENGTH,
    CRSF_STATE_READ_FRAME
} CRSF_ParseState_e;

static volatile uint16_t elrs_channels[ELRS_CRSF_CHANNEL_COUNT];
static volatile uint32_t elrs_last_update_ms;
static volatile uint8_t elrs_has_received;
static volatile uint32_t crsf_valid_frame_count;
static volatile uint32_t crsf_crc_error_count;

static uint8_t crsf_frame[CRSF_MAX_FRAME_SIZE];
static uint8_t crsf_len;
static uint8_t crsf_pos;
static CRSF_ParseState_e crsf_state;

/* 计算 CRSF 帧的 CRC8 校验值（覆盖 Type 和 Payload） */
static uint8_t CRSF_CalcCrc(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0U;

    while (len-- != 0U)
    {
        crc ^= *data++;
        for (uint8_t i = 0U; i < 8U; i++)
        {
            if ((crc & 0x80U) != 0U)
            {
                crc = (uint8_t)((crc << 1U) ^ CRSF_CRC_POLY);
            }
            else
            {
                crc = (uint8_t)(crc << 1U);
            }
        }
    }

    return crc;
}

/* 从 22 字节紧凑载荷中按小端位序提取指定通道的 11-bit 数值 */
static uint16_t CRSF_GetBits11(const uint8_t *payload, uint8_t channel)
{
    uint16_t bit_index = (uint16_t)channel * 11U;
    uint8_t byte_index = (uint8_t)(bit_index >> 3U);
    uint8_t bit_offset = (uint8_t)(bit_index & 0x07U);
    uint32_t value = payload[byte_index];

    if ((byte_index + 1U) < CRSF_RC_PAYLOAD_SIZE)
    {
        value |= (uint32_t)payload[byte_index + 1U] << 8U;
    }
    if ((byte_index + 2U) < CRSF_RC_PAYLOAD_SIZE)
    {
        value |= (uint32_t)payload[byte_index + 2U] << 16U;
    }

    return (uint16_t)((value >> bit_offset) & 0x07FFU);
}

/* 解包 16 个通道并关中断原子写入缓存与时间戳 */
static void CRSF_ParseChannels(const uint8_t *payload)
{
    uint16_t parsed[ELRS_CRSF_CHANNEL_COUNT];
    uint32_t primask;

    for (uint8_t i = 0U; i < ELRS_CRSF_CHANNEL_COUNT; i++)
    {
        parsed[i] = CRSF_GetBits11(payload, i);
    }

    primask = __get_PRIMASK();
    __disable_irq();
    for (uint8_t i = 0U; i < ELRS_CRSF_CHANNEL_COUNT; i++)
    {
        elrs_channels[i] = parsed[i];
    }
    elrs_last_update_ms = HAL_GetTick();
    elrs_has_received = 1U;
    if (primask == 0U)
    {
        __enable_irq();
    }
}

/* 校验完整一帧并分发到通道解包 */
static void CRSF_ProcessFrame(void)
{
    uint8_t type;
    uint8_t payload_len;
    uint8_t crc;
    uint8_t calc_crc;

    if (crsf_len < CRSF_MIN_LENGTH)
    {
        return;
    }

    type = crsf_frame[2];
    payload_len = (uint8_t)(crsf_len - 2U);
    crc = crsf_frame[crsf_len + 1U];
    calc_crc = CRSF_CalcCrc(&crsf_frame[2], (uint8_t)(crsf_len - 1U));
    if (crc != calc_crc)
    {
        crsf_crc_error_count++;
        return;
    }

    if ((type == CRSF_FRAMETYPE_RC_CHANNELS_PACKED) &&
        (payload_len == CRSF_RC_PAYLOAD_SIZE))
    {
        CRSF_ParseChannels(&crsf_frame[3]);
        crsf_valid_frame_count++;
    }
}

/* 初始化解析器并将所有通道重置为中位 */
void ELRS_CRSF_Init(void)
{
    crsf_state = CRSF_STATE_WAIT_ADDRESS;
    crsf_len = 0U;
    crsf_pos = 0U;
    memset(crsf_frame, 0, sizeof(crsf_frame));

    for (uint8_t i = 0U; i < ELRS_CRSF_CHANNEL_COUNT; i++)
    {
        elrs_channels[i] = ELRS_CRSF_VALUE_MID;
    }
    elrs_last_update_ms = 0U;
    elrs_has_received = 0U;
    crsf_valid_frame_count = 0U;
    crsf_crc_error_count = 0U;
}

/* 单字节接收状态机 */
void ELRS_CRSF_UART_RxCallback(uint8_t byte)
{
    switch (crsf_state)
    {
        case CRSF_STATE_WAIT_ADDRESS:
        {
            if (byte == CRSF_ADDRESS_FLIGHT_CONTROLLER)
            {
                crsf_frame[0] = byte;
                crsf_state = CRSF_STATE_WAIT_LENGTH;
            }
            break;
        }

        case CRSF_STATE_WAIT_LENGTH:
        {
            if ((byte >= CRSF_MIN_LENGTH) && (byte <= CRSF_MAX_LENGTH))
            {
                crsf_len = byte;
                crsf_pos = 0U;
                crsf_frame[1] = byte;
                crsf_state = CRSF_STATE_READ_FRAME;
            }
            else
            {
                crsf_state = CRSF_STATE_WAIT_ADDRESS;
            }
            break;
        }

        case CRSF_STATE_READ_FRAME:
        {
            crsf_frame[2U + crsf_pos] = byte;
            crsf_pos++;
            if (crsf_pos >= crsf_len)
            {
                CRSF_ProcessFrame();
                crsf_state = CRSF_STATE_WAIT_ADDRESS;
            }
            break;
        }

        default:
        {
            crsf_state = CRSF_STATE_WAIT_ADDRESS;
            break;
        }
    }
}

/* 判断遥控是否在超时时间内收到过有效通道帧 */
uint8_t ELRS_CRSF_IsOnline(uint32_t now_tick)
{
    uint32_t last;
    uint8_t received;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    last = elrs_last_update_ms;
    received = elrs_has_received;
    if (primask == 0U)
    {
        __enable_irq();
    }

    if (received == 0U)
    {
        return 0U;
    }

    return ((uint32_t)(now_tick - last) <= ELRS_CRSF_ONLINE_TIMEOUT_MS) ? 1U : 0U;
}

/* 读取单个通道原始值（1-based） */
uint16_t ELRS_CRSF_GetChannel(uint8_t ch)
{
    uint16_t value;
    uint32_t primask;

    if ((ch < 1U) || (ch > ELRS_CRSF_CHANNEL_COUNT))
    {
        return 0U;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    value = elrs_channels[ch - 1U];
    if (primask == 0U)
    {
        __enable_irq();
    }

    return value;
}

/* 读取全部 16 通道原始值快照 */
void ELRS_CRSF_GetChannels(uint16_t ch[ELRS_CRSF_CHANNEL_COUNT])
{
    uint32_t primask;

    if (ch == NULL)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    for (uint8_t i = 0U; i < ELRS_CRSF_CHANNEL_COUNT; i++)
    {
        ch[i] = elrs_channels[i];
    }
    if (primask == 0U)
    {
        __enable_irq();
    }
}

/* 返回最近一次有效通道帧的系统 tick */
uint32_t ELRS_CRSF_GetLastUpdateTime(void)
{
    return elrs_last_update_ms;
}

/* 返回累计有效 RC 帧数 */
uint32_t ELRS_CRSF_GetValidFrameCount(void)
{
    return crsf_valid_frame_count;
}

/* 返回累计 CRC 校验失败帧数 */
uint32_t ELRS_CRSF_GetCrcErrorCount(void)
{
    return crsf_crc_error_count;
}

/* 将 CRSF 原始通道值映射到标准 1000~2000 us 脉宽 */
uint16_t ELRS_CRSF_RawToUs(uint16_t raw)
{
    if (raw <= ELRS_CRSF_VALUE_MIN)
    {
        return 1000U;
    }
    if (raw >= ELRS_CRSF_VALUE_MAX)
    {
        return 2000U;
    }

    return (uint16_t)(1000U + (((uint32_t)(raw - ELRS_CRSF_VALUE_MIN) * 1000U) /
                               (ELRS_CRSF_VALUE_MAX - ELRS_CRSF_VALUE_MIN)));
}

/* 将 CRSF 原始通道值以中位 992 为零点分段归一化到 [-1.0, 1.0] */
float ELRS_CRSF_RawToNormalized(uint16_t raw)
{
    if (raw <= ELRS_CRSF_VALUE_MIN)
    {
        return -1.0f;
    }
    if (raw >= ELRS_CRSF_VALUE_MAX)
    {
        return 1.0f;
    }

    if (raw < ELRS_CRSF_VALUE_MID)
    {
        return -(float)(ELRS_CRSF_VALUE_MID - raw) /
               (float)(ELRS_CRSF_VALUE_MID - ELRS_CRSF_VALUE_MIN);
    }

    return (float)(raw - ELRS_CRSF_VALUE_MID) /
           (float)(ELRS_CRSF_VALUE_MAX - ELRS_CRSF_VALUE_MID);
}
