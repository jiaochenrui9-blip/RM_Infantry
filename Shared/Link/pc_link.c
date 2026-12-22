#include "pc_link.h"

#include <string.h>

#include "main.h"   /* HAL_GetTick */

_Static_assert(sizeof(PcLink_RobotCmd_t) == 16U, "控制帧 16 B");
_Static_assert(sizeof(PcLink_CarStatus_t) == 20U, "状态 20 B");
_Static_assert(sizeof(PcLink_Heartbeat_t) == 6U, "心跳 6 B");
_Static_assert(sizeof(PcLink_Ack_t) == 4U, "应答 4 B");
_Static_assert(sizeof(PcLink_ParamSet_t) == 6U, "写参数 6 B");
_Static_assert(sizeof(PcLink_ParamValue_t) == 7U, "参数值 7 B");
_Static_assert(sizeof(PcLink_StepTest_t) == 14U, "激励 14 B");
_Static_assert(sizeof(PcLink_SysCtrl_t) == 2U, "系统控制 2 B");
_Static_assert(sizeof(PcLink_WaveBatch_t) == 168U, "波形 168 B，中间没有填充");

#define PC_LINK_SOF         0xA5U
#define PC_LINK_HEADER_LEN  5U      /* SOF、data_len、seq、CRC8 */
#define PC_LINK_MAX_FRAME   (PC_LINK_MAX_DATA_LEN + PC_LINK_OVERHEAD)
/* 调参帧最多排几个：主循环 1 ms 取一次，921600 bps 一毫秒最多来 8 个最短的（data 2 B，整帧 11 B） */
#define PC_LINK_TUNER_QUEUE 8U

/* 拆帧用。字段在帧里的位置：[0] SOF，[1][2] data_len，[3] seq，[4] CRC8，[5][6] cmd，
   [7] 起是 data，最后 2 个字节是 CRC16。收到第几个字节就知道它是哪个字段，所以只记收了几个 */
static uint8_t pc_link_frame[PC_LINK_MAX_FRAME];    /* 收到的原始字节，CRC 要按原样算 */
static uint16_t pc_link_pos;                        /* pc_link_frame 里已有的字节数，0 = 在找帧头 */

/* 拆出来的结果 */
static PcLink_RobotCmd_t pc_link_robot_cmd;         /* 最新一帧控制帧 */
static uint32_t pc_link_robot_tick;                 /* 收到它时的 HAL tick，0 = 还没收到过 */
static uint8_t pc_link_estop;                       /* 急停锁存，只有急停帧的“解除”能清 */
static uint8_t pc_link_heartbeat_pending;           /* 有心跳要回 */
static uint32_t pc_link_heartbeat_timestamp;
static uint8_t pc_link_ack_pending;                 /* 有急停帧要应答 */
static uint8_t pc_link_ack_seq;
static uint32_t pc_link_pc_tick;                    /* 收到上位机心跳或调参帧时的 HAL tick，0 = 还没收到过 */

/* 等 App/tuner 来取的调参帧，环形。急停、控制帧只要最新的一个，调参帧每个都要处理，所以排队 */
static PcLink_TunerFrame_t pc_link_tuner_queue[PC_LINK_TUNER_QUEUE];
static uint8_t pc_link_tuner_head;                  /* 最早的一个在哪 */
static uint8_t pc_link_tuner_count;

static uint8_t pc_link_tx_seq;                      /* 发出去的帧的序号，每帧加 1 */

/* 按位算，不用查表：帧最长 189 B，按位算也就一千多次移位，省下两张表（256 B + 512 B） */
static uint8_t PcLink_Crc8(const uint8_t *p, uint16_t n)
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

static uint16_t PcLink_Crc16(const uint8_t *p, uint16_t n)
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

/* 调参帧排进队列。满了（没有 App/tuner 来取的工程一直是满的）就丢，上位机等不到回应会重发 */
static void PcLink_QueueTunerFrame(uint16_t cmd, uint8_t seq, const uint8_t *data, uint16_t len)
{
    PcLink_TunerFrame_t *frame =
        &pc_link_tuner_queue[(pc_link_tuner_head + pc_link_tuner_count) % PC_LINK_TUNER_QUEUE];

    if ((pc_link_tuner_count >= PC_LINK_TUNER_QUEUE) || (len > sizeof(frame->data)))
    {
        return;
    }
    frame->cmd = cmd;
    frame->seq = seq;
    frame->len = (uint8_t)len;
    memcpy(frame->data, data, len);
    pc_link_tuner_count++;
}

/* 收齐一帧、校验都过了：按命令码存结果。len 是 data 段的长度 */
static void PcLink_ProcessFrame(uint16_t len)
{
    uint8_t seq = pc_link_frame[3];
    uint16_t cmd = (uint16_t)(pc_link_frame[5] | ((uint16_t)pc_link_frame[6] << 8));
    const uint8_t *data = &pc_link_frame[7];

    switch (cmd)
    {
    case PC_LINK_CMD_ROBOT:
        if (len >= sizeof(PcLink_RobotCmd_t))
        {
            memcpy(&pc_link_robot_cmd, data, sizeof(PcLink_RobotCmd_t));
            pc_link_robot_tick = HAL_GetTick();
            if ((pc_link_robot_cmd.flags & PC_LINK_FLAG_ESTOP) != 0U)
            {
                pc_link_estop = 1U;
            }
        }
        break;

    case PC_LINK_CMD_ESTOP:
        if (len >= 1U)
        {
            pc_link_estop = (data[0] != 0U) ? 1U : 0U;
            pc_link_ack_pending = 1U;
            pc_link_ack_seq = seq;
        }
        break;

    case PC_LINK_CMD_HEARTBEAT:
        /* data[0..3] timestamp，data[4] src。只回上位机的，别和别的节点互相回 */
        if ((len >= sizeof(PcLink_Heartbeat_t)) && (data[4] == PC_LINK_SRC_PC))
        {
            memcpy(&pc_link_heartbeat_timestamp, data, sizeof(uint32_t));
            pc_link_heartbeat_pending = 1U;
            pc_link_pc_tick = HAL_GetTick();
        }
        break;

    case PC_LINK_CMD_PARAM_SET:
    case PC_LINK_CMD_PARAM_GET:
    case PC_LINK_CMD_STEP_TEST:
    case PC_LINK_CMD_SYS_CTRL:
        PcLink_QueueTunerFrame(cmd, seq, data, len);
        pc_link_pc_tick = HAL_GetTick();
        break;

    default:
        break;
    }
}

/* 帧头校验没过：开头那个 0xA5 是假的（噪声，或者数据里正好有个 0xA5）。
   真帧的 SOF 可能就在后面 4 个字节里：从其中第一个 0xA5 起挪到开头接着收，没有就重新找帧头。
   挪过来的最多 4 个字节，帧头还没收齐，不用马上再校验 */
static void PcLink_Resync(void)
{
    uint16_t i = 1U;

    while ((i < PC_LINK_HEADER_LEN) && (pc_link_frame[i] != PC_LINK_SOF))
    {
        i++;
    }
    pc_link_pos = (uint16_t)(PC_LINK_HEADER_LEN - i);
    memmove(pc_link_frame, &pc_link_frame[i], pc_link_pos);
}

void PcLink_RxByte(uint8_t byte)
{
    uint16_t len;

    /* 找帧头：不是 0xA5 就丢。找到以后每个字节都按原样存，两个 CRC 要对原始字节算 */
    if ((pc_link_pos == 0U) && (byte != PC_LINK_SOF))
    {
        return;
    }
    pc_link_frame[pc_link_pos++] = byte;
    if (pc_link_pos < PC_LINK_HEADER_LEN)
    {
        return;
    }

    len = (uint16_t)(pc_link_frame[1] | ((uint16_t)pc_link_frame[2] << 8));
    if (pc_link_pos == PC_LINK_HEADER_LEN)
    {
        /* 帧头收齐：校验 CRC8。长度也要查，超过上限 pc_link_frame 装不下 */
        if ((PcLink_Crc8(pc_link_frame, 4U) != byte) || (len > PC_LINK_MAX_DATA_LEN))
        {
            PcLink_Resync();
        }
    }
    else if (pc_link_pos == (uint16_t)(len + PC_LINK_OVERHEAD))
    {
        /* 整帧收齐。帧头过了 CRC8，长度可信；CRC16 错就是这一帧坏了，整帧丢掉 */
        uint16_t crc = (uint16_t)(pc_link_frame[7U + len] | ((uint16_t)byte << 8));

        if (PcLink_Crc16(pc_link_frame, (uint16_t)(7U + len)) == crc)
        {
            PcLink_ProcessFrame(len);
        }
        pc_link_pos = 0U;
    }
}

uint8_t PcLink_GetRobotCmd(PcLink_RobotCmd_t *cmd)
{
    *cmd = pc_link_robot_cmd;

    if ((pc_link_robot_tick == 0U) || (pc_link_estop != 0U))
    {
        return 0U;
    }
    return ((HAL_GetTick() - pc_link_robot_tick) <= PC_LINK_TIMEOUT_MS) ? 1U : 0U;
}

uint8_t PcLink_IsEstop(void)
{
    return pc_link_estop;
}

uint8_t PcLink_TakeHeartbeat(uint32_t *timestamp_ms)
{
    if (pc_link_heartbeat_pending == 0U)
    {
        return 0U;
    }
    pc_link_heartbeat_pending = 0U;
    *timestamp_ms = pc_link_heartbeat_timestamp;
    return 1U;
}

uint8_t PcLink_TakeEstopAck(uint8_t *seq)
{
    if (pc_link_ack_pending == 0U)
    {
        return 0U;
    }
    pc_link_ack_pending = 0U;
    *seq = pc_link_ack_seq;
    return 1U;
}

uint8_t PcLink_TakeTunerFrame(PcLink_TunerFrame_t *frame)
{
    if (pc_link_tuner_count == 0U)
    {
        return 0U;
    }
    *frame = pc_link_tuner_queue[pc_link_tuner_head];
    pc_link_tuner_head = (uint8_t)((pc_link_tuner_head + 1U) % PC_LINK_TUNER_QUEUE);
    pc_link_tuner_count--;
    return 1U;
}

uint8_t PcLink_IsPcAlive(uint32_t timeout_ms)
{
    return ((pc_link_pc_tick != 0U) && ((HAL_GetTick() - pc_link_pc_tick) <= timeout_ms)) ? 1U : 0U;
}

uint16_t PcLink_Pack(uint8_t *out, uint16_t out_size, uint16_t cmd, const void *data, uint16_t len)
{
    uint16_t total = (uint16_t)(len + PC_LINK_OVERHEAD);
    uint16_t crc;

    if ((len > PC_LINK_MAX_DATA_LEN) || (out_size < total))
    {
        return 0U;
    }
    out[0] = PC_LINK_SOF;
    out[1] = (uint8_t)len;
    out[2] = (uint8_t)(len >> 8);
    out[3] = pc_link_tx_seq++;
    out[4] = PcLink_Crc8(out, 4U);
    out[5] = (uint8_t)cmd;
    out[6] = (uint8_t)(cmd >> 8);
    if (len > 0U)
    {
        memcpy(&out[7], data, len);
    }
    crc = PcLink_Crc16(out, (uint16_t)(7U + len));
    out[7U + len] = (uint8_t)crc;
    out[8U + len] = (uint8_t)(crc >> 8);
    return total;
}
