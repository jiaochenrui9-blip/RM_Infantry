/*
 * 拿 C 板的 Shared/Link/pc_link.c 和 protocol.test.js 比对 (主机 gcc 编, main.h 用 tests/stubs 里的假的):
 *   不带参数:        用 PcLink_Pack 按和 JS 一样的样例、一样的顺序打包 (seq 从 0 起), 每帧打一行十六进制
 *   parse <十六进制>: 把 JS 打的字节流逐字节喂 PcLink_RxByte, 打印 C 板解出来的控制帧、急停、心跳、急停应答
 * 字节流走命令行参数, 不走 stdin: Windows 上 stdin 是文本模式, 会改掉 0x0D 0x0A、遇到 0x1A 就当结束
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pc_link.h"

/* 不变: 控制帧收到时和取的时候是同一个 tick, 不会算成超时 */
uint32_t HAL_GetTick(void)
{
    return 1000U;
}

static void hex(const uint8_t *b, uint16_t n)
{
    for (uint16_t i = 0U; i < n; i++)
    {
        printf(i ? " %02X" : "%02X", b[i]);
    }
    printf("\n");
}

static void parse(const char *s)
{
    PcLink_Parser_t parser = {0};
    PcLink_RobotCmd_t rc;
    uint32_t ts = 0U;
    uint8_t seq = 0U;
    uint8_t online;
    uint8_t hb;
    uint8_t ack;
    char *end;

    for (;;)
    {
        unsigned long b = strtoul(s, &end, 16);
        if (end == s)
        {
            break;
        }
        PcLink_RxByte(&parser, (uint8_t)b);
        s = end;
    }

    online = PcLink_GetRobotCmd(&rc);
    hb = PcLink_TakeHeartbeat(&ts);
    ack = PcLink_TakeEstopAck(&seq);
    printf("robot mode=%u flags=%u vx=%d vy=%d wz=%d yaw=%d pitch=%d level=%u shoot=%u online=%u\n",
           rc.mode, rc.flags, rc.vx, rc.vy, rc.wz, rc.yaw, rc.pitch, rc.speed_level, rc.shoot, online);
    printf("estop=%u ack=%u seq=%u heartbeat=%u ts=%lu\n", PcLink_IsEstop(), ack, seq, hb, (unsigned long)ts);
}

int main(int argc, char **argv)
{
    uint8_t buf[PC_LINK_MAX_DATA_LEN + PC_LINK_OVERHEAD];
    uint16_t n;

    if ((argc > 2) && (strcmp(argv[1], "parse") == 0))
    {
        parse(argv[2]);
        return 0;
    }

    PcLink_Heartbeat_t hb = {0x12345678U, 0U, 0U};
    n = PcLink_Pack(buf, sizeof(buf), PC_LINK_CMD_HEARTBEAT, &hb, sizeof(hb));
    hex(buf, n);

    const uint8_t estop[2] = {1U, 2U};
    n = PcLink_Pack(buf, sizeof(buf), PC_LINK_CMD_ESTOP, estop, sizeof(estop));
    hex(buf, n);

    PcLink_RobotCmd_t rc = {1U, 0x03U, 1500, -800, 3000, -17999, 1250, 60U, 2U, 0U};
    n = PcLink_Pack(buf, sizeof(buf), PC_LINK_CMD_ROBOT, &rc, sizeof(rc));
    hex(buf, n);

    PcLink_CarStatus_t cs = {2U, 0x11U, 24350U, -32768, 32767, 8000, 9000, -4500, 300, 8U, -5, 23U};
    n = PcLink_Pack(buf, sizeof(buf), PC_LINK_CMD_CAR_STATUS, &cs, sizeof(cs));
    hex(buf, n);

    PcLink_Ack_t ak = {PC_LINK_CMD_ESTOP, 7U, PC_LINK_RESULT_OK};
    n = PcLink_Pack(buf, sizeof(buf), PC_LINK_CMD_ACK, &ak, sizeof(ak));
    hex(buf, n);
    return 0;
}
