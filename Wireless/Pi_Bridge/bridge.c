#include "bridge.h"

#include <errno.h>
#include <netinet/in.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>
#include "pc_link.h"
#include "frame.h"

/* 每秒一行的计数，bridge_print_stats 打完清零 */
static uint32_t rx_bytes;       /* 这一秒从串口读到的字节数 */
static uint32_t tx_bytes;       /* 这一秒写进串口的字节数 */
static uint32_t frame_bytes;    /* 这一秒拆出来的帧（两个 CRC 都对）的字节数之和 */
static uint32_t status_frames;  /* 这一秒拆出来的 CAR_STATUS 帧数 */
static uint32_t udp_rx_pkts;    /* 这一秒 recvfrom 收到的 UDP 包数 */
static uint32_t udp_tx_pkts;    /* 这一秒 sendto 发出去的 UDP 包数（只算成功的） */
static uint32_t udp_errors;     /* 这一秒 sendto 失败的次数 */
static uint32_t no_peer_frames; /* 这一秒拆出来、但还没有对端、没转出去的帧数 */
static uint32_t bad_len_pkts;   /* 这一秒长度检查没过、丢掉的 UDP 包数 */
static uint32_t udp_gap_max_ms; /* 这一秒相邻两个 UDP 包的最大间隔（跨秒的那一对算在后一秒） */

static struct sockaddr_in last_received_peer;   /* 最近一个通过长度检查的 UDP 包的发件人，串口拆出的帧发给它 */
static socklen_t last_received_peer_len;        /* 它的长度，sendto 要传；0 = 还没收到过通过检查的包 */
static uint64_t last_udp_rx_ms;                 /* 上一个 UDP 包到的时刻，0 = 还没收到过 */
static PcLink_CarStatus_t last_status;          /* 最新一帧 CAR_STATUS 的 data */

static void on_frame(const uint8_t *frame, uint16_t frame_len)
{
    uint16_t cmd = (uint16_t)(frame[5] | ((uint16_t)frame[6] << 8));
    const uint8_t *data = &frame[7];
    frame_bytes += (uint32_t)frame_len;

    switch (cmd)
    {
        case PC_LINK_CMD_CAR_STATUS:
            if (frame_len >= (FRAME_OVERHEAD + sizeof(PcLink_CarStatus_t)))
            {
                status_frames++;
                memcpy(&last_status, data, sizeof(PcLink_CarStatus_t));
            }
            break;
        default:
            break;
    }
}

/* mode、flags 是最新一帧 CAR_STATUS 的；这一秒一帧都没收到时还是以前那帧的，看状态帧数判断 */
void bridge_print_stats(void)
{
    printf("串口 收 %4u 写 %4u B  成帧 %4u B  状态 %2u 帧  UDP 收 %3u 发 %3u 包  最大间隔 %4u ms"
           "  没对端 %2u  长度不对 %u  发失败 %u  mode %u  flags 0x%02X\n",
           rx_bytes, tx_bytes, frame_bytes, status_frames, udp_rx_pkts, udp_tx_pkts, udp_gap_max_ms,
           no_peer_frames, bad_len_pkts, udp_errors, last_status.mode, last_status.flags);
    rx_bytes = 0U;
    tx_bytes = 0U;
    frame_bytes = 0U;
    status_frames = 0U;
    udp_rx_pkts = 0U;
    udp_tx_pkts = 0U;
    udp_errors = 0U;
    no_peer_frames = 0U;
    bad_len_pkts = 0U;
    udp_gap_max_ms = 0U;
}

int bridge_serial_to_udp(int serial_fd, int udp_fd)
{
    /* 非阻塞 read 的返回值：>0 读到数据；0 是挂断（拔 CH340 就是这样），不是出错，errno 没设，不能用 perror；
       -1 且 errno 是 EAGAIN 是这次没数据（比如被别的进程先读走了），不算错，回去接着等；其他 -1 才是真出错 */
    uint8_t uart_buf[100];
    ssize_t n = read(serial_fd, uart_buf, sizeof(uart_buf));
    if (n > 0)
    {
        rx_bytes += (uint32_t)n;
        for (ssize_t i = 0; i < n; i++)
        {
            /* Frame_RxByte 每调一次就往拆帧里喂一个字节，返回值要存下来用，不能再调一次去取 */
            uint16_t len = Frame_RxByte(uart_buf[i]);
            if (len != 0U)
            {
                on_frame(Frame_Get(), len);
                if (last_received_peer_len == 0U)
                {
                    /* 还没收到过通过检查的 UDP 包，不知道发给谁 */
                    no_peer_frames++;
                    continue;
                }
                if (sendto(udp_fd, Frame_Get(), len, 0,
                           (struct sockaddr *)&last_received_peer, last_received_peer_len) >= 0)
                {
                    udp_tx_pkts++;
                }
                else
                {
                    /* sendto 失败多半是网络那头的原因，会一直失败下去，每帧打一行就是每秒几十行；
                       只打这一秒的第一次，次数看每秒那行 */
                    udp_errors++;
                    if (udp_errors == 1U)
                    {
                        perror("sendto");
                    }
                }
            }
        }
    }
    else if (n == 0)
    {
        fprintf(stderr, "串口被挂断\n");
        return -1;
    }
    else if (errno != EAGAIN)
    {
        perror("read");
        return -1;
    }
    return 0;
}

int bridge_udp_to_serial(int udp_fd, int serial_fd, uint64_t rx_ms)
{
    unsigned char udp_buf[200];
    struct sockaddr_in peer;                  // recvfrom 填：谁发来的
    socklen_t plen = sizeof(peer);            // 传入传出：进去是 peer 的大小，出来是地址实际的长度，所以每次都要重新设
    /* 非阻塞 recvfrom 的返回值：>=0 收到一个包，0 也是（UDP 允许 0 字节的包，和串口 read 返回 0 是挂断不一样）；
       -1 且 errno 是 EAGAIN 是 poll 报了可读、其实没有包（见 udp_open 里 SOCK_NONBLOCK 的注释），回去接着等 */
    ssize_t n = recvfrom(udp_fd, udp_buf, sizeof(udp_buf), 0, (struct sockaddr *)&peer, &plen);
    if (n >= 0)
    {
        /* 相邻两个 UDP 包的间隔。RM-Link 的控制帧一帧一个包，间隔超过 100 ms（PC_LINK_TIMEOUT_MS）C 板就判离线 */
        if (last_udp_rx_ms != 0U)
        {
            uint32_t gap = (uint32_t)(rx_ms - last_udp_rx_ms);
            if (gap > udp_gap_max_ms)
            {
                udp_gap_max_ms = gap;
            }
        }
        last_udp_rx_ms = rx_ms;
        udp_rx_pkts++;

        /* 一个包要正好是一整帧才写串口：C 板拆帧时帧头过了 CRC8 就按 data_len 往后收，CRC16 错整段丢掉、
           不回头重找，比帧头说的短的包会把后面那帧真帧一起吃掉。CRC 不验，C 板会验。
           帧长 9（data 空）~ 189（data 180，C 板的上限）两头都合法。上限要单独查：只查 包长 = data_len + 9 的话，
           data_len 181~191 的包（190~200 B，比 udp_buf 长、被截短的也算）也能过。
           n < 3 时 [1][2] 不是这个包写进来的，data_len 没意义，但 && 从左往右算，n >= FRAME_OVERHEAD 不成立就用不到它 */
        uint16_t data_len = (uint16_t)(udp_buf[1] | ((uint16_t)udp_buf[2] << 8));
        if ((n >= FRAME_OVERHEAD) && (n <= FRAME_MAX_LEN) && (udp_buf[0] == FRAME_SOF) &&
            (n == data_len + FRAME_OVERHEAD))
        {
            last_received_peer = peer;
            last_received_peer_len = plen;

            /* 原样写串口。write 的 EAGAIN 和 read 的不一样：是串口的发送缓冲区满了，一个字节都没写进去，
               这一帧就丢了，所以也打出来。只写进去一部分时 C 板收到半帧，会接着往后收，把后面的帧也吃掉。
               正常每秒最多几 KB，921600 波特率每秒能发 92160 B，缓冲区满不了；真碰到了只打一行、不补写，
               控制帧 20 ms 后就有新的 */
            ssize_t w = write(serial_fd, udp_buf, (size_t)n);
            if (w < 0)
            {
                perror("write");
            }
            else
            {
                tx_bytes += (uint32_t)w;
                if (w != n)
                {
                    fprintf(stderr, "write: 只写了 %zd/%zd 字节\n", w, n);
                }
            }
        }
        else
        {
            bad_len_pkts++;
        }
    }
    else if (errno != EAGAIN)
    {
        perror("recvfrom");
        return -1;
    }
    return 0;
}
