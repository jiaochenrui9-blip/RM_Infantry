#include <errno.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#include "serial.h"
#include "udp.h"
#include "pc_link.h"
#include "frame.h"

/* 每秒一行的计数，print_stats 打完清零 */
static uint32_t rx_bytes;       /* 这一秒从串口读到的字节数 */
static uint32_t frame_bytes;    /* 这一秒拆出来的帧（两个 CRC 都对）的字节数之和 */
static uint32_t status_frames;  /* 这一秒拆出来的 CAR_STATUS 帧数 */
static uint32_t hb_frames;      /* 这一秒拆出来的 C 板心跳回复（src 2）帧数，一帧算一次往返，所以也是往返的样本数 */
static uint32_t udp_rx_pkts;    /* 这一秒 recvfrom 收到的 UDP 包数 */
static uint32_t udp_tx_pkts;    /* 这一秒 sendto 发出去的 UDP 包数（只算成功的） */
static struct sockaddr_in last_received_peer;  /* 最新一帧 UDP 收到的源地址，sendto 发回去用它 */
static socklen_t last_received_peer_len;  /* last_received_peer 的实际长度，sendto 要传 */
static uint32_t udp_errors;      /* 这一秒 sendto 失败的次数 */
/* 这一秒心跳往返时间（ms）的最小、最大、总和，hb_frames 为 0 时没意义。
   最小值清成 UINT32_MAX，第一个样本一定比它小，on_frame 里不用单独处理第一个 */
static uint32_t rtt_min_ms = UINT32_MAX;
static uint32_t rtt_max_ms;
static uint32_t rtt_sum_ms;

static PcLink_CarStatus_t last_status;  /* 最新一帧 CAR_STATUS 的 data */

static uint64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

static void on_frame(const uint8_t *frame,uint16_t frame_len)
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
        case PC_LINK_CMD_HEARTBEAT:
            if (frame_len >= (FRAME_OVERHEAD + sizeof(PcLink_Heartbeat_t)))
            {
                PcLink_Heartbeat_t hb;

                memcpy(&hb, data, sizeof(PcLink_Heartbeat_t));
                /* C 板只回 src 0 的心跳，回的 src 是 2，timestamp 是把我们发出去的那 4 个字节原样拷回来 */
                if (hb.src == PC_LINK_SRC_CAR)
                {
                    /* 往返 = 收到回复的时刻 - 发出时填进去的时刻，两个都是 Pi 自己的时钟，不用和 C 板对时。
                       收到的时刻要在这里重新读：run 开头的 now 是 poll 之前读的，poll 一直睡到这些字节到了才醒，
                       用它会把等的这段漏掉。发的时候填的是 u32，这里也截成 u32 再减：无符号减法按 2^32 取模，
                       49.7 天回绕一次也照样对；在 u64 里减，开机超过 49.7 天以后结果会多出 2^32 的整数倍 */
                    uint32_t rtt = (uint32_t)now_ms() - hb.timestamp_ms;

                    hb_frames++;
                    rtt_sum_ms += rtt;
                    if (rtt < rtt_min_ms)
                    {
                        rtt_min_ms = rtt;
                    }
                    if (rtt > rtt_max_ms)
                    {
                        rtt_max_ms = rtt;
                    }
                }
            }
            break;
        default:
            break;
    }
}

/* 只为单独测串口：Pi 自己发心跳（src 0），C 板回 src 2 的，on_frame 里算往返。接成桥以后不能留：
   C 板也会回这一份，转给电脑后，电脑拿 Pi 的时间戳和自己的时钟相减，往返就乱了 */
static void send_heartbeat(int fd)
{
    PcLink_Heartbeat_t hb = {.timestamp_ms = (uint32_t)now_ms(), .src = PC_LINK_SRC_PC, .state = PC_LINK_STATE_NORMAL};
    uint8_t buf[FRAME_OVERHEAD + sizeof(PcLink_Heartbeat_t)];   /* Frame_Pack 要 data 长度 + FRAME_OVERHEAD */
    uint16_t len = Frame_Pack(buf, PC_LINK_CMD_HEARTBEAT, &hb, sizeof(hb));
    ssize_t n = write(fd, buf, len);

    /* 没写完只打一行、不补写：下个周期还会发 */
    if (n < 0)
    {
        perror("write");
    }
    else if (n != len)
    {
        fprintf(stderr, "write: 只写了 %zd/%u 字节\n", n, len);
    }
}

/* 1 s 定时到点时调。mode、flags、角度是最新一帧的；这一秒一帧都没收到时还是以前那帧的，看帧数判断。
   往返放在行尾：这一秒没收到心跳回复时只打 --，前面各列不错位 */
static void print_stats(void)
{
    printf("收 %4u B  成帧 %4u B  状态 %2u 帧  心跳 %u 帧  mode %u  flags 0x%02X  yaw %7.2f  pitch %7.2f"
           "  UDP 收 %3u 发 %3u 包",
           rx_bytes, frame_bytes, status_frames, hb_frames, last_status.mode, last_status.flags,
           last_status.gimbal_yaw / 100.0, last_status.gimbal_pitch / 100.0, udp_rx_pkts, udp_tx_pkts);
    if (hb_frames > 0U)
    {
        printf("  往返 %u~%u ms 平均 %.1f\n", rtt_min_ms, rtt_max_ms, (double)rtt_sum_ms / hb_frames);
    }
    else
    {
        printf("  往返 --\n");
    }
    rx_bytes = 0U;
    frame_bytes = 0U;
    status_frames = 0U;
    hb_frames = 0U;
    udp_rx_pkts = 0U;
    udp_tx_pkts = 0U;
    rtt_min_ms = UINT32_MAX;
    rtt_max_ms = 0U;
    rtt_sum_ms = 0U;
}

static void run(int serial_fd, int udp_fd)
{
    uint64_t next_print = now_ms() + 1000;
    struct pollfd pfd[2] = {{ .fd = serial_fd, .events = POLLIN },
                            { .fd = udp_fd,    .events = POLLIN }};

    while (1)
    {
        /* 定时和超时用同一个 now：先做到点的事，再用它算超时。next_print、next_send 都从 now 往后推，做完到点的以后
           两个都在 now 后面，超时就一定在 1~100 ms；写成 next += 周期 的话，卡住超过一个周期时加完还在 now 前面，
           无符号相减绕回，转 int 成负数，poll 无限等 */
        uint64_t now = now_ms();
        if (now >= next_print)
        {
            print_stats();
            next_print = now + 1000;
        }
        /* 超时返回 0，这时 revents 也是 0，下面什么都不做，回到开头处理定时 */
        int ret = poll(pfd, 2, (int)(next_print - now));
        if (ret < 0)
        {
            perror("poll");
            break;
        }
        /* revents 有任何一位就去 read，不只看 POLLIN。POLLERR、POLLHUP、POLLNVAL 不请求也会报，条件不消失就一直报；
           只看 POLLIN 的话，只来这几位时既不读也不退出，poll 每次立刻返回，循环空转。串口出了这些事，read 会返回 0 或 -1 */
        if (pfd[0].revents != 0)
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
                            /* 还没收到过 UDP 包，没地址发不出去 */
                            continue;
                        }
                        if (sendto(udp_fd,Frame_Get(),len,0,
                            (struct sockaddr *)&last_received_peer,last_received_peer_len) >= 0)
                        {
                            udp_tx_pkts++;
                        }
                        else
                        {
                            udp_errors++;
                            perror("sendto");
                        }

                    }
                }
            }
            else if (n == 0)
            {
                fprintf(stderr, "串口被挂断\n");
                break;
            }
            else if (errno != EAGAIN)
            {
                perror("read");
                break;
            }
        }

        if (pfd[1].revents != 0)
        {
            unsigned char udp_buf[200];
            struct sockaddr_in peer;                  // recvfrom 填：谁发来的
            socklen_t plen = sizeof(peer);            // 传入传出：进去是 peer 的大小，出来是地址实际的长度，所以每次都要重新设
            /* 非阻塞 recvfrom 的返回值：>=0 收到一个包，0 也是（UDP 允许 0 字节的包，和串口 read 返回 0 是挂断不一样）；
               -1 且 errno 是 EAGAIN 是 poll 报了可读、其实没有包（见 udp_open 里 SOCK_NONBLOCK 的注释），回去接着等 */
            ssize_t n = recvfrom(udp_fd, udp_buf, sizeof(udp_buf), 0, (struct sockaddr *)&peer, &plen);
            if (n >= 0)
            {
                udp_rx_pkts++;
                uint16_t data_len = (uint16_t)(udp_buf[1] | ((uint16_t)udp_buf[2] << 8));
                if ( n > 9 && n < (9 + FRAME_MAX_DATA_LEN) && udp_buf[0] == FRAME_SOF && n == data_len + 9)
                {
                    last_received_peer = peer;
                    last_received_peer_len = plen;

                    /*UDP收到之后原样写到串口，要检查长度，Frame_Pack 里有长度上限，超过就返回 0 */
                    if (write(serial_fd, udp_buf, n) < 0)
                    {
                        if (errno != EAGAIN)
                        {
                            perror("write");
                        }
                    }
                }
            }
            else if (errno != EAGAIN)
            {
                perror("recvfrom");
                break;
            }
        }
    }
}

int main(int argc, char **argv)
{
    unsigned long baud;
    unsigned long port;
    char *end;
    int serial_fd;
    int udp_fd;

    /* stdout 接的是管道（ssh k1 "命令" 这样不带 -t 跑，或者重定向到文件）时是全缓冲，攒满一个缓冲区才真正写出去；
       被 timeout 用 SIGTERM 杀掉时，还没写出去的就丢了。改成行缓冲，打完一行就写出去 */
    setvbuf(stdout, NULL, _IOLBF, 0);

    if (argc != 4)
    {
        fprintf(stderr, "用法：%s <串口> <波特率> <UDP 端口>，例如 %s /dev/ttyUSB0 921600 9000\n", argv[0], argv[0]);
        return 1;
    }
    baud = strtoul(argv[2], &end, 10);
    if ((end == argv[2]) || (*end != '\0'))
    {
        fprintf(stderr, "波特率要是数字：%s\n", argv[2]);
        return 1;
    }
    /* 端口 0 给 bind 的意思是“随便分一个空闲端口”，电脑就不知道往哪发了，所以不收；
       strtoul 收到 "-1" 不报错，负号按无符号取反，返回 ULONG_MAX，被 > 65535 挡掉 */
    port = strtoul(argv[3], &end, 10);
    if ((end == argv[3]) || (*end != '\0') || (port == 0UL) || (port > 65535UL))
    {
        fprintf(stderr, "UDP 端口要是 1~65535 的数字：%s\n", argv[3]);
        return 1;
    }

    serial_fd = serial_open(argv[1], (uint32_t)baud);
    if (serial_fd < 0)
    {
        return 1;
    }
    udp_fd = udp_open((uint16_t)port);
    if (udp_fd < 0)
    {
        return 1;
    }
    run(serial_fd, udp_fd);
    return 1;   /* run 只在出错时返回（串口挂断也算），原因它已经打出来了 */
}
