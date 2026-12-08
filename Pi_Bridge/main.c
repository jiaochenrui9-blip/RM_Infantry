#include <errno.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "serial.h"
#include "pc_link.h"
#include "frame.h"

/* 每秒一行的计数，print_stats 打完清零 */
static uint32_t rx_bytes;       /* 这一秒从串口读到的字节数 */
static uint32_t frame_bytes;    /* 这一秒拆出来的帧（两个 CRC 都对）的字节数之和 */
static uint32_t status_frames;  /* 这一秒拆出来的 CAR_STATUS 帧数 */

static PcLink_CarStatus_t last_status;  /* 最新一帧 CAR_STATUS 的 data */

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
        default:
            break;
    }
}

/* 1 s 定时到点时调。mode、flags、角度是最新一帧的；这一秒一帧都没收到时还是以前那帧的，看帧数判断 */
static void print_stats(void)
{
    printf("收 %4u B  成帧 %4u B  状态 %2u 帧  mode %u  flags 0x%02X  yaw %7.2f  pitch %7.2f\n",
           rx_bytes, frame_bytes, status_frames, last_status.mode, last_status.flags,
           last_status.gimbal_yaw / 100.0, last_status.gimbal_pitch / 100.0);
    rx_bytes = 0U;
    frame_bytes = 0U;
    status_frames = 0U;
}

static uint64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

static void run(int fd)
{
    uint64_t next_tick = now_ms() + 1000;
    struct pollfd pfd = { .fd = fd, .events = POLLIN };
    uint8_t buf[100];

    while (1)
    {
        /* 每轮只读一次时钟，先做到点的事，再用同一个 now 算超时。next_tick 从 now 往后推，超时就一定在 1~1000 ms；
           写成 next_tick += 1000 的话，卡住超过 1 s 时加完还在 now 前面，无符号相减绕回，转 int 成负数，poll 无限等 */
        uint64_t now = now_ms();
        if (now >= next_tick)
        {
            print_stats();
            next_tick = now + 1000;
        }
        /* 超时返回 0，这时 revents 也是 0，下面什么都不做，回到开头处理定时 */
        int ret = poll(&pfd, 1, (int)(next_tick - now));
        if (ret < 0)
        {
            perror("poll");
            break;
        }
        /* revents 有任何一位就去 read，不只看 POLLIN。POLLERR、POLLHUP、POLLNVAL 不请求也会报，条件不消失就一直报；
           只看 POLLIN 的话，只来这几位时既不读也不退出，poll 每次立刻返回，循环空转。串口出了这些事，read 会返回 0 或 -1 */
        if (pfd.revents != 0)
        {
            /* 非阻塞 read 的返回值：>0 读到数据；0 是挂断（拔 CH340 就是这样），不是出错，errno 没设，不能用 perror；
               -1 且 errno 是 EAGAIN 是这次没数据（比如被别的进程先读走了），不算错，回去接着等；其他 -1 才是真出错 */
            ssize_t n = read(fd, buf, sizeof(buf));
            if (n > 0)
            {
                rx_bytes += (uint32_t)n;
                for (ssize_t i = 0; i < n; i++)
                {
                    /* Frame_RxByte 每调一次就往拆帧里喂一个字节，返回值要存下来用，不能再调一次去取 */
                    uint16_t len = Frame_RxByte(buf[i]);
                    if (len != 0U)
                    {
                        on_frame(Frame_Get(), len);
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
    }
}

int main(int argc, char **argv)
{
    unsigned long baud;
    char *end;
    int fd;

    /* stdout 接的是管道（ssh k1 "命令" 这样不带 -t 跑，或者重定向到文件）时是全缓冲，攒满一个缓冲区才真正写出去；
       被 timeout 用 SIGTERM 杀掉时，还没写出去的就丢了。改成行缓冲，打完一行就写出去 */
    setvbuf(stdout, NULL, _IOLBF, 0);

    if (argc != 3)
    {
        fprintf(stderr, "用法：%s <串口> <波特率>，例如 %s /dev/ttyUSB0 921600\n", argv[0], argv[0]);
        return 1;
    }
    baud = strtoul(argv[2], &end, 10);
    if ((end == argv[2]) || (*end != '\0'))
    {
        fprintf(stderr, "波特率要是数字：%s\n", argv[2]);
        return 1;
    }

    fd = serial_open(argv[1], (uint32_t)baud);
    if (fd < 0)
    {
        return 1;
    }
    run(fd);
    return 1;   /* run 只在串口出错或挂断时返回，原因它已经打出来了 */
}
