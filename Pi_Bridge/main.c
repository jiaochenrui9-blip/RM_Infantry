#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include "serial.h"
#include "udp.h"
#include "bridge.h"

static uint64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

static void run(int serial_fd, int udp_fd)
{
    uint64_t next_print = now_ms() + 1000;
    struct pollfd pfd[2] = {{ .fd = serial_fd, .events = POLLIN },
                            { .fd = udp_fd,    .events = POLLIN }};

    while (1)
    {
        /* 定时和超时用同一个 now：先做到点的事，再用它算超时。next_print 从 now 往后推，做完到点的以后
           一定在 now 后面，超时就在 1~1000 ms；写成 next += 周期 的话，卡住超过一个周期时加完还在 now 前面，
           无符号相减绕回，转 int 成负数，poll 无限等 */
        uint64_t now = now_ms();
        if (now >= next_print)
        {
            bridge_print_stats();
            next_print = now + 1000;
        }
        /* 超时返回 0，这时 revents 也是 0，下面什么都不做，回到开头处理定时 */
        int ret = poll(pfd, 2, (int)(next_print - now));
        if (ret < 0)
        {
            perror("poll");
            break;
        }
        /* revents 有任何一位就去读，不只看 POLLIN。POLLERR、POLLHUP、POLLNVAL 不请求也会报，条件不消失就一直报；
           只看 POLLIN 的话，只来这几位时既不读也不退出，poll 每次立刻返回，循环空转。
           串口出了这些事，read 会返回 0 或 -1，bridge_serial_to_udp 返回 -1，这里退出 */
        if (pfd[0].revents != 0)
        {
            if (bridge_serial_to_udp(serial_fd, udp_fd) < 0)
            {
                break;
            }
        }
        if (pfd[1].revents != 0)
        {
            /* 包到的时刻在这里重新读：上面的 now 是 poll 之前读的，poll 可能已经睡了几百 ms */
            if (bridge_udp_to_serial(udp_fd, serial_fd, now_ms()) < 0)
            {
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
