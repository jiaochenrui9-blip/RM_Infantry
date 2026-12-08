#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "serial.h"
#include <time.h>
#include <unistd.h>
#include "poll.h"

/* 每秒一行的计数，print_stats 打完清零 */
static uint32_t rx_bytes;       /* 这一秒从串口读到的字节数 */

/* 1 s 定时到点时调 */
static void print_stats(void)
{
    printf("收 %4u B\n", rx_bytes);
    rx_bytes = 0U;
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
    char buf[100];

    while (1)
    {
        uint64_t wait = next_tick - now_ms();
        /*每次循环计算超时时间*/
        int ret = poll(&pfd, 1, wait);
        /*等于0则说明超时了*/
        if (ret < 0)
        {
            perror("poll");
            break;
        }
        /*有串口数据可读*/
        if (pfd.revents & POLLIN)
        {
            int n = read(fd, buf, sizeof(buf));
            if (n <= 0)
            {
                perror("read");
                break;
            }
            rx_bytes += n;
        }

        if ((int64_t)(now_ms() - next_tick) >= 0)
        {
            print_stats();
            next_tick += 1000;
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
    return 1;   /* run 只在串口出错时返回，原因它已经打出来了 */
}
