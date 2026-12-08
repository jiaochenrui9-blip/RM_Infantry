#include "serial.h"
#include <stdio.h>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>

int serial_open(const char *dev, uint32_t baud)
{
    /* 打开串口设备文件 */
    int fd = open(dev, O_RDWR);
    if (fd < 0)
    {
        perror("open");
        return -1;
    }
    /* 配成 raw、8N1、无流控，波特率 baud（如 921600），清掉打开前积在缓冲区里的旧字节 */
    struct termios tty;
    if (tcgetattr(fd, &tty) < 0)
    {
        perror("tcgetattr");
        close(fd);
        return -1;
    }
    cfmakeraw(&tty);
    cfsetspeed(&tty, baud);
    if (tcsetattr(fd, TCSANOW, &tty) < 0)
    {
        perror("tcsetattr");
        close(fd);
        return -1;
    }
    /* 清掉打开前积在缓冲区里的旧字节 */
    tcflush(fd, TCIOFLUSH);
    return fd;
}

