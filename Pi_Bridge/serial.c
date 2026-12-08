#include "serial.h"
#include <stdio.h>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>

int serial_open(const char *dev, uint32_t baud)
{
    /* O_NOCTTY：不让串口成为控制终端，否则挂断时内核给会话首进程发 SIGHUP，直接把进程杀掉。
       O_NONBLOCK：read 没数据时立刻返回 -1（errno 是 EAGAIN），不会卡住主循环；等数据交给 poll */
    int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0)
    {
        perror("open");
        return -1;
    }
    /* 串口的设置存在设备里，不跟着程序走，打开时是上一个程序留下的。cfmakeraw 只管 raw 这部分
       （8 位、无校验、不回显、不按行处理），停止位、硬件流控、CLOCAL、CREAD 不管，要自己设 */
    struct termios tty;
    if (tcgetattr(fd, &tty) < 0)
    {
        perror("tcgetattr");
        close(fd);
        return -1;
    }
    cfmakeraw(&tty);
    tty.c_cflag &= ~(CSTOPB | CRTSCTS);     /* 1 个停止位，关掉硬件流控 */
    tty.c_cflag |= CLOCAL | CREAD;          /* 不看调制解调器的控制线，打开接收 */
    /* 不认的波特率会返回 -1、速度不变；不查的话后面 tcsetattr 照样成功，串口静默用原来的波特率 */
    if (cfsetspeed(&tty, baud) < 0)
    {
        perror("cfsetspeed");
        close(fd);
        return -1;
    }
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

