#include "udp.h"
#include <arpa/inet.h>
#include <netinet/in.h>
#include <stdio.h>
#include <sys/socket.h>
#include <unistd.h>

int udp_open(uint16_t port)
{
    /* SOCK_DGRAM 就是 UDP。SOCK_NONBLOCK：poll 报可读以后 recvfrom 照样可能阻塞（man 2 select 的 BUGS：
       包到了，recvfrom 时才核出校验和不对、被丢掉），阻塞的 socket 会接着等下一个包，整个主循环跟着卡住；
       非阻塞时立刻返回 -1，errno 是 EAGAIN。sendto 碰上发送缓冲区满也不等，同样返回 EAGAIN */
    int fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    if (fd < 0)
    {
        perror("socket");
        return -1;
    }
    /* bind 把 socket 绑到本机的地址和端口上，发到这个端口的包才会进它的接收队列。
       UDP 没有 TCP 的 listen / accept，bind 完就能收 */
    struct sockaddr_in me = {0};
    me.sin_family = AF_INET;
    me.sin_port = htons(port);                    // sockaddr_in 里按网络字节序（大端）存，板子是小端，要转
    me.sin_addr.s_addr = htonl(INADDR_ANY);       // 0.0.0.0：本机任意网卡
    if (bind(fd, (struct sockaddr *)&me, sizeof me) < 0)
    {
        perror("bind");
        close(fd);
        return -1;
    }
    return fd;
}
