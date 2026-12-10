//
// Created by game on 2026/12/10.
//
#include <stdio.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include "stdint.h"
/* 打开 UDP 端口 port，返回 fd；失败打印原因，返回 -1 */
int udp_open(uint16_t port)
{
    // DGRAM = UDP,设置成非阻塞//
    int fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    if (fd < 0)
    {
        perror("socket");
        close(fd);
        return -1;
    }
    /*bind监听port指定端口*/
    struct sockaddr_in me = {0};
    me.sin_family = AF_INET;
    me.sin_port = htons(port);                    // 端口
    me.sin_addr.s_addr = htonl(INADDR_ANY);       // 本机任意网卡
    if (bind(fd, (struct sockaddr *)&me, sizeof me) < 0)
    {
        perror("bind");
        close(fd);
        return -1;
    }

    printf("listening on UDP 9000\n");
    return fd;
}