#ifndef UDP_H
#define UDP_H

#include <stdint.h>

/* 打开 UDP socket，绑在本机所有地址的 port 上。等数据靠主循环的 poll，所以设成非阻塞。
   成功返回 fd；失败打印原因，返回 -1 */
int udp_open(uint16_t port);

#endif /* UDP_H */
