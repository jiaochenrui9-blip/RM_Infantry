#ifndef BRIDGE_H
#define BRIDGE_H

#include <stdint.h>

/* 串口 ⇄ UDP 按帧转发。对端和每秒的计数都存在 bridge.c 里，主循环只管 poll 和定时，哪个 fd 可读就调哪个函数 */

/* 串口可读时调：读一次，拆出的每一帧发给对端，还没有对端就丢。
   串口挂断或出错返回 -1（原因已经打出来了），主循环该退出；其余返回 0 */
int bridge_serial_to_udp(int serial_fd, int udp_fd);

/* UDP 可读时调：收一个包，正好是一整帧就原样写串口、把发件人记成对端，不是就丢。
   rx_ms 是包到的时刻（单调时钟的 ms），量相邻两个包的间隔用。recvfrom 出错返回 -1，主循环该退出；其余返回 0 */
int bridge_udp_to_serial(int udp_fd, int serial_fd, uint64_t rx_ms);

/* 每秒调一次：打一行计数，然后清零 */
void bridge_print_stats(void);

#endif /* BRIDGE_H */
