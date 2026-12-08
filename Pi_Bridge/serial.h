#ifndef SERIAL_H
#define SERIAL_H

#include <stdint.h>

/* 打开串口 dev，配成 raw、8N1、无流控，波特率 baud（如 921600），清掉打开前积在缓冲区里的旧字节。
   等数据靠主循环的 poll，所以 read 不能阻塞：没数据时立刻返回。
   成功返回 fd；失败打印原因，返回 -1 */
int serial_open(const char* dev, uint32_t baud);

#endif /* SERIAL_H */
