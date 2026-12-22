#ifndef RMLINK_TEST_STUB_MAIN_H
#define RMLINK_TEST_STUB_MAIN_H

/* 主机上编 Shared/Link/pc_link.c 用的假 main.h: pc_link.c 只用到 HAL_GetTick, 由 tests/c_vectors.c 提供 */
#include <stdint.h>

uint32_t HAL_GetTick(void);

#endif
