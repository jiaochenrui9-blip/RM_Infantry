cmake_minimum_required(VERSION 3.16)
project(pi_bridge C)

# 板子上 gcc 13 默认 gnu17，WSL 的 gcc 15（CLion 用它看代码）默认 gnu23，定成一样，两边报的错才一致
set(CMAKE_C_STANDARD 17)

# 拆帧、打包直接编 ESP32 桥那份（规则和 C 板 pc_link.c 一样），拆帧只存一份
add_executable(pi_bridge main.c serial.c ../ESP-NOW/main/frame.c
    udp.c
    udp.h
    bridge.c
)

# 命令码和 data 布局和 C 板共用一份：Shared/Link/pc_link.h（只依赖 stdint.h）
target_include_directories(pi_bridge PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Shared/Link
    ${CMAKE_CURRENT_SOURCE_DIR}/../ESP-NOW/main)
target_compile_options(pi_bridge PRIVATE -Wall -Wextra)
