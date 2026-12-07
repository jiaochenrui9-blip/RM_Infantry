cmake_minimum_required(VERSION 3.16)
project(pi_bridge C)

add_executable(pi_bridge main.c)

# 命令码和 data 布局和 C 板共用一份：Shared/Link/pc_link.h（只依赖 stdint.h）
target_include_directories(pi_bridge PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../Shared/Link)
target_compile_options(pi_bridge PRIVATE -Wall -Wextra)
