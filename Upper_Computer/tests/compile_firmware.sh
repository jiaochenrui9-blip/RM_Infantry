#!/usr/bin/env bash
# 在 PC 上用 g++ + 桩头文件对两份固件做语法/类型检查 (不能替代真实 ESP32 编译)
set -e
cd "$(dirname "$0")/.."
for idf in "4,4,0" "5,1,0" "5,5,0"; do
  for s in esp32_bridge esp32_car; do
    g++ -std=gnu++17 -fsyntax-only -Wall -Wextra -Werror -Wno-unused-parameter \
      -include tests/stubs/Arduino.h -I tests/stubs -I firmware/$s \
      "-DSTUB_IDF=((${idf%%,*}<<16)|($(echo $idf|cut -d, -f2)<<8))" \
      -x c++ firmware/$s/$s.ino
    echo "OK  $s  (IDF $idf)"
  done
done
