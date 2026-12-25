#!/bin/sh
# C 板经 USB 接树莓派时用这个起 pi_bridge。C 板复位、烧录时虚拟串口会消失再出现，pi_bridge 读到挂断就退出；
# 这里等串口回来，再起一次。Ctrl+C 停。
# 用法：sh pi_bridge_usb.sh [UDP 端口]，默认 9000

DIR=$(cd "$(dirname "$0")" && pwd)
BIN=$DIR/../build/pi_bridge                         # 在仓库的 tools/ 里
[ -x "$BIN" ] || BIN=$HOME/RM_Infantry/Wireless/Pi_Bridge/build/pi_bridge    # 单独拷到别处时
if [ ! -x "$BIN" ]; then
    echo "没找到 pi_bridge，先在 Wireless/Pi_Bridge 里编译"
    exit 1
fi

trap 'exit 0' INT TERM

# 上一次的 ssh 会话没收尾时（Wi-Fi 掉了、换了网），旧的脚本和 pi_bridge 还占着串口和 UDP 端口，
# 新起的会一直报 bind: Address already in use。先停脚本再停 pi_bridge，免得旧脚本又起一个
found=
for pid in $(pgrep -f '^(/bin/)?sh .*pi_bridge_usb\.sh'); do
    [ "$pid" != "$$" ] && kill "$pid" 2>/dev/null && found=1
done
pkill -x pi_bridge && found=1
if [ -n "$found" ]; then
    echo "停掉了上次没收尾的桥"
    sleep 1
fi

# 树莓派 5 的蓝牙和 Wi-Fi 共用天线，开着时电脑发来的包成串到。关它不用 sudo，重启后会自己打开
if timeout 5 bluetoothctl power off >/dev/null 2>&1; then
    echo "蓝牙关了（重启后会自己打开）"
else
    echo "蓝牙没关成，电脑发来的包可能成串到"
fi

waiting=0
while :; do
    # by-id 的名字里带芯片序列号，和插哪个 USB 口、这次叫 ttyACM 几没关系
    dev=$(ls /dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_* 2>/dev/null | head -n 1)
    if [ -n "$dev" ]; then
        echo "接上 $dev"
        "$BIN" "$dev" 921600 "${1:-9000}"       # USB 虚拟串口不管波特率，这个数只是参数要填
        waiting=0
    elif [ "$waiting" = 0 ]; then
        echo "等 C 板的虚拟串口（线接好没有、C 板有没有电）"
        waiting=1
    fi
    sleep 1
done
