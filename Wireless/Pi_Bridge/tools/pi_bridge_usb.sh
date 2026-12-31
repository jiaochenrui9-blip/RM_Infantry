#!/bin/sh
# C 板经 USB 接树莓派时用这个起 pi_bridge。C 板复位、烧录时虚拟串口会消失再出现，pi_bridge 读到挂断就退出；
# 这里等串口回来，再起一次。
# 用法：sh pi_bridge_usb.sh            起桥，Ctrl+C 停；装了开机自启时改为看它的输出
#       sh pi_bridge_usb.sh install    开机自启（systemd 用户服务，不用 sudo）
#       sh pi_bridge_usb.sh remove     取消开机自启
#       sh pi_bridge_usb.sh <端口>     换 UDP 端口，默认 9000

SELF=$(readlink -f "$0")
DIR=$(dirname "$SELF")
BIN=$DIR/../build/pi_bridge                         # 在仓库的 tools/ 里
[ -x "$BIN" ] || BIN=$HOME/RM_Infantry/Wireless/Pi_Bridge/build/pi_bridge    # 单独拷到别处时
if [ ! -x "$BIN" ]; then
    echo "没找到 pi_bridge，先在 Wireless/Pi_Bridge 里编译"
    exit 1
fi

UNIT=$HOME/.config/systemd/user/pi-bridge.service
case "$1" in
install)
    set -e
    mkdir -p "${UNIT%/*}"
    cat > "$UNIT" <<EOF
[Unit]
Description=pi_bridge (C board USB serial <-> UDP)

[Service]
Environment=PI_BRIDGE_SERVICE=1
ExecStart=/bin/sh "$SELF"
Restart=always
RestartSec=2

[Install]
WantedBy=default.target
EOF
    loginctl enable-linger                          # 开机就起用户服务，不用等人登录
    systemctl --user daemon-reload
    systemctl --user enable pi-bridge
    systemctl --user restart pi-bridge
    echo "开机自启装好了，桥已经在跑。看输出：sh $SELF"
    exit 0
    ;;
remove)
    systemctl --user disable --now pi-bridge
    rm -f "$UNIT"
    systemctl --user daemon-reload
    loginctl disable-linger
    echo "开机自启取消了"
    exit 0
    ;;
esac

# 自启的桥已经在跑时，手动再起一个会和它互相停掉对方，改成只看它的输出
if [ -z "$PI_BRIDGE_SERVICE" ] && systemctl --user is-active --quiet pi-bridge; then
    echo "开机自启的桥在跑，下面是它的输出（Ctrl+C 只退出查看，桥照跑）"
    exec journalctl --user -u pi-bridge -f -n 5 -o cat
fi

trap 'exit 0' INT TERM

# 上一次的 ssh 会话没收尾时（Wi-Fi 掉了、换了网），旧的脚本和 pi_bridge 还占着串口和 UDP 端口，
# 新起的会一直报 bind: Address already in use。先停脚本再停 pi_bridge，免得旧脚本又起一个
found=
for pid in $(pgrep -f '^(/bin/)?sh .*pi_bridge_usb\.sh( [0-9]+)?$'); do
    [ "$pid" != "$$" ] && kill "$pid" 2>/dev/null && found=1
done
pkill -x pi_bridge && found=1
if [ -n "$found" ]; then
    echo "停掉了上次没收尾的桥"
    sleep 1
fi

# 树莓派 5 的蓝牙和 Wi-Fi 共用天线，开着时电脑发来的包成串到。关它不用 sudo，重启后会自己打开。
# 开机时蓝牙控制器可能比本脚本晚就绪（就绪时系统会把它打开），所以放后台试到关成为止
(
    msg="蓝牙没关成，电脑发来的包可能成串到"
    for i in $(seq 30); do
        if timeout 5 bluetoothctl power off >/dev/null 2>&1; then
            msg="蓝牙关了（重启后会自己打开）"
            break
        fi
        sleep 2
    done
    echo "$msg"
    sleep 1     # 打完就退出的话，journald 记不上这行是哪个服务的
) &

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
