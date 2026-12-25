#!/bin/bash
# 树莓派 5 排针上的硬件串口 uart0，代替 CH340 接 C 板（不走 USB）。开好以后是 /dev/ttyAMA0
#
# 接线（两边都断电再接，都是 3.3 V 电平）：
#   8 号脚  GPIO14 TXD → C 板 J30 的 1（RXD）
#   10 号脚 GPIO15 RXD ← C 板 J30 的 2（TXD）
#   6 号脚  GND        — C 板 J30 的 3；J30 的 4（5V）不接
#
# 不用现成的 uart0-pi5：Ubuntu 6.8.0-raspi 的设备树给 uart0 配了 DMA，树莓派官方因为它丢数据、攒成大块才交上来，
#   后来去掉了（提交 cc63d552b9aa、cd231d4775b1）。overlay 不能删属性，这里把 dma-names 换成驱动不认的名字，
#   驱动找不到 tx / rx 通道就用中断收发：32 字节 FIFO，收到一半进中断，921600 波特下还有约 170 us 余量。
#
# 用法（在树莓派上，要 root）：
#   sudo bash pi5_uart.sh          装好，10 秒后关机（关机后接线）
#   sudo bash pi5_uart.sh remove   撤掉，重启后生效
#   bash pi5_uart.sh check         不用 root：只在临时文件上套一遍，看结果对不对
set -e

OVERLAY=/boot/firmware/overlays/car-uart0.dtbo
CONFIG=/boot/firmware/config.txt
LINE=dtoverlay=car-uart0

build() {
    dtc -q -@ -I dts -O dtb -o "$1" - <<'EOF'
/dts-v1/;
/plugin/;
/ {
    compatible = "brcm,bcm2712";
    fragment@0 {
        target = <&uart0>;
        __overlay__ {
            pinctrl-0 = <&uart0_pins>;
            dma-names = "unused-tx", "unused-rx";
            status = "okay";
        };
    };
};
EOF
}

if [ "${1:-install}" != check ] && [ "$(id -u)" != 0 ]; then
    echo "要用 sudo 跑"
    exit 1
fi

case "${1:-install}" in
install)
    build "$OVERLAY"
    [ -e "$CONFIG.bak-uart" ] || cp "$CONFIG" "$CONFIG.bak-uart"
    grep -qx "$LINE" "$CONFIG" || printf '\n[all]\n%s\n' "$LINE" >>"$CONFIG"
    sync
    echo "装好了，10 秒后关机。关机后断电接线：TXD 接 8 号脚，RXD 接 10 号脚，GND 接 6 号脚。"
    sleep 10
    poweroff
    ;;
remove)
    sed -i "/^$LINE\$/d" "$CONFIG"
    rm -f "$OVERLAY"
    echo "撤掉了，重启后生效"
    ;;
check)
    tmp=$(mktemp -d)
    trap 'rm -rf "$tmp"' EXIT
    build "$tmp/o.dtbo"
    fdtoverlay -i /boot/firmware/bcm2712-rpi-5-b.dtb -o "$tmp/out.dtb" "$tmp/o.dtbo"
    node=$(fdtget "$tmp/out.dtb" /__symbols__ uart0)
    pins=$(fdtget "$tmp/out.dtb" /__symbols__ uart0_pins)
    echo "$node：status=$(fdtget "$tmp/out.dtb" "$node" status)，dma-names=$(fdtget "$tmp/out.dtb" "$node" dma-names)"
    echo "引脚：$(fdtget -l "$tmp/out.dtb" "$pins" 2>/dev/null | tr '\n' ' ')$(for p in $(fdtget -l "$tmp/out.dtb" "$pins"); do fdtget "$tmp/out.dtb" "$pins/$p" pins; done | tr '\n' ' ')$(fdtget "$tmp/out.dtb" "$pins" pins 2>/dev/null)"
    ;;
*)
    echo "用法：sudo bash $0 [remove]，或 bash $0 check"
    exit 1
    ;;
esac
