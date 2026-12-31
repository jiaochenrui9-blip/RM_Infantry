#!/bin/bash
# 树莓派 5 自己开 5 GHz 热点 RM-PI5，电脑的 WLAN 直接连它：不经过小主机的热点（Intel 7260，只能开 2.4 GHz）
#
# 热点里树莓派固定是 10.44.0.1，电脑的地址由树莓派分。RM-Link、RM-Tuner 的主机名填 10.44.0.1，端口 9000；
# 登录用 ssh -o HostName=10.44.0.1 pi5。开着热点时树莓派不上外网。
#
# 用法（在树莓派上，要 root）：
#   sudo bash pi5_hotspot.sh          问一个密码，建好热点并切过去；3 分钟内没有设备连上就退回原来的 Wi-Fi
#   sudo bash pi5_hotspot.sh keep     改成开机自动开热点
#   sudo bash pi5_hotspot.sh remove   删掉热点，回原来的 Wi-Fi
set -e

CON=car-hotspot
SSID=RM-PI5
LEASES=/var/lib/NetworkManager/dnsmasq-wlan0.leases # 电脑连上、拿到地址以后这里会多一行

if [ "$(id -u)" != 0 ]; then
    echo "要用 sudo 跑"
    exit 1
fi

case "${1:-start}" in
start)
    read -r -s -p "给热点定个密码（8 位以上，在电脑上连 $SSID 时要填）：" password
    echo
    if ((${#password} < 8)); then
        echo "太短了，要 8 位以上，重新跑一次"
        exit 1
    fi
    old=$(nmcli -g GENERAL.CONNECTION device show wlan0)
    nmcli connection delete "$CON" >/dev/null 2>&1 || true
    # 149 信道（5745 MHz）不用避让雷达。省电关掉，和连 FeixueAP 时一样。
    # pmf 关掉就是纯 WPA2：NetworkManager 默认会一起开 WPA3 和管理帧保护，开热点时不一定每个网卡都支持
    nmcli connection add type wifi ifname wlan0 con-name "$CON" autoconnect no ssid "$SSID" \
        802-11-wireless.mode ap 802-11-wireless.band a 802-11-wireless.channel 149 802-11-wireless.powersave 2 \
        wifi-sec.key-mgmt wpa-psk wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp wifi-sec.pmf disable \
        wifi-sec.psk "$password" \
        ipv4.method shared ipv4.addresses 10.44.0.1/24 ipv6.method disabled >/dev/null
    rm -f "$LEASES"
    systemctl stop car-hotspot-up.timer car-hotspot-guard.timer 2>/dev/null || true
    # 切换会断开这条 SSH，交给 systemd 在后台做
    systemd-run --quiet --collect --unit=car-hotspot-up --on-active=3 nmcli connection up "$CON"
    systemd-run --quiet --collect --unit=car-hotspot-guard --on-active=180 \
        /bin/bash -c "[ -s $LEASES ] || nmcli connection up '$old'"
    echo "3 秒后切到热点，这个窗口会断开，是正常的。"
    echo "现在在电脑的 Wi-Fi 列表里连 $SSID，填刚才的密码。3 分钟内没连上，树莓派自己回到 $old。"
    ;;
keep)
    # 优先级要高过别的自动连接（默认 0），开机才会选热点；热点起不来时 NetworkManager 还会去连别的
    nmcli connection modify "$CON" connection.autoconnect yes connection.autoconnect-priority 100
    echo "以后开机自动开热点 $SSID"
    ;;
remove)
    nmcli connection delete "$CON"
    echo "删掉了，树莓派会自己连回原来的 Wi-Fi"
    ;;
*)
    echo "用法：sudo bash $0 [keep | remove]"
    exit 1
    ;;
esac
