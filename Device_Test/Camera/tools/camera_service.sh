#!/bin/sh
# 相机画面服务（同目录的 gige_live.py）开机自启，systemd 用户服务，不用 sudo。在树莓派上跑。
# 用法：sh camera_service.sh install    装开机自启并启动
#       sh camera_service.sh remove     停掉并取消
#       sh camera_service.sh            看它的输出
# 服务占着相机的控制权：单独用 gige_grab.py 抓图前先 systemctl --user stop gige-live。
# 相机没接、网口地址还没配好时服务会退出，3 秒后自己再起。

DIR=$(dirname "$(readlink -f "$0")")
UNIT=$HOME/.config/systemd/user/gige-live.service

case "$1" in
install)
    set -e
    mkdir -p "${UNIT%/*}"
    cat > "$UNIT" <<EOF
[Unit]
Description=GigE camera video server (gige_live.py)
StartLimitIntervalSec=0

[Service]
ExecStart=/usr/bin/python3 -u "$DIR/gige_live.py"
Restart=always
RestartSec=3

[Install]
WantedBy=default.target
EOF
    loginctl enable-linger                          # 开机就起用户服务，不用等人登录
    systemctl --user daemon-reload
    systemctl --user enable gige-live
    systemctl --user restart gige-live
    echo "开机自启装好了，服务已经在跑。看输出：sh $0"
    ;;
remove)
    systemctl --user disable --now gige-live
    rm -f "$UNIT"
    systemctl --user daemon-reload                  # linger 不关：pi_bridge 的自启也靠它
    echo "开机自启取消了"
    ;;
*)
    exec journalctl --user -u gige-live -f -n 20 -o cat
    ;;
esac
