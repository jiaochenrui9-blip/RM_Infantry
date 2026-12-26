#!/usr/bin/env python3
"""认网线口上的 GigE Vision 相机；和网口不在一个网段时，给网口临时加一个同网段地址。

用法: sudo python3 gige_ip.py [网卡名，默认 eth0]

相机在别的网段时，它的应答会被内核的反向路径过滤丢掉，普通套接字收不到，
所以用原始套接字收（要 root）。临时地址不写 NetworkManager 的配置，重启或网线
断开后就没了；手动撤销：sudo ip addr del <地址> dev <网卡>
"""
import ipaddress
import itertools
import socket
import struct
import subprocess
import sys
import time

GVCP_PORT = 3956


def parse_ack(frame, port):
    """从以太网帧里取 DISCOVERY_ACK 的 248 字节数据；不是发给 port 的应答返回 None。"""
    if len(frame) < 14 + 20 or frame[12:14] != b"\x08\x00" or frame[23] != 17:
        return None
    udp = 14 + (frame[14] & 0x0F) * 4
    gvcp = frame[udp + 8:]
    if len(gvcp) < 8 + 248 or gvcp[2:4] != b"\x00\x03":
        return None
    if struct.unpack(">HH", frame[udp:udp + 4]) != (GVCP_PORT, port):
        return None
    return gvcp[8:8 + 248]


def parse_info(p):
    def text(b):
        return b.split(b"\0")[0].decode("ascii", "replace")

    return {
        "mac": ":".join("%02x" % x for x in p[10:16]),
        "ip": ipaddress.ip_address(p[36:40]),
        "mask": ipaddress.ip_address(p[52:56]),
        "gateway": ipaddress.ip_address(p[68:72]),
        "vendor": text(p[72:104]),
        "model": text(p[104:136]),
        "version": text(p[136:168]),
        "serial": text(p[216:232]),
        "name": text(p[232:248]),
    }


def discover(iface):
    raw = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(0x0800))
    raw.bind((iface, 0))
    raw.settimeout(0.2)
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    udp.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, iface.encode())
    udp.bind(("", 0))
    port = udp.getsockname()[1]
    found = {}
    for req in range(1, 4):
        # 标志 0x11：要应答，且允许相机用广播应答（它不在本网段时只能这样回）
        udp.sendto(struct.pack(">BBHHH", 0x42, 0x11, 0x0002, 0, req),
                   ("255.255.255.255", GVCP_PORT))
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            try:
                p = parse_ack(raw.recv(2048), port)
            except socket.timeout:
                continue
            if p:
                info = parse_info(p)
                found[info["mac"]] = info
        if found:
            break
    return list(found.values())


def interface_addresses():
    """网卡名 -> [IPv4Interface]"""
    out = subprocess.check_output(["ip", "-4", "-o", "addr", "show"], text=True)
    nets = {}
    for line in out.splitlines():
        field = line.split()
        nets.setdefault(field[1], []).append(ipaddress.ip_interface(field[3]))
    return nets


def choose_address(cam, nets, iface):
    """返回 (要加的地址或 None, 说明)。"""
    if int(cam["ip"]) == 0:
        return None, "相机还没有 IP（在等 DHCP），过一会儿再跑一次"
    for own in nets.get(iface, []):
        if cam["ip"] in own.network:
            return None, "网口已经有同网段地址 %s，不用加" % own
    cam_net = ipaddress.ip_network("%s/%s" % (cam["ip"], cam["mask"]), strict=False)
    for dev, addrs in nets.items():
        if dev not in (iface, "lo") and any(cam_net.overlaps(a.network) for a in addrs):
            return None, "相机网段 %s 和 %s 的网段重叠，加了会把那个网口的路由搅乱，没加" % (cam_net, dev)
    same_c = [ipaddress.ip_address((int(cam["ip"]) & ~0xFF) | n) for n in (100, 101, 102)]
    for host in itertools.chain(same_c, itertools.islice(cam_net.hosts(), 10)):
        if (host in cam_net and host not in (cam["ip"], cam["gateway"],
                                             cam_net.network_address, cam_net.broadcast_address)):
            return "%s/%d" % (host, cam_net.prefixlen), "相机网段 %s" % cam_net
    return None, "相机网段 %s 里挑不出空地址" % cam_net


def main():
    iface = sys.argv[1] if len(sys.argv) > 1 else "eth0"
    try:
        cameras = discover(iface)
    except PermissionError:
        sys.exit("要用 sudo 运行（原始套接字需要 root）")
    if not cameras:
        sys.exit("%s 上没有 GigE Vision 相机应答" % iface)
    for c in cameras:
        print("相机   %s %s  序列号 %s  版本 %s" % (c["vendor"], c["model"], c["serial"], c["version"]))
        print("MAC    %s" % c["mac"])
        print("相机IP %s  掩码 %s  网关 %s" % (c["ip"], c["mask"], c["gateway"]))
        address, why = choose_address(c, interface_addresses(), iface)
        print(why)
        if address:
            subprocess.run(["ip", "addr", "add", address, "dev", iface], check=True)
            print("已给 %s 临时加地址 %s（撤销：sudo ip addr del %s dev %s）"
                  % (iface, address, address, iface))


if __name__ == "__main__":
    main()
