#!/usr/bin/env python3
"""从 GigE Vision 相机抓一帧存成图片。不用相机厂家的 SDK，不用 root。

用法: python3 gige_grab.py [-o 图片路径] [--ip 相机IP] [--iface eth0] [--exposure 微秒] [--gain dB]

先要保证网口有和相机同网段的地址（见同目录 gige_ip.py）。
GVCP（UDP 3956）读写相机寄存器，GVSP 收图像流；AcquisitionStart 这类命令的
寄存器地址各家不同，从相机自带的 GenICam XML 里查。
抓图时改过的寄存器（流通道、触发模式、曝光、增益），退出前写回原值。
gige_live.py 也用这里的相机访问部分。
"""
import argparse
import contextlib
import io
import os
import socket
import struct
import sys
import threading
import time
import xml.etree.ElementTree as ET
import zipfile

import cv2
import numpy as np

GVCP_PORT = 3956

# 引导寄存器（GigE Vision 规范规定的固定地址）
REG_URL = 0x0200          # XML 的位置，512 字节字符串
REG_TICK_HZ_HI = 0x093C   # 时间戳频率，Hz
REG_TICK_HZ_LO = 0x0940
REG_CCP = 0x0A00          # 控制权，写 2 取得、写 0 释放
REG_SCP = 0x0D00          # 图像流发往的端口
REG_SCPS = 0x0D04         # 图像流的包长（含 IP、UDP、GVSP 头），bit30 = 不分片
REG_SCPD = 0x0D08         # 相邻图像包的间隔，单位是时间戳的一个 tick
REG_SCDA = 0x0D18         # 图像流发往的 IP

PACKET_SIZE = 1500        # 网口 MTU 1500
PACKET_GAP_S = 30e-6      # 包间隔：让 Python 来得及收，单帧多花几十毫秒

# PFNC 像素格式 -> (名字, 每像素字节数, 有效位数, OpenCV 转换)
# OpenCV 的 Bayer 名字按第二行的第 2、3 个像素起，和 PFNC 的首行前两个像素对应关系是交错的
PIXEL_FORMATS = {
    0x01080001: ("Mono8", 1, 8, None),
    0x01080008: ("BayerGR8", 1, 8, cv2.COLOR_BayerGB2BGR),
    0x01080009: ("BayerRG8", 1, 8, cv2.COLOR_BayerBG2BGR),
    0x0108000A: ("BayerGB8", 1, 8, cv2.COLOR_BayerGR2BGR),
    0x0108000B: ("BayerBG8", 1, 8, cv2.COLOR_BayerRG2BGR),
    0x01100003: ("Mono10", 2, 10, None),
    0x01100005: ("Mono12", 2, 12, None),
    0x0110000C: ("BayerGR10", 2, 10, cv2.COLOR_BayerGB2BGR),
    0x0110000D: ("BayerRG10", 2, 10, cv2.COLOR_BayerBG2BGR),
    0x0110000E: ("BayerGB10", 2, 10, cv2.COLOR_BayerGR2BGR),
    0x0110000F: ("BayerBG10", 2, 10, cv2.COLOR_BayerRG2BGR),
    0x01100010: ("BayerGR12", 2, 12, cv2.COLOR_BayerGB2BGR),
    0x01100011: ("BayerRG12", 2, 12, cv2.COLOR_BayerBG2BGR),
    0x01100012: ("BayerGB12", 2, 12, cv2.COLOR_BayerGR2BGR),
    0x01100013: ("BayerBG12", 2, 12, cv2.COLOR_BayerRG2BGR),
    0x02180014: ("RGB8", 3, 8, cv2.COLOR_RGB2BGR),
    0x02180015: ("BGR8", 3, 8, None),
}


def gain_to_raw(db):
    """增益寄存器值；换算式取自 MV-CA013-20GC 的 XML，可用范围 64~481。"""
    return round(db / 0.0359) + 64


def raw_to_gain(raw):
    return (raw - 64) * 0.0359


def discover(iface):
    """广播发现，返回第一台应答的相机 IP。"""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, iface.encode())
    s.bind(("", 0))
    s.settimeout(1.0)
    for req in range(1, 4):
        s.sendto(struct.pack(">BBHHH", 0x42, 0x11, 0x0002, 0, req),
                 ("255.255.255.255", GVCP_PORT))
        try:
            while True:
                d, addr = s.recvfrom(1024)
                if d[2:4] == b"\x00\x03" and len(d) >= 8 + 248:
                    p = d[8:]
                    print("相机   %s %s  序列号 %s  IP %s" % (
                        text(p[72:104]), text(p[104:136]), text(p[216:232]),
                        socket.inet_ntoa(p[36:40])))
                    return socket.inet_ntoa(p[36:40])
        except socket.timeout:
            pass
    sys.exit("没收到相机应答：网口上还没有同网段地址的话，先跑 sudo python3 gige_ip.py")


def text(b):
    return b.split(b"\0")[0].decode("ascii", "replace")


class Camera:
    def __init__(self, ip):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.connect((ip, GVCP_PORT))
        self.local_ip = self.sock.getsockname()[0]
        self.req = 0
        self.lock = threading.Lock()  # 请求和应答成对，多线程不能交错

    def command(self, code, payload, timeout=0.5):
        with self.lock:
            self.sock.settimeout(timeout)
            self.req = self.req % 0xFFFF + 1
            packet = struct.pack(">BBHHH", 0x42, 0x01, code, len(payload), self.req) + payload
            for _ in range(4):
                self.sock.send(packet)
                try:
                    while True:
                        d = self.sock.recv(1024)
                        status, ack, length, ack_id = struct.unpack(">HHHH", d[:8])
                        if ack_id != self.req or ack == 0x0089:  # 0x0089 = 还在处理
                            continue
                        if status != 0:
                            raise IOError("命令 0x%04x 返回状态 0x%04x" % (code, status))
                        return d[8:8 + length]
                except socket.timeout:
                    pass
        raise IOError("相机不回应命令 0x%04x" % code)

    def read(self, address):
        return struct.unpack(">I", self.command(0x0080, struct.pack(">I", address)))[0]

    def write(self, address, value, timeout=0.5):
        self.command(0x0082, struct.pack(">II", address, value), timeout)

    def read_block(self, address, length):
        out = b""
        while len(out) < length:
            want = min(536, length - len(out))
            d = self.command(0x0084, struct.pack(">IHH", address + len(out), 0, (want + 3) & ~3))
            out += d[4:4 + want]
        return out


class Features:
    """GenICam XML 里只用到一件事：按功能名找寄存器。

    功能节点沿 pValue 指到寄存器节点；寄存器地址是 Address 与各 pAddress 之和，
    pAddress 指向常量节点或另一个寄存器。
    """

    def __init__(self, camera):
        url = text(camera.read_block(REG_URL, 512))
        if not url.lower().startswith("local:"):
            raise IOError("XML 不在相机里: %s" % url)
        name, address, length = url.split(":", 1)[1].split(";")[:3]
        data = camera.read_block(int(address, 16), int(length.split("?")[0], 16))
        if name.lower().endswith(".zip"):
            archive = zipfile.ZipFile(io.BytesIO(data))
            data = archive.read(archive.namelist()[0])
        root = ET.fromstring(data.rstrip(b"\0"))
        self.camera = camera
        self.nodes, self.parent = {}, {}
        for element in root.iter():
            element.tag = element.tag.split("}")[-1]
        self._collect(root)

    def _collect(self, container):
        # 只登记真正的节点：枚举项、公式变量也带 Name，会和节点重名
        for element in container:
            if element.tag == "Group":
                self._collect(element)
            elif element.tag == "StructReg":
                for entry in element.findall("StructEntry"):
                    self.nodes[entry.get("Name")] = entry
                    self.parent[entry] = element
            else:
                self.nodes[element.get("Name")] = element

    def register(self, name):
        node = self.nodes[name]
        while (node.tag != "StructEntry" and node.find("Address") is None
               and node.find("pAddress") is None):
            node = self.nodes[node.findtext("pValue").strip()]
        return node

    def address(self, name):
        node = self.register(name)
        if node.tag == "StructEntry":
            node = self.parent[node]
        total = sum(int(a.text.strip(), 0) for a in node.findall("Address"))
        return total + sum(self.value(p.text.strip()) for p in node.findall("pAddress"))

    def value(self, name):
        constant = self.nodes[name].findtext("Value")
        if constant is not None:
            return int(constant.strip(), 0)
        return self.camera.read(self.address(name))

    def execute(self, name):
        command = self.nodes[name]
        value = int(command.findtext("CommandValue", "1").strip(), 0)
        target = command.findtext("pValue").strip()
        node = self.register(target)
        bit = node.findtext("Bit") or node.findtext("LSB")
        if bit is not None:  # 按位定义的寄存器；大端时 bit 0 是最高位
            bit = int(bit)
            value <<= 31 - bit if node.findtext("Endianess") == "BigEndian" else bit
        self.camera.write(self.address(target), value)


@contextlib.contextmanager
def streaming(camera, features, exposure=None, gain=None, keep_exposure=False,
              packet_gap=PACKET_GAP_S):
    """取得控制权、配好流通道、开始采集，给出收流的 socket。

    退出时停止采集、写回改过的寄存器、交还控制权。keep_exposure 时曝光和增益不写回。
    packet_gap 是相邻图像包的间隔，秒。
    """
    camera.write(REG_CCP, 2)
    stream = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    stream.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * 1024 * 1024)
    stream.bind((camera.local_ip, 0))
    stream.settimeout(0.2)
    restore = []

    def change(address, value, undo=True):
        if undo:
            restore.append((address, camera.read(address)))
        camera.write(address, value)

    try:
        # 寄存器里每种触发（TriggerSelector）占一位，全 0 才是连续采集
        address = features.address("TriggerMode")
        value = camera.read(address)
        print("触发   %s" % ("开 0x%x（改成关，退出时写回）" % value if value else "关"))
        if value:
            change(address, 0)
        if exposure is not None:
            change(features.address("ExposureTime"), exposure, not keep_exposure)
        if gain is not None:
            change(features.address("Gain"), gain_to_raw(gain), not keep_exposure)
        change(REG_SCPS, 0x40000000 | PACKET_SIZE)
        change(REG_SCDA, struct.unpack(">I", socket.inet_aton(camera.local_ip))[0])
        change(REG_SCP, stream.getsockname()[1])
        tick_hz = camera.read(REG_TICK_HZ_HI) << 32 | camera.read(REG_TICK_HZ_LO)
        if tick_hz:
            change(REG_SCPD, int(tick_hz * packet_gap))

        features.execute("AcquisitionStart")
        try:
            yield stream
        finally:
            features.execute("AcquisitionStop")
    finally:
        for address, value in reversed(restore):
            try:
                camera.write(address, value)
            except IOError as error:
                print("写回寄存器 0x%x 失败: %s" % (address, error))
        camera.write(REG_CCP, 0)
        stream.close()


def stream_frames(stream, camera):
    """收图像流。每到一帧的尾包给出一次：收齐了是 (leader, data)，缺包是 None。

    超时没有包时给出 False，调用者好检查时间和退出条件。顺带发心跳保住控制权。
    """
    block, leader, parts = None, None, {}
    keepalive = time.monotonic() + 1.0
    while True:
        if time.monotonic() > keepalive:  # 控制权 3 秒没有命令就被相机收回
            camera.read(REG_CCP)
            keepalive = time.monotonic() + 1.0
        try:
            d = stream.recv(9000)
        except socket.timeout:
            yield False
            continue
        if len(d) < 8:
            continue
        if d[4] & 0x80:  # 扩展 ID：20 字节头
            number, kind = struct.unpack(">Q", d[8:16])[0], d[4] & 0x0F
            index, body = struct.unpack(">I", d[16:20])[0], d[20:]
        else:
            number, kind = struct.unpack(">H", d[2:4])[0], d[4] & 0x0F
            index, body = int.from_bytes(d[5:8], "big"), d[8:]
        if number != block:
            block, leader, parts = number, None, {}
        if kind == 1:
            leader = body
        elif kind == 3:
            parts[index] = body
        elif kind == 2:  # 尾包的序号 = 数据包个数 + 1
            if leader is not None and len(parts) == index - 1:
                yield leader, b"".join(parts[i] for i in range(1, index))
            else:
                yield None


def to_image(leader, data):
    pixel, width, height = struct.unpack(">III", leader[12:24])
    if pixel not in PIXEL_FORMATS:
        sys.exit("还不认识的像素格式 0x%08x（%dx%d）" % (pixel, width, height))
    name, size, bits, convert = PIXEL_FORMATS[pixel]
    raw = np.frombuffer(data[:width * height * size], np.uint8 if bits == 8 else np.uint16)
    if bits > 8:
        raw = (raw >> (bits - 8)).astype(np.uint8)
    image = raw.reshape((height, width, 3) if size == 3 else (height, width))
    return (cv2.cvtColor(image, convert) if convert is not None else image), name


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("-o", "--output",
                        default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "frame.png"))
    parser.add_argument("--ip")
    parser.add_argument("--iface", default="eth0")
    parser.add_argument("--exposure", type=int, help="临时曝光时间，微秒（62 起）")
    parser.add_argument("--gain", type=float, help="临时增益，dB（0~14.9）")
    args = parser.parse_args()

    camera = Camera(args.ip or discover(args.iface))
    features = Features(camera)
    frame, good, bad = None, 0, 0
    with streaming(camera, features, args.exposure, args.gain) as stream:
        print("曝光   %d us  增益 %.1f dB" % (
            camera.read(features.address("ExposureTime")),
            raw_to_gain(camera.read(features.address("Gain")))))
        start = time.monotonic()
        for result in stream_frames(stream, camera):
            if result:
                frame, good = result, good + 1
            elif result is None:
                bad += 1
            if good >= 10 or time.monotonic() - start > 3.0:
                break
        used = time.monotonic() - start

    print("接收   %.2f s 内完整 %d 帧，缺包 %d 帧" % (used, good, bad))
    if frame is None:
        sys.exit("没收到完整的一帧")
    image, name = to_image(*frame)
    cv2.imwrite(args.output, image)
    print("图像   %dx%d %s  亮度 均值 %.1f 最小 %d 最大 %d" % (
        image.shape[1], image.shape[0], name, image.mean(), image.min(), image.max()))
    print("存到   %s" % args.output)


if __name__ == "__main__":
    main()
