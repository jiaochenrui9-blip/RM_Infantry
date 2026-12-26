#!/usr/bin/env python3
"""相机画面服务：给 RM-Link 的图传和调节页面。浏览器打开 http://<树莓派地址>:8080/ 是调节页面。

用法: python3 gige_live.py [--port 8080] [--exposure 微秒] [--gain dB]

调节页面在同目录的 gige_live.html。开机自启用 camera_service.sh。接口：
  /video   图传：640×512（原图每 2×2 个像素出一个彩色点），MJPEG，给 RM-Link
  /stream  调节页的原尺寸画面；/zoom  画面中心区域（都是 MJPEG）
  /stats   清晰度、亮度分布、曝光、增益等（JSON）
  /set?exposure=微秒&gain=dB&reset=1   改曝光、增益，清掉清晰度最高值
  /save（POST）  当前设置存进相机的用户配置 1，并设成上电默认
画面只在有人看的时候编码。清晰度是中心区域灰度的拉普拉斯方差，越大越清楚；只在曝光、增益、
对准的东西不变时可比，只在调节页开着时算。
改过的曝光、增益留在相机里（没存的话掉电后回到相机默认），退出时打印出来。
跑着的时候相机的控制权在这个进程手里，gige_grab.py 会被拒。
"""
import argparse
import json
import os
import signal
import socket
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

import cv2
import numpy as np

import gige_grab as g

PAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gige_live.html")
ROI_WIDTH, ROI_HEIGHT = 160, 120  # 算清晰度、放大显示的中心区域
USER_SET = 1                      # UserSetSelector / UserSetDefault 里 UserSet1 的值
BAYER_RG8 = 0x01080009
PACKET_GAP_S = 4e-6               # 包间隔，相机默认值：出帧 71 帧/秒；设 0 会丢包，加大则出帧变慢
TUNE_PERIOD_S = 0.03              # 原尺寸画面最快这么久编一次：每帧都编的话编码线程跟不上，图传到不了 60 帧
SEND_BUFFER = 64 * 1024           # 画面连接的发送缓冲给小：网络一卡就丢帧，旧帧不在内核里排队

changed = threading.Condition()   # 来了新帧、编出新 JPEG 时通知
latest = {"frame": None, "frame_id": 0, "time": 0.0}
jpegs = {name: (0, b"") for name in ("video", "stream", "zoom")}  # (序号, JPEG)
viewers = dict.fromkeys(jpegs, 0)  # 每种画面正在看的连接数
stats = {"model": "", "width": 0, "height": 0, "roi": [0, 0, ROI_WIDTH, ROI_HEIGHT],
         "sharpness": 0, "peak": 0, "mean": 0, "clipped_percent": 0, "histogram": [],
         "fps": 0, "lost": 0, "exposure_us": 0, "gain_db": 0}
stop = threading.Event()
save_requested = threading.Event()
save_done = threading.Event()
save_error = None
camera = features = None


def read_settings():
    stats["exposure_us"] = camera.read(features.address("ExposureTime"))
    stats["gain_db"] = round(g.raw_to_gain(camera.read(features.address("Gain"))), 1)


def save_to_camera():
    """要在停止采集、流通道寄存器写回之后调，否则抓图用的包间隔会一起存进去。"""
    camera.write(g.REG_CCP, 2)
    try:
        camera.write(features.address("UserSetSelector"), USER_SET)
        # 写入值要等于选中的配置号。应答马上回来，闪存稍后才写完：紧跟着改值、
        # UserSetLoad 的话这次保存会丢，发完空等 5 s 再动实测存得住
        camera.write(features.address("UserSetSave"), USER_SET, timeout=5.0)
        camera.write(features.address("UserSetDefault"), USER_SET)
    finally:
        camera.write(g.REG_CCP, 0)


def capture(exposure, gain):
    global save_error
    while not stop.is_set():
        with g.streaming(camera, features, exposure, gain, keep_exposure=True,
                         packet_gap=PACKET_GAP_S) as stream:
            read_settings()
            for frame in g.stream_frames(stream, camera):
                if stop.is_set() or save_requested.is_set():
                    break
                if frame:
                    with changed:
                        latest.update(frame=frame, frame_id=latest["frame_id"] + 1, time=time.monotonic())
                        changed.notify_all()
                elif frame is None:
                    stats["lost"] += 1
        exposure = gain = None  # 命令行给的起步值只设一次
        if save_requested.is_set():
            save_requested.clear()
            try:
                save_to_camera()
                save_error = None
            except (IOError, KeyError) as error:
                save_error = str(error)
            save_done.set()


def half_image(frame):
    """640×512。BayerRG8 每 2×2 个像素直接拼一个彩色点，不做整张去马赛克；别的格式整张转完再缩小。"""
    leader, data = frame
    pixel, width, height = struct.unpack(">III", leader[12:24])
    if pixel != BAYER_RG8:
        return cv2.resize(g.to_image(leader, data)[0], None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
    raw = np.frombuffer(data, np.uint8, width * height).reshape(height, width)
    return cv2.merge((raw[1::2, 1::2], raw[0::2, 1::2], raw[0::2, 0::2]))  # B, G, R


def jpeg(image, quality):
    return cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, quality])[1].tobytes()


def publish(name, data):
    with changed:
        jpegs[name] = (jpegs[name][0] + 1, data)
        changed.notify_all()


def encode_tuning(frame):
    """调节页要的东西：原尺寸画面、中心放大、清晰度、亮度分布。"""
    image = g.to_image(*frame)[0]
    if image.ndim == 2:
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    height, width = image.shape[:2]
    x, y = (width - ROI_WIDTH) // 2, (height - ROI_HEIGHT) // 2
    center = image[y:y + ROI_HEIGHT, x:x + ROI_WIDTH]
    sharpness = round(float(cv2.Laplacian(cv2.cvtColor(center, cv2.COLOR_BGR2GRAY), cv2.CV_64F).var()))
    gray = cv2.cvtColor(image[::4, ::4], cv2.COLOR_BGR2GRAY)  # 抽样算亮度
    histogram = cv2.calcHist([gray], [0], None, [32], [0, 256]).ravel()
    stats.update(width=width, height=height, roi=[x, y, ROI_WIDTH, ROI_HEIGHT],
                 sharpness=sharpness, peak=max(stats["peak"], sharpness),
                 mean=round(float(gray.mean())),
                 clipped_percent=round(float((gray >= 250).mean()) * 100, 1),
                 histogram=[int(n) for n in histogram])
    publish("stream", jpeg(image, 80))
    publish("zoom", jpeg(center, 95))


def encode():
    """只处理最新的一帧，来不及的丢掉，收流线程不用等。"""
    done, count, since, tuned = 0, 0, time.monotonic(), 0.0
    while not stop.is_set():
        with changed:
            if not changed.wait_for(lambda: latest["frame_id"] != done, 0.5):
                continue
            frame, done = latest["frame"], latest["frame_id"]
            video = viewers["video"]
            tuning = viewers["stream"] or viewers["zoom"]
        if video:
            publish("video", jpeg(half_image(frame), 80))
        if tuning and time.monotonic() - tuned >= TUNE_PERIOD_S:
            tuned = time.monotonic()
            encode_tuning(frame)
        count += 1
        if time.monotonic() - since >= 1.0:
            stats["fps"] = round(count / (time.monotonic() - since))
            count, since = 0, time.monotonic()


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        url = urlsplit(self.path)
        if url.path == "/":
            with open(PAGE, "rb") as page:
                self.reply("text/html; charset=utf-8", page.read())
        elif url.path in ("/video", "/stream", "/zoom"):
            self.mjpeg(url.path[1:])
        elif url.path == "/stats":
            self.reply_stats()
        elif url.path == "/set":
            try:
                self.change(parse_qs(url.query))
            except (ValueError, IOError) as error:
                self.send_error(400, explain=str(error))
                return
            self.reply_stats()
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path != "/save":
            self.send_error(404)
            return
        save_done.clear()
        save_requested.set()
        if save_done.wait(30):
            result = {"ok": save_error is None, "error": save_error}
        else:
            result = {"ok": False, "error": "超时"}
        self.reply("application/json", json.dumps(result).encode())

    def change(self, query):
        if "exposure" in query:
            value = min(max(int(float(query["exposure"][0])), 62), 9999552)
            camera.write(features.address("ExposureTime"), value)
        if "gain" in query:
            value = min(max(float(query["gain"][0]), 0.0), 14.97)
            camera.write(features.address("Gain"), g.gain_to_raw(value))
        read_settings()
        stats["peak"] = 0

    def reply_stats(self):
        age = round((time.monotonic() - latest["time"]) * 1000)
        self.reply("application/json", json.dumps(dict(stats, age_ms=age)).encode())

    def reply(self, kind, body):
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def mjpeg(self, which):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")  # RM-Link 的页面用 fetch 跨源读
        self.end_headers()
        self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, SEND_BUFFER)
        with changed:
            viewers[which] += 1
            sent = jpegs[which][0]  # 没人看时不编码，存着的那张可能是很久以前的
        try:
            while not stop.is_set():
                with changed:
                    if not changed.wait_for(lambda: jpegs[which][0] != sent, 1.0):
                        continue
                    sent, data = jpegs[which]
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n%s\r\n"
                                 % (len(data), data))
        except (BrokenPipeError, ConnectionResetError):
            pass  # 看的一方断开了
        finally:
            with changed:
                viewers[which] -= 1

    def log_message(self, *args):
        pass


def main():
    global camera, features
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--ip")
    parser.add_argument("--iface", default="eth0")
    parser.add_argument("--exposure", type=int, help="曝光时间，微秒")
    parser.add_argument("--gain", type=float, help="增益，dB（0~14.9）")
    args = parser.parse_args()

    # OpenCV 默认开 4 个线程做去马赛克，四个核占满时收包线程排不上，内核接收缓冲溢出丢帧
    cv2.setNumThreads(1)
    camera = g.Camera(args.ip or g.discover(args.iface))
    features = g.Features(camera)
    stats["model"] = g.text(camera.read_block(0x0068, 32))  # 引导寄存器：型号名
    server = ThreadingHTTPServer(("", args.port), Handler)
    server.daemon_threads = True

    def run_capture():
        try:
            capture(args.exposure, args.gain)
        except Exception as error:
            print("采集出错:", error, flush=True)
        finally:
            stop.set()
            server.shutdown()

    signal.signal(signal.SIGTERM, lambda *_: threading.Thread(target=server.shutdown).start())
    workers = [threading.Thread(target=run_capture), threading.Thread(target=encode)]
    for worker in workers:
        worker.start()
    print("页面在端口 %d" % args.port, flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    stop.set()
    for worker in workers:
        worker.join()
    print("曝光 %d us  增益 %.1f dB（留在相机里）" % (stats["exposure_us"], stats["gain_db"]))


if __name__ == "__main__":
    main()
