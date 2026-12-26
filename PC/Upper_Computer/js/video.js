/*
 * 相机画面: 树莓派上 gige_live.py 的 /video (MJPEG, multipart/x-mixed-replace)。
 * 用 fetch 读流, 按 Content-Length 切出一张张 JPEG; 只解码最新的一张, 解不过来就跳过。
 * 页面每帧画 frame (ImageBitmap); age() 是它到手多久了, fps 是最近一秒解出的帧数。
 */
(function () {
  'use strict';
  const STALL_MS = 3000; // 这么久没收到数据就断开重连: Wi-Fi 掉过以后旧连接可能一直挂着不报错
  const RETRY_MS = 1000;
  const text = new TextDecoder();

  // 段头结尾 "\r\n\r\n" 的位置, 没有返回 -1
  function headerEnd(b) {
    for (let i = b.indexOf(13); i >= 0 && i + 3 < b.length; i = b.indexOf(13, i + 1)) {
      if (b[i + 1] === 10 && b[i + 2] === 13 && b[i + 3] === 10) return i;
    }
    return -1;
  }

  class VideoStream {
    constructor() {
      this.frame = null;
      this.fps = 0;
      this._run = 0; // start / stop 都加一, 旧的读流和解码看到号变了就退出
      this._abort = null;
      this._next = null; // 等着解码的最新一张
      this._decoding = false;
      this._time = 0;
      this._count = 0;
      this._since = 0;
    }

    start(url) {
      this.stop();
      this._since = performance.now();
      this._loop(url, this._run);
    }

    stop() {
      this._run++;
      if (this._abort) this._abort.abort();
      this._next = null;
      if (this.frame) this.frame.close();
      this.frame = null;
      this.fps = this._count = 0;
    }

    age() { return this.frame ? performance.now() - this._time : Infinity; }

    async _loop(url, run) {
      while (run === this._run) {
        const abort = this._abort = new AbortController();
        let timer = 0;
        const alive = () => { clearTimeout(timer); timer = setTimeout(() => abort.abort(), STALL_MS); };
        try {
          alive();
          const res = await fetch(url, { signal: abort.signal, cache: 'no-store' });
          await this._read(res.body.getReader(), run, alive);
        } catch (e) { /* 服务没开、网络断了: 过一会儿再连 */ }
        clearTimeout(timer);
        abort.abort();
        await new Promise((r) => setTimeout(r, RETRY_MS));
      }
    }

    async _read(reader, run, alive) {
      let buf = new Uint8Array(0);
      for (;;) {
        const { value, done } = await reader.read();
        if (done || run !== this._run) return;
        alive();
        const joined = new Uint8Array(buf.length + value.length);
        joined.set(buf);
        joined.set(value, buf.length);
        buf = joined;
        for (let head = headerEnd(buf); head >= 0; head = headerEnd(buf)) {
          const length = /content-length:\s*(\d+)/i.exec(text.decode(buf.subarray(0, head)));
          if (!length) return; // 不是这种流
          const end = head + 4 + Number(length[1]);
          if (buf.length < end) break;
          this._next = buf.slice(head + 4, end);
          if (!this._decoding) this._decode(run);
          buf = buf.subarray(end);
        }
      }
    }

    async _decode(run) {
      this._decoding = true;
      while (this._next && run === this._run) {
        const jpeg = this._next;
        this._next = null;
        try {
          const bitmap = await createImageBitmap(new Blob([jpeg], { type: 'image/jpeg' }));
          if (run !== this._run) { bitmap.close(); break; }
          if (this.frame) this.frame.close();
          this.frame = bitmap;
          const now = this._time = performance.now();
          this._count++;
          if (now - this._since >= 1000) {
            this.fps = Math.round(this._count * 1000 / (now - this._since));
            this._count = 0;
            this._since = now;
          }
        } catch (e) { /* 坏帧丢掉 */ }
      }
      this._decoding = false;
    }
  }

  window.VideoStream = VideoStream;
})();
