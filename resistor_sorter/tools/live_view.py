#!/usr/bin/env python3
"""Live camera view + command bridge for the VisionController board.

Holds the serial port, keeps asking the board for snapshots ("f") and serves:
  http://localhost:8790/            page: live image, board log, command box
  http://localhost:8790/frame.jpg   latest frame
  http://localhost:8790/log?since=N board text lines as JSON
  POST /cmd  (body = command text)  send a command, e.g. curl -d t0 localhost:8790/cmd

Board text is also appended to logs/board.log, the latest frame is written to
snapshots/latest.jpg, and every "Learned class k (n/4 ...)" saves the frame to
snapshots/teach/class<k>_<n>.jpg.

Usage: python tools/live_view.py [PORT|auto] [--http 8790] [--fps 5]
Close this before uploading a sketch (only one program can hold the port).
"""
import argparse
import json
import os
import re
import shutil
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import serial
from serial.tools import list_ports

VISION_MAC = "28:84:85:5A:DE:EC"

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sorter_console import StreamParser  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SNAP_DIR = os.path.join(ROOT, "snapshots")
LOG_DIR = os.path.join(ROOT, "logs")

PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>Sorter camera</title>
<style>
:root{color-scheme:light dark;--bg:#111;--fg:#ddd;--mut:#888;--line:#333}
body{margin:0;background:var(--bg);color:var(--fg);font:14px -apple-system,system-ui,sans-serif}
main{display:flex;flex-wrap:wrap;gap:16px;padding:16px}
#cam{width:640px;max-width:100%;image-rendering:pixelated;border:1px solid var(--line);background:#000}
#side{flex:1;min-width:280px;display:flex;flex-direction:column;gap:8px}
#log{height:420px;overflow:auto;white-space:pre-wrap;font:12px ui-monospace,Menlo,monospace;
  border:1px solid var(--line);padding:8px}
.btns button,#send button{background:#222;color:var(--fg);border:1px solid #444;border-radius:4px;padding:4px 10px;cursor:pointer}
input{flex:1;background:#000;color:var(--fg);border:1px solid #444;padding:4px 8px;font:13px ui-monospace,Menlo,monospace}
#send{display:flex;gap:6px} #st{color:var(--mut);font-size:12px}
.hl{color:#6f6} .bad{color:#f77}
</style></head><body><main>
<div><img id="cam" src="/stream"><div id="st"></div></div>
<div id="side">
 <div class="btns">
  <button onclick="cmd('o')">bench camera (o)</button><button onclick="cmd('v')">diag (v)</button>
  <button onclick="cmd('r')">read (r)</button><button onclick="cmd('b')">background (b)</button>
  <button onclick="cmd('l')">list (l)</button><button onclick="cmd('p')">params (p)</button>
  <button id="lv" onclick="toggle()">pause live</button>
 </div>
 <form id="send" onsubmit="cmd(this.c.value);this.c.value='';return false">
  <input name="c" placeholder="command, e.g. t0  /  s thr 50" autocomplete="off"><button>send</button></form>
 <div id="log"></div>
</div></main>
<script>
let since=0,live=true;
function cmd(c){fetch('/cmd',{method:'POST',body:c})}
function toggle(){live=!live;fetch('/live?on='+(live?1:0));document.getElementById('lv').textContent=live?'pause live':'resume live'}
async function poll(){
 try{const r=await fetch('/log?since='+since);const j=await r.json();since=j.next;
  const L=document.getElementById('log');const atEnd=L.scrollTop+L.clientHeight>=L.scrollHeight-4;
  for(const t of j.lines){const d=document.createElement('div');d.textContent=t;
   if(/Learned|Recognised|Background captured|System ON/.test(t))d.className='hl';
   if(/FAILED|Unknown|off:|dropped|failed/i.test(t))d.className='bad';L.appendChild(d)}
  if(atEnd)L.scrollTop=L.scrollHeight;
  document.getElementById('st').textContent=j.status}catch(e){}
 setTimeout(poll,400)}
poll();
</script></body></html>"""


class Bridge:
    def __init__(self, port, fps, bench=False):
        self.bench = bench
        self.port_arg = port
        self.ser = self.open_port()
        port = self.ser.port
        self.wlock = threading.Lock()
        self.interval = 1.0 / fps if fps > 0 else 1.0
        self.live = fps > 0  # --fps 0: no automatic snapshots (board spends nothing on USB images)
        self.lines = []          # (index, text)
        self.llock = threading.Lock()
        self.frame = None
        self.frame_id = 0
        self.frame_cv = threading.Condition()
        self.frame_time = 0.0
        self.camera_off = False
        self.last_f = 0.0
        self.waiting_frame = False
        # Opening the port can reboot the board; writing to it while it boots can hang it,
        # so nothing is sent until the board has printed its help text (or stayed quiet).
        self.ready = threading.Event()
        self.saw_rom = False
        self.opened = time.time()
        self.bad_frames = 0
        os.makedirs(os.path.join(SNAP_DIR, "teach"), exist_ok=True)
        os.makedirs(LOG_DIR, exist_ok=True)
        self.logf = open(os.path.join(LOG_DIR, "board.log"), "a", buffering=1)
        self.add_line(f"--- live_view started {time.strftime('%Y-%m-%d %H:%M:%S')} on {port}")

    def find_port(self):
        """PORT argument, or "auto": the vision board, found by its USB serial number (= MAC)."""
        if self.port_arg != "auto":
            return self.port_arg
        for p in list_ports.comports():
            if (p.serial_number or "").upper() == VISION_MAC:
                return p.device
        return None

    def open_port(self):
        while True:
            dev = self.find_port()
            if dev:
                try:
                    ser = serial.Serial()
                    ser.port = dev
                    ser.baudrate = 115200
                    ser.timeout = 0.1
                    ser.dtr = False  # avoid resetting the ESP32-S3 on open where possible
                    ser.rts = False
                    ser.open()
                    return ser
                except serial.SerialException:
                    pass
            time.sleep(1)

    def reconnect(self, err):
        self.add_line(f"[serial lost ({err}); waiting for the board to come back]")
        try:
            self.ser.close()
        except Exception:
            pass
        self.ready.clear()
        self.saw_rom = False
        self.ser = self.open_port()
        self.opened = time.time()
        self.waiting_frame = False
        self.add_line(f"[reconnected on {self.ser.port}]")

    def send(self, text):
        text = text.strip()
        if not text:
            return
        if not self.ready.wait(15):
            self.add_line(f"[board not ready, dropped: {text}]")
            return
        try:
            with self.wlock:
                self.ser.write((text + "\n").encode())
        except (serial.SerialException, OSError) as e:
            self.add_line(f"[send failed: {e}]")
            return
        if text != "f":
            self.add_line(f"> {text}")

    def add_line(self, text):
        with self.llock:
            self.lines.append((len(self.lines), text))
        self.logf.write(f"{time.strftime('%H:%M:%S')} {text}\n")
        m = re.match(r"Learned class (\d) \((\d)/", text)
        if m and self.frame is not None:
            shutil.copy(os.path.join(SNAP_DIR, "latest.jpg"),
                        os.path.join(SNAP_DIR, "teach", f"class{m[1]}_{m[2]}_{time.strftime('%H%M%S')}.jpg"))
        if "Camera is off" in text or "Bench camera OFF" in text or "System OFF" in text:
            self.camera_off = True
        if "System ON" in text or "Background captured" in text or "Bench camera ON" in text:
            self.camera_off = False
        if text.startswith("ESP-ROM") or text.startswith("entry 0x"):
            self.saw_rom = True       # board is rebooting
            self.ready.clear()
        if text.startswith("Commands ("):
            self.ready.set()          # setup() finished

    def wait_boot(self):
        while not self.ready.is_set():
            quiet = time.time() - self.opened > 3 and not self.saw_rom
            if quiet or time.time() - self.opened > 15:
                self.ready.set()
                break
            time.sleep(0.1)
        self.add_line("[bridge: board ready]")
        if self.bench:
            self.send("o1")  # bench camera: camera on without switch or belt

    def reader(self):
        parser = StreamParser()
        pending = ""
        while True:
            try:
                data = self.ser.read(self.ser.in_waiting or 1)
            except (serial.SerialException, OSError) as e:
                self.reconnect(e)
                parser, pending = StreamParser(), ""
                continue
            for kind, payload in parser.feed(data):
                if kind == "bad":
                    self.bad_frames += 1
                    self.waiting_frame = False
                    continue
                if kind == "frame":
                    tmp = os.path.join(SNAP_DIR, "latest.tmp")
                    with open(tmp, "wb") as f:
                        f.write(payload)
                    os.replace(tmp, os.path.join(SNAP_DIR, "latest.jpg"))
                    with self.frame_cv:
                        self.frame = payload
                        self.frame_id += 1
                        self.frame_time = time.time()
                        self.frame_cv.notify_all()
                    self.waiting_frame = False
                    self.camera_off = False
                else:
                    pending += payload.decode(errors="replace")
                    *done, pending = pending.split("\n")
                    for t in done:
                        t = t.rstrip("\r")
                        if t.strip() and t.isascii() and t.isprintable():  # drop stray binary
                            # The "f" poll leaves "Camera is off" lines; show only the first
                            if "Camera is off" in t and self.camera_off:
                                continue
                            self.add_line(t)

    def poller(self):
        self.wait_boot()
        while True:
            if not self.ready.is_set():   # board rebooted: wait for it again
                self.opened = time.time()
                self.wait_boot()
            now = time.time()
            gap = 2.0 if self.camera_off else self.interval
            if self.waiting_frame and now - self.last_f < 1.5:
                gap = max(gap, 0.05)
            elif self.live and now - self.last_f >= gap:
                self.waiting_frame = True
                self.last_f = now
                self.send("f")
            time.sleep(0.03)

    def status(self):
        age = time.time() - self.frame_time if self.frame_time else None
        cam = "camera OFF (flip the switch on)" if self.camera_off else "camera on"
        fr = f"last frame {age:.1f}s ago" if age is not None else "no frame yet"
        return f"{cam} | {fr} | live {'on' if self.live else 'paused'} | damaged frames dropped: {self.bad_frames}"


def make_handler(br):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, ctype, body):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path, _, q = self.path.partition("?")
            if path == "/":
                self._send(200, "text/html; charset=utf-8", PAGE.encode())
            elif path == "/frame.jpg":
                if br.frame is None:
                    self._send(404, "text/plain", b"no frame yet")
                else:
                    self._send(200, "image/jpeg", br.frame)
            elif path == "/log":
                since = int(dict(p.split("=") for p in q.split("&") if "=" in p).get("since", 0))
                with br.llock:
                    out = [t for i, t in br.lines[since:]]
                    nxt = len(br.lines)
                self._send(200, "application/json",
                           json.dumps({"lines": out, "next": nxt, "status": br.status()}).encode())
            elif path == "/live":
                br.live = "on=1" in q
                self._send(200, "text/plain", b"ok")
            elif path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frm")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                last = -1
                try:
                    while True:
                        with br.frame_cv:
                            br.frame_cv.wait_for(lambda: br.frame_id != last, timeout=5)
                            last, jpg = br.frame_id, br.frame
                        if jpg is None:
                            continue
                        self.wfile.write(b"--frm\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self._send(404, "text/plain", b"not found")

        def do_POST(self):
            if self.path == "/cmd":
                n = int(self.headers.get("Content-Length", 0))
                br.send(self.rfile.read(n).decode(errors="replace"))
                self._send(200, "text/plain", b"ok")
            else:
                self._send(404, "text/plain", b"not found")

    return H


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", default="auto", help="serial port, or auto (find the vision board by MAC)")
    ap.add_argument("--http", type=int, default=8790)
    ap.add_argument("--fps", type=float, default=5, help="snapshots per second; 0 = only on request")
    ap.add_argument("--bench", action="store_true", help="turn on the bench camera (o) after every boot")
    a = ap.parse_args()
    br = Bridge(a.port, a.fps, a.bench)
    threading.Thread(target=br.reader, daemon=True).start()
    threading.Thread(target=br.poller, daemon=True).start()
    srv = ThreadingHTTPServer(("127.0.0.1", a.http), make_handler(br))
    srv.daemon_threads = True
    print(f"Live view on http://localhost:{a.http}/  (Ctrl+C to stop)", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
