"""Loopback web interface for the lab arm. Uses only the Python standard library."""
import argparse
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import re
import secrets
import subprocess
import sys
import threading
import time
import webbrowser

ROOT = Path(__file__).resolve().parent
LEASE_SECONDS = 4.0
STALE_SECONDS = 1.0
ACK_SECONDS = 1.0


def manual_command(data, sample):
    op = data.get("op")
    if op == "enable" and data.get("on") is True:
        return "enable 1"
    if op == "out":
        port, on = data.get("port"), data.get("on")
        if (type(port) is not int or not 0 <= port < 16 or type(on) is not bool
                or not sample.get("io_ready")):
            raise ValueError("输出模块未就绪或通道无效。")
        return f"out {port} {int(on)}"
    if op not in ("jog", "joint"):
        raise ValueError("无效操作。")
    if not sample.get("enabled") or sample.get("phase") != "idle":
        raise ValueError("请在伺服已使能且运动空闲后操作。")

    speed = data.get("speed", 50)
    if type(speed) is not int or speed not in (25, 50, 75, 100):
        raise ValueError("请选择 25%、50%、75% 或 100% 速度档。")
    if "step_mm" in data and (op != "jog" or "speed" in data):
        raise ValueError("单步距离只适用于末端点动，请单独指定。")
    axis = data.get("axis")
    if op == "jog":
        sign = data.get("sign")
        if axis not in ("x", "y", "z") or type(sign) is not int or sign not in (-1, 1):
            raise ValueError("点动方向无效。")
        if "step_mm" in data:
            step = data["step_mm"]
            if type(step) not in (int, float) or not 0.1 <= step <= 20:
                raise ValueError("点动距离须在 0.1 至 20 mm 之间。")
            return f"jog-mm {axis} {sign:+d} {step:.15g}"
        return f"jog {axis} {sign:+d} {speed}"

    angle = data.get("degrees")
    if (type(axis) is not int or not 1 <= axis <= 6 or type(angle) not in (int, float)
            or not math.isfinite(angle) or not angle):
        raise ValueError("请输入有效轴号和非零相对角度。")
    return f"joint {axis} {angle:.17g} {speed}"


class Panel:
    def __init__(self, hardware):
        self.hardware = hardware
        self.lock = threading.RLock()
        self.process = None
        self.owner = None
        self.closing = False
        self.active_time = self.sample_time = 0.0
        self.connected_at = 0.0
        self.command_epoch = 0
        self.command_id = 0
        self.pending = {}
        self.sample = None
        self.events = deque(maxlen=40)
        self.event_id = 0
        self.finished = threading.Event()
        self.watchdog = threading.Thread(target=self.watch, daemon=True)
        self.watchdog.start()

    def note(self, message, level="info"):
        self.event_id += 1
        self.events.append({"id": self.event_id, "time": datetime.now().strftime("%H:%M:%S"),
                            "text": str(message)[:500], "level": level})

    def connect(self, client):
        if self.process:
            if self.owner == client and not self.closing:
                return
            raise ValueError("控制器正在使用或正在断开。")
        binary = ROOT / ("panel_sim.exe" if os.name == "nt" else "panel_engine")
        if not binary.is_file():
            raise ValueError("缺少控制程序，请先运行对应平台的构建脚本。")
        command = [str(binary), "--hardware" if self.hardware else "--simulate"]
        if self.hardware and os.geteuid() != 0:
            command = ["sudo", "-n", "--"] + command
        process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                   stderr=subprocess.PIPE, encoding="utf-8", errors="replace",
                                   bufsize=1, cwd=ROOT)
        self.process, self.owner = process, client
        self.sample = None
        self.sample_time = 0.0
        self.pending.clear()
        self.active_time = time.monotonic()
        self.connected_at = self.active_time
        self.command_epoch += 1
        self.closing = False
        self.note("连接实机控制器" if self.hardware else "连接本地模拟器")
        threading.Thread(target=self.read_stream, args=(process, False), daemon=True).start()
        threading.Thread(target=self.read_stream, args=(process, True), daemon=True).start()

    def read_stream(self, proc, error):
        stream = proc.stderr if error else proc.stdout
        try:
            for line in stream:
                line = line.strip()
                if not line:
                    continue
                with self.lock:
                    if proc is not self.process:
                        break
                    if error:
                        self.note(line, "warning")
                        continue
                    try:
                        record = json.loads(line)
                        self.native_message(record)
                    except (ValueError, KeyError, TypeError):
                        self.note("控制程序状态消息无效。", "error")
                        self.disconnect("状态通信异常")
        finally:
            stream.close()
            if not error:
                with self.lock:
                    if self.process is proc and not self.closing:
                        self.disconnect("控制程序已结束")
                code = proc.wait()
                with self.lock:
                    if self.process is proc:
                        self.process = self.owner = self.sample = None
                        self.sample_time = 0.0
                        self.pending.clear()
                        self.closing = False
                        self.note("控制器已断开" if not code else f"控制程序退出，返回码 {code}。请检查上一条诊断。", "error" if code else "info")

    def disconnect(self, reason):
        if not self.process or self.closing:
            return
        self.closing = True
        self.note(reason)
        try:
            self.process.stdin.write("quit\n")
            self.process.stdin.flush()
        except (BrokenPipeError, OSError, ValueError):
            pass
        try:
            self.process.stdin.close()
        except OSError:
            pass

    def expire_owner(self, now):
        if self.process and now - self.active_time >= LEASE_SECONDS:
            self.disconnect("操作页面失联，控制器正在退出并清零输出。")

    def watch(self):
        while not self.finished.wait(.25):
            with self.lock:
                now = time.monotonic()
                self.expire_owner(now)
                if self.process and self.sample_time and now - self.sample_time > 2.0:
                    self.disconnect("反馈中断，正在关闭控制器。")
                elif self.process and not self.sample_time and now - self.connected_at > 30:
                    self.disconnect("控制器在 30 秒内未返回首帧。")
                elif self.pending and now - next(iter(self.pending.values())) >= ACK_SECONDS:
                    self.disconnect("控制器未确认命令，正在关闭控制器。")

    def snapshot(self, client):
        with self.lock:
            now = time.monotonic()
            self.expire_owner(now)
            if self.process and client == self.owner and not self.closing:
                self.active_time = now
            age = now - self.sample_time if self.sample_time else None
            return {"mode": "hardware" if self.hardware else "simulate",
                    "connected": self.process is not None, "closing": self.closing,
                    "owner": self.owner == client, "fresh": age is not None and age < STALE_SECONDS,
                    "age_ms": round(age * 1000) if age is not None else None,
                    "command_epoch": self.command_epoch, "sample": self.sample, "events": list(self.events)}

    def native_message(self, record):
        self.expire_owner(time.monotonic())
        kind = record["type"]
        if kind == "event":
            level = record.get("level", "info")
            self.note(record["text"], level)
        elif kind == "ack":
            identifier, accepted = record["id"], record["ok"]
            if type(identifier) is not int or identifier not in self.pending or type(accepted) is not bool:
                raise ValueError("无效的命令确认。")
            del self.pending[identifier]
        elif kind == "state":
            self.sample = record
            self.sample_time = time.monotonic()

    def send(self, command):
        if (self.sample or {}).get("command_ack") is True:
            self.command_id += 1
            self.pending[self.command_id] = time.monotonic()
            command = f"cmd {self.command_id} {command}"
        try:
            self.process.stdin.write(command + "\n")
            self.process.stdin.flush()
        except (OSError, ValueError) as exc:
            self.disconnect("控制通道已关闭")
            raise ValueError("控制通道已关闭。") from exc

    def action(self, client, data):
        op = data.get("op")
        with self.lock:
            now = time.monotonic()
            self.expire_owner(now)
            if op == "connect":
                self.connect(client)
                return
            if not self.process or self.owner != client:
                raise ValueError("此页面尚未取得控制权。")
            if op == "disconnect":
                self.disconnect("操作员断开连接")
                return
            if self.closing:
                raise ValueError("控制器正在断开。")
            self.active_time = now
            if op in ("stop", "clear"):
                self.command_epoch += 1
                self.send(op)
                return
            if op == "enable" and data.get("on") is False:
                self.command_epoch += 1
                self.send("enable 0")
                return
            if "command_epoch" in data and data["command_epoch"] != self.command_epoch:
                raise ValueError("控制状态已改变，请按当前页面重新操作。")
            if not self.sample_time or now - self.sample_time >= STALE_SECONDS:
                raise ValueError("等待新鲜的控制器反馈。")
            self.send(manual_command(data, self.sample))

    def close(self):
        self.finished.set()
        with self.lock:
            self.disconnect("服务关闭")
            proc = self.process
        if proc:
            proc.wait()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def respond(self, status, body, mime="application/json; charset=utf-8"):
        if not isinstance(body, bytes):
            body = json.dumps(body, ensure_ascii=False, allow_nan=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", "default-src 'self'; object-src 'none'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (OSError, ConnectionError):
            pass

    def allowed(self):
        port = self.server.server_port
        host = self.headers.get("Host", "")
        return host in (f"127.0.0.1:{port}", f"localhost:{port}") and self.headers.get("Origin", "http://"+host) == "http://"+host

    def client(self):
        client = self.headers.get("X-Panel-Client", "")
        if self.allowed() and re.fullmatch(r"[a-zA-Z0-9-]{16,64}",client) and secrets.compare_digest(self.headers.get("X-Panel-Key",""),self.server.key):
            return client
        self.respond(403, {"error":"无效的操作页面。请从本机地址重新打开。"})
        return None

    def do_GET(self):
        if not self.allowed():
            return self.respond(403, {"error":"仅允许本机访问。"})
        if self.path == "/api/state":
            client = self.client()
            if client:
                self.respond(200, self.server.panel.snapshot(client))
            return
        assets = {"/": ("index.html", "text/html"), "/panel.css": ("panel.css", "text/css"),
                  "/panel.js": ("panel.js", "text/javascript"),
                  "/robot_view.js": ("robot_view.js", "text/javascript"),
                  "/dh-reference.jpg": ("dh-reference.jpg", "image/jpeg")}
        if self.path not in assets:
            return self.respond(404, {})
        name,mime = assets[self.path]
        content = (ROOT/name).read_bytes()
        if self.path == "/":
            content = content.replace(b"__PANEL_KEY__",self.server.key.encode())
        self.respond(200, content, mime+"; charset=utf-8" if mime.startswith("text/") else mime)

    def do_POST(self):
        if self.path != "/api/action":
            return self.respond(404,{})
        client = self.client()
        if not client:
            return
        try:
            n = int(self.headers.get("Content-Length","0"))
            if not 0 < n <= 1024 or self.headers.get_content_type() != "application/json":
                raise ValueError("请求格式无效。")
            data = json.loads(self.rfile.read(n))
            if not isinstance(data,dict):
                raise ValueError("无效命令。")
            self.server.panel.action(client,data)
        except (ValueError, TypeError, OSError, OverflowError) as exc:
            return self.respond(400,{"error":str(exc)})
        self.respond(200,{"ok":True})


def main():
    parser=argparse.ArgumentParser(description="六轴机器人操作台")
    parser.add_argument("--hardware", action="store_true", help="使用 Linux EtherCAT 总线")
    parser.add_argument("--port",type=int,default=8765)
    parser.add_argument("--open",action="store_true",help="启动默认浏览器")
    args=parser.parse_args()
    if args.hardware and sys.platform != "linux":
        parser.error("实机模式须在 Linux 工控机运行。")
    if not 0 < args.port <= 65535:
        parser.error("端口范围为 1 至 65535。")
    try:
        server=ThreadingHTTPServer(("127.0.0.1",args.port),Handler)
    except OSError as exc:
        parser.exit(1,f"操作台端口不可用：{exc}\n")
    server.key=secrets.token_urlsafe(32)
    server.panel=Panel(args.hardware)
    url=f"http://127.0.0.1:{server.server_port}/"
    print(("实机" if args.hardware else "本地模拟") + "操作台  " + url,flush=True)
    if args.open:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        server.panel.close()


if __name__ == "__main__":
    main()
