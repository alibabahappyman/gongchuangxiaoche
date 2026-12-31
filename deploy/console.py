"""One local launcher for the USB, LAN and WiFi tools."""
import argparse
import json
import os
import threading
import time
from http.client import HTTPConnection
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import direct_camera as camera
import wifi_bridge

ROOT = Path(__file__).resolve().parent.parent
LOCAL = '127.0.0.1'
ORIGIN = 'http://127.0.0.1:18095'


class Links:
    def __init__(self):
        self.lock = threading.Lock()
        self.target = None
        self.children = {}
        self.retry = {}

    def change(self, address):
        target = camera.endpoint('2', address) if address else None
        with self.lock:
            if target != self.target:
                self.stop(18179)
            self.target = target
            self.retry.pop(18179, None)
        self.update()

    def stop(self, port):
        child = self.children.pop(port, None)
        if child and child.poll() is None:
            child.terminate()
            child.wait()

    def update(self):
        with self.lock:
            wanted = {}
            if camera.usb_available():
                wanted[18178] = camera.USB
            if self.target:
                host, port = self.target
                wanted[port] = host
            for port, child in list(self.children.items()):
                if child.poll() is not None:
                    self.stop(port)
                    self.retry[port] = time.monotonic() + 5
                elif wanted.get(port) != child.robot_host:
                    self.stop(port)
            for port, host in wanted.items():
                if port not in self.children and time.monotonic() >= self.retry.get(port, 0):
                    child = camera.forward(host, port)
                    child.robot_host = host
                    self.children[port] = child


class Panel(BaseHTTPRequestHandler):
    def reply(self, status, body, mime='text/plain'):
        self.send_response(status)
        self.send_header('Content-Type', mime+'; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Security-Policy', "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self'; frame-ancestors https://8.217.153.127 file: http://localhost:* http://127.0.0.1:*; form-action 'none'; base-uri 'none'")
        self.end_headers()
        self.wfile.write(body.encode())

    def do_GET(self):
        if self.headers.get('Host') != ORIGIN[7:] or self.path != '/':
            return self.reply(404, '')
        target = self.server.links.target
        page = Path(__file__).with_name('lan.html').read_text('utf-8-sig')
        self.reply(200, page.replace('__ACTIVE_IP__', target[0] if target else ''), 'text/html')

    def do_POST(self):
        h = self.headers
        if (self.path != '/lan' or h.get('Host') != ORIGIN[7:] or
                h.get('Origin') != ORIGIN or h.get('Content-Type') != 'application/json'
                or h.get('X-Robot-LAN') != '1'):
            return self.reply(403, '仅允许本机面板操作')
        try:
            size = int(h.get('Content-Length', '0'))
            if not 0 < size <= 128:
                raise ValueError()
            req = json.loads(self.rfile.read(size))
            if req == {'action':'discover'}:
                host = wifi_bridge.discover()
                return self.reply(200,host) if host else self.reply(503,wifi_bridge.NOT_FOUND)
            ip = req['ip']
            if not isinstance(ip, str):
                raise ValueError()
            self.server.links.change(ip)
        except (ValueError, TypeError, KeyError):
            return self.reply(400, '请输入 Nano 的局域网 IPv4 地址')
        self.reply(200, '正在尝试连接，请查看上方状态。' if ip else '已停止局域网转发。')

    def log_message(self, *args):
        pass


def existing(port, marker):
    conn = HTTPConnection(LOCAL, port, timeout=2)
    try:
        conn.request('GET', '/')
        return marker in conn.getresponse().read(100000)
    except OSError:
        return False
    finally:
        conn.close()


CONSOLE = 'http://127.0.0.1:18096'


class Dashboard(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.headers.get('Host') == CONSOLE[7:] and self.path == '/':
            body = (ROOT/'stm32-debug-console-v2.html').read_bytes()
            self.send_response(200)
            self.send_header('Content-Type','text/html; charset=utf-8')
            self.send_header('Content-Length',str(len(body)))
            self.send_header('Cache-Control','no-store')
            self.send_header('X-Frame-Options','DENY')
            self.end_headers()
            self.wfile.write(body)
            return
        self.send_error(404)


class ConsoleServer(ThreadingHTTPServer):
    allow_reuse_address = False
    def server_bind(self):
        import socket
        if hasattr(socket, 'SO_EXCLUSIVEADDRUSE'):
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--lan', help='Nano WiFi IPv4')
    parser.add_argument('--no-open', action='store_true', help='Keep the current browser tab')
    args = parser.parse_args()
    page = CONSOLE+'/'
    links = Links()
    if args.lan:
        links.target = camera.endpoint('2',args.lan)
    servers = []
    try:
        reuse_links = False
        for port, handler, marker in [(18096, Dashboard, b'STM32'), (18095, Panel, b'X-Robot-LAN'), (18094, wifi_bridge.Handler, b'X-Robot-Wifi')]:
            try:
                server = ConsoleServer((LOCAL, port), handler)
            except OSError:
                if not existing(port, marker):
                    print(f'本机端口 {port} 已占用，请关闭冲突程序再试。')
                    return 1
                if port == 18095:
                    reuse_links = True
                if port == 18096:
                    if not args.no_open:
                        os.startfile(page)
                    return 0
                continue
            server.links = links
            servers.append(server)
            threading.Thread(target=server.serve_forever, daemon=True).start()
        print('调试台已启动，请保持此窗口打开。按 Ctrl+C 退出。')
        print('04 视觉调试可选自动连接或填写局域网 IP，08 系统设置可管理热点。')
        if not args.no_open:
            os.startfile(page)
        while True:
            if not reuse_links:
                links.update()
            time.sleep(1)
    except KeyboardInterrupt:
        return 0
    finally:
        for server in servers:
            server.shutdown()
            server.server_close()
        for port in list(links.children):
            links.stop(port)


if __name__ == '__main__':
    raise SystemExit(main())
