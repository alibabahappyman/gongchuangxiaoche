"""Local-only WiFi panel for the USB-connected robot."""
import json
import team_admin
import subprocess
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock

HOST = '127.0.0.1:18094'
PANEL = Path(__file__).with_name('wifi_panel.html')
lock = Lock()


class Handler(BaseHTTPRequestHandler):
    def send(self, code, message, data=None, html=False):
        payload = PANEL.read_bytes() if html else json.dumps(
            dict(code=code,message=message,data=data)).encode()
        self.send_response(code)
        self.send_header('Content-Type', ('text/html' if html else 'application/json')+'; charset=utf-8')
        self.send_header('Content-Length', str(len(payload)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options','nosniff')
        self.send_header('Content-Security-Policy', "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self'; frame-ancestors https://8.217.153.127 file: http://localhost:* http://127.0.0.1:*; form-action 'none'; base-uri 'none'")
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self):
        if self.path != '/' or self.headers.get('Host') != HOST:
            return self.send(404,'地址无效')
        self.send(200,'success',html=True)

    def do_POST(self):
        if (self.path != '/wifi' or self.headers.get('Host') != HOST or
            self.headers.get('Origin') != 'http://'+HOST or
            self.headers.get('X-Robot-Wifi') != '1' or
            self.headers.get('Content-Type') != 'application/json'):
            return self.send(403,'仅允许本机管理页面访问')
        try:
            size = int(self.headers.get('Content-Length','0'))
            if not 0 < size <= 4096:
                raise ValueError()
            body = self.rfile.read(size)
            if not isinstance(json.loads(body),dict):
                raise ValueError()
        except ValueError:
            return self.send(400,'参数错误')
        try:
            with lock:
                req = json.loads(body)
                if req.get('action') == 'vision':
                    return self.send(403,'请到视觉调试页申请控制权并切换模式')
                commit = None
                if req.get('action') == 'team':
                    commit = team_admin.prepare(req)
                    body = json.dumps(req).encode()
                result = subprocess.run(['ssh.exe','-T','-o','StrictHostKeyChecking=yes',
                    '-o','BatchMode=yes','-o','ConnectTimeout=4','jetson@192.168.55.1',
                    'sudo -n /usr/bin/python3 -I /usr/local/lib/yyb_wifi.py'],
                    input=body,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,timeout=16,
                    creationflags=subprocess.CREATE_NO_WINDOW,check=True)
                reply = json.loads(result.stdout)
                if commit and reply['code'] == 200:
                    commit()
            self.send(reply['code'],reply['message'],reply['data'])
        except (OSError,ValueError,KeyError,subprocess.SubprocessError):
            self.send(503,'无法连接 Nano，请检查 USB 数据线和 SSH 连接')

    def log_message(self,*args):
        pass


if __name__=='__main__':
    ThreadingHTTPServer(('127.0.0.1',18094),Handler).serve_forever()
