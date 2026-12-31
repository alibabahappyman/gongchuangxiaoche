"""Local-only WiFi panel for the USB-connected robot."""
import json
import ssl
import socket
import ipaddress
from http.client import HTTPSConnection, HTTPException
import team_admin
import subprocess
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock

HOST = '127.0.0.1:18094'
PUBLIC = 'https://8.217.153.127'
PANEL = Path(__file__).with_name('wifi_panel.html')
lock = Lock()


CERT = PANEL.with_name('nano-wifi.crt')


class PinnedNano(HTTPSConnection):
    def connect(self):
        sock = socket.create_connection((self.host,self.port),self.timeout)
        try:
            self.sock = self._context.wrap_socket(sock,server_hostname='nano-wifi.local')
            self.sock.settimeout(20)
        except Exception:
            sock.close()
            raise


def lan_ip(host):
    ip = ipaddress.IPv4Address(host)
    if not any(ip in ipaddress.ip_network(n) for n in (
            '192.168.0.0/16', '172.16.0.0/12', '10.0.0.0/8')):
        raise ValueError()
    return ip


def nano_context():
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    ctx.load_verify_locations(cafile=str(CERT))
    return ctx


def discover():
    # Ask for this robot alone. Never send credentials during discovery.
    try:
        records = socket.getaddrinfo('jetson-desktop.local', 18443,
                                     socket.AF_INET, socket.SOCK_STREAM)
        ctx = nano_context()
    except OSError:
        return None
    for host in list(dict.fromkeys(r[4][0] for r in records if r[4][0] != '192.168.55.1'))[:3]:
        try:
            conn = PinnedNano(str(lan_ip(host)), 18443, context=ctx, timeout=4)
            try:
                conn.connect()
                return host
            finally:
                conn.close()
        except (ValueError, OSError, HTTPException):
            continue
    return None


NOT_FOUND = '未找到可验证的 Nano。请确认双方连同一热点且允许设备互访，或从手机热点列表查 IP 手填。'


def detect_local():
    for host in ('192.168.55.1', '192.168.77.1'):
        try:
            conn = PinnedNano(host,18443,context=nano_context(),timeout=1.2)
            try:
                conn.connect()
                return host
            finally:
                conn.close()
        except (OSError,HTTPException):
            continue
    return discover()


def direct(handler, req):
    host = handler.headers.get('X-Nano-IP','')
    try:
        ip = None if host == 'public' and handler.path == '/wifi' else lan_ip(host)
    except ValueError:
        return handler.send(400,'请填写 Nano 的局域网 IPv4 地址')
    if ip and not CERT.is_file():
        return handler.send(503,'缺少车端公开证书 nano-wifi.crt，请联系视觉负责人')
    route = req.get('action')
    route = route if route in ('login','logout') else 'wifi'
    try:
        if ip is None:
            conn = HTTPSConnection(PUBLIC[8:],443,timeout=20)
        else:
            conn = PinnedNano(str(ip),18443,context=nano_context(),timeout=4)
        try:
            headers = {k:handler.headers.get(k,'') for k in ('X-Client-ID','X-Camera-Key')}
            headers['Content-Type']='application/json'
            if str(ip) == '192.168.77.1':
                headers['Origin'] = 'https://192.168.77.1:18443'
            conn.request('POST','/camera/'+route+'/front',json.dumps(req,ensure_ascii=False).encode(),headers)
            response = conn.getresponse()
            result = json.loads(response.read())
            return handler.send(response.status,result.get('message',''),result.get('data',result))
        finally:
            conn.close()
    except ssl.SSLError:
        if ip is None:
            return handler.send(502,'公网 HTTPS 证书校验失败')
        return handler.send(502,'Nano 证书未通过校验，请核对车端证书和系统时间')
    except (OSError,HTTPException,ValueError):
        if ip is None:
            return handler.send(503,'无法连接公网配网服务，请检查电脑网络和 Nano 中转')
        if str(ip) == '192.168.77.1':
            return handler.send(503,'请在电脑 Wi-Fi 中连接 Nano-Setup，保持连接后重试，或用 USB 直连')
        return handler.send(503,'无法连接 Nano 配网服务，请检查 USB 网卡或局域网 IP 和车端服务')


class Handler(BaseHTTPRequestHandler):
    def from_console(self):
        return (self.path == '/team-wifi' and self.headers.get('Host') == HOST
                and self.headers.get('Origin') == PUBLIC)

    def do_OPTIONS(self):
        if not self.from_console() or self.headers.get('Access-Control-Request-Method') != 'POST':
            return self.send_error(403)
        self.send_response(204)
        self.send_header('Access-Control-Allow-Origin',PUBLIC)
        self.send_header('Access-Control-Allow-Methods','POST')
        self.send_header('Access-Control-Allow-Headers','Content-Type,X-Robot-Wifi,X-Nano-IP,X-Client-ID,X-Camera-Key')
        self.send_header('Access-Control-Allow-Private-Network','true')
        self.end_headers()

    def send(self, code, message, data=None, html=False):
        payload = PANEL.read_bytes() if html else json.dumps(
            dict(code=code,message=message,data=data)).encode()
        self.send_response(code)
        if self.from_console():
            self.send_header('Access-Control-Allow-Origin',PUBLIC)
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
        local = self.path == '/wifi' and self.headers.get('Host') == HOST and self.headers.get('Origin') == 'http://'+HOST
        if (not (local or self.from_console()) or
            self.headers.get('X-Robot-Wifi') != '1' or
            self.headers.get('Content-Type') != 'application/json'):
            return self.send(403,'仅允许本机管理页面访问')
        try:
            size = int(self.headers.get('Content-Length','0'))
            if not 0 < size <= 4096:
                raise ValueError()
            body = self.rfile.read(size)
            req = json.loads(body)
            if not isinstance(req,dict):
                raise ValueError()
        except ValueError:
            return self.send(400,'参数错误')
        if req.get('action') == 'ready':
            return self.send(200,'success',{'ready':True})
        if req.get('action') in ('discover','detect'):
            host = discover() if req['action']=='discover' else detect_local()
            return self.send(200,'success',{'ip':host}) if host else self.send(503,NOT_FOUND)
        # Cross-origin calls must never fall through to the local SSH administrator.
        if not local and (not self.headers.get('X-Camera-Key') or not self.headers.get('X-Nano-IP') or req.get('action') in ('team','vision')):
            return self.send(403,'仅允许团队直连配网')
        if self.headers.get('X-Nano-IP'):
            return direct(self,req)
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
