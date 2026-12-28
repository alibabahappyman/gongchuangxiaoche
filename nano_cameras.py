"""Camera bench only. Run separately from the competition process."""
import argparse
from camera_team import Team
from camera_accounts import Accounts
import sqlite3
import json
import os
import secrets
import struct
import sys
import threading
import time
import subprocess
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from socketserver import ThreadingMixIn
import cv2

ROOT = Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'nano_web_vision'))
from cameras import Camera, MODES, PROFILES
from recognize import target_options, COLORS

lock = threading.Lock()
def vision_mode():
    if not managed or Path('/run/yyb-debug-ready').exists():
        return 'debug'
    import socket
    try:
        with socket.create_connection(('127.0.0.1',8000),timeout=.2):
            return 'match'
    except OSError:
        return 'off'


def switch_vision(opts):
    target = opts.get('target')
    if not managed or target not in ('debug','match') or opts.get('stationary') is not True:
        raise ValueError('请先确认小车静止且没有任务运行')
    if any(c.active for c in cams.values()):
        raise ValueError('请先关闭全部调试相机，等待释放后再切换')
    try:
        result = subprocess.run(['sudo','-n','/usr/bin/python3','-I','/usr/local/lib/yyb_wifi.py'],
                                input=json.dumps(dict(action='vision',target=target,stationary=True)).encode(),
                                stdout=subprocess.PIPE,timeout=22,check=True)
        response = json.loads(result.stdout)
    except (OSError,subprocess.SubprocessError,ValueError):
        raise ValueError('切换未确认，请刷新查看当前模式')
    if response['code'] != 200:
        raise ValueError(response['message'])
    return response['data']['message']


_sample = {}
_cpu = None
_next_sample = 0


def telemetry():
    global _sample, _cpu, _next_sample
    now = time.monotonic()
    if args.demo or now < _next_sample:
        return _sample
    _next_sample = now + 2
    values = {}
    def read(path):
        try:
            return Path(path).read_text().strip()
        except OSError:
            return ''
    try:
        ticks = list(map(int,read('/proc/stat').splitlines()[0].split()[1:9]))
        total, idle = sum(ticks), sum(ticks[3:5])
        if _cpu and total > _cpu[0]:
            values['cpu'] = round(100*(1-(idle-_cpu[1])/(total-_cpu[0])))
        _cpu = total, idle
    except (ValueError, IndexError):
        pass
    try:
        mem = {line.split(':')[0]:int(line.split()[1]) for line in
               read('/proc/meminfo').splitlines() if line.startswith(('MemTotal:', 'MemAvailable:'))}
        values['ram'] = '{:.1f} / {:.1f}'.format((mem['MemTotal']-mem['MemAvailable'])/1048576,
                                                   mem['MemTotal']/1048576)
    except (ValueError, KeyError, IndexError):
        pass
    for node in ('gpu.0','57000000.gpu','platform/host1x/57000000.gpu'):
        load = read('/sys/devices/'+node+'/load')
        if load.isdigit() and int(load)<=1000:
            values['gpu'] = round(int(load)/10,1)
            break
    for zone in Path('/sys/class/thermal').glob('thermal_zone*'):
        temp = read(zone/'temp')
        if read(zone/'type').lower().startswith('cpu') and temp.isdigit():
            values['temp'] = round(int(temp)/1000,1)
            break
    _sample = values
    return values


def page():
    source = ROOT/'stm32-debug-console-v2.html'
    if not source.is_file():
        source = ROOT/'stm32-debug-console.html'
    html = source.read_text(encoding='utf-8-sig')
    header = html.split('<body>',1)[0].replace('STM32 分区调试台','小车视觉系统')
    panel = html.split('id="nano-view">',1)[1].split('<!-- nano-end -->',1)[0]
    script = html.split('<script id="nano-script">',1)[1].split('</script>',1)[0] + '</script></body></html>'
    return (header+'<body><main class="wrap"><section class="view on" id="nano-view">'
            +panel+'</main><script>'+script).encode()


class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def reply(self, data, code=200):
        html = isinstance(data,bytes)
        body = data if html else json.dumps(data).encode()
        self.send_response(code)
        self.send_header('Content-Type','text/html; charset=utf-8' if html else 'application/json')
        self.send_header('Content-Length',str(len(body)))
        self.send_header('Cache-Control','no-store')
        if args.embed_local or self.headers.get('Host') in ('127.0.0.1:{}'.format(args.port), '127.0.0.1:18178', '127.0.0.1:18179'):
            self.send_header('Content-Security-Policy', "frame-ancestors https://8.217.153.127 file: http://127.0.0.1:* http://localhost:*")
        else:
            self.send_header('X-Frame-Options','DENY')
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.split('?')[0] in ('/','/stm32-debug-console.html'):
            return self.reply(page())
        self.reply({},404)

    def stream(self,cam,marked,supplied):
        self.connection.settimeout(5)
        self.send_response(200)
        self.send_header('Content-Type','application/octet-stream')
        self.send_header('Connection','close')
        self.send_header('Cache-Control','no-store, no-transform')
        self.send_header('X-Accel-Buffering','no')
        self.end_headers()
        self.close_connection = True
        prev = None
        slow = self.headers.get('X-Preview-Fps') == '5'
        cam.subscribe(marked, 1)
        try:
            while True:
                with cam.cv:
                    cam.cv.wait_for(lambda: not cam.active or cam.jpeg.get(marked) is not prev,timeout=3)
                    data = cam.jpeg.get(marked)
                    if not cam.active or data is None or data is prev:
                        return
                with lock:
                    team.refresh()
                    if not self.identify(supplied):
                        return
                self.wfile.write(struct.pack('>I',len(data))+data)
                prev = data
                if slow:
                    time.sleep(.2)
        except OSError:
            pass
        finally:
            cam.subscribe(marked, -1)

    def identify(self, supplied):
        if accounts and supplied.startswith(b'session.'):
            return accounts.identify(team, supplied, self.headers.get('X-Client-ID',''))
        return team.identify(supplied)

    def account_request(self, supplied):
        self.close_connection = True
        client = self.headers.get('X-Client-ID','')
        if not accounts:
            return self.reply({'message':'该服务未配置账号，请使用访问码'},404)
        if not 24<=len(client)<=80 or not client.isalnum():
            return self.reply({},400)
        if self.path=='/camera/logout/front':
            with lock:
                accounts.logout(team,supplied,client)
            return self.reply({'ok':True})
        try:
            length = int(self.headers.get('Content-Length','0'))
            if not 0<length<=1024 or self.headers.get_content_type()!='application/json':
                return self.reply({},400)
            self.connection.settimeout(8)
            data = json.loads(self.rfile.read(length))
            if not isinstance(data,dict):
                return self.reply({},400)
            slot = accounts.authenticate(data.get('username'),data.get('password'))
            with lock:
                team.refresh()
                token = accounts.issue(team,slot,client)
            if token:
                return self.reply({'token':token})
            return self.reply({'message':'账号或密码错误，或成员已禁用'},403)
        except BlockingIOError:
            return self.reply({'message':'登录繁忙或尝试过多，请稍后重试'},429)
        except sqlite3.Error:
            return self.reply({'message':'账号库不可用，请使用访问码'},503)
        except (ValueError,TypeError,RecursionError):
            return self.reply({},400)

    def do_POST(self):
        supplied = self.headers.get('X-Camera-Key','').encode()
        if self.path in ('/camera/login/front','/camera/logout/front'):
            return self.account_request(supplied)
        with lock:
            team.refresh()
            identity = self.identify(supplied)
        if not identity:
            self.close_connection = True
            return self.reply({'message':'访问码错误'},403)
        parts = self.path.split('/')
        if len(parts)!=4 or parts[1]!='camera' or parts[3] not in cams:
            return self.reply({},404)
        action,name = parts[2:]
        cam = cams[name]
        if action=='check':
            return self.reply({'ok':True})
        if action in ('frame','marked'):
            kind = int(action=='marked')
            try:
                previous = int(self.headers.get('X-Frame-Seq','-1'))
            except ValueError:
                previous = -1
            cam.subscribe(kind, 1)
            try:
                with cam.cv:
                    cam.cv.wait_for(lambda: not cam.active or (kind in cam.jpeg and
                                    (cam.jpeg_seq[kind] > previous or (kind and cam.done))), timeout=2)
                    data = cam.jpeg.get(kind) if cam.active else None
                    seq = cam.jpeg_seq[kind]
            finally:
                cam.subscribe(kind, -1)
            if not data:
                return self.reply({}, 409)
            self.send_response(200)
            self.send_header('Content-Type','image/jpeg')
            self.send_header('Content-Length',str(len(data)))
            self.send_header('X-Frame-Seq',str(seq))
            self.send_header('Cache-Control','no-store')
            self.end_headers()
            self.wfile.write(data)
            return
        if action in ('stream','overlay'):
            return self.stream(cam,int(action=='overlay'),supplied)
        try:
            length = int(self.headers.get('Content-Length','0'))
            if not 0<=length<=1024:
                raise ValueError('请求过长')
            opts = json.loads(self.rfile.read(length) or b'{}')
            client = self.headers.get('X-Client-ID','')
            if not 24 <= len(client) <= 80 or not client.isalnum():
                raise ValueError('请刷新视觉网页')
            if action=='calibrate' and name=='down':
                import calibration
                if not isinstance(opts,dict) or not managed:
                    raise ValueError('请使用 Nano 调试服务')
                with lock:
                    team.refresh()
                    identity = self.identify(supplied)
                    if not identity:
                        return self.reply({'message':'登录已失效'},403)
                    access = team.control('status',identity,client)
                    editable = identity=='admin' and supplied.startswith(b'session.') and access['mine']
                    if vision_mode()!='debug':
                        raise ValueError('请先进入调试模式')
                    if opts.get('op','view')!='view':
                        if not editable:
                            return self.reply({'message':'仅持有控制权的视觉管理员可修改'},403)
                        result = calibration.run(cam,client,editable,opts)
                    else:
                        result = None
                if result is None:
                    result = calibration.run(cam,client,editable,opts)
                return self.reply(result)
            with lock:
                team.refresh()
                identity = self.identify(supplied)
                if not identity:
                    return self.reply({'message':'访问码已失效'},403)
                access = team.control(action,identity,client,opts.get('ticket'))
                if action in ('mode','open') and vision_mode() != 'debug':
                    raise ValueError('请先切换至调试模式')
                notice = ''
                if action in ('mode','open'):
                    if action=='open' and not cam.active and sum(c.active for c in cams.values())>=args.limit:
                        raise ValueError('已达相机上限，请先关闭一路')
                    mode = opts.get('mode','raw')
                    profile = opts.get('profile','fast')
                    if mode!='raw' and mode not in MODES[name] or profile not in PROFILES:
                        raise ValueError('相机模式无效')
                    target = dict(code=opts.get('code','').strip(),color=opts.get('color','red'),
                                  index=int(opts.get('index',1)),batch=int(opts.get('batch',1)))
                    if mode not in ('turn','find','claw'):
                        target['code']=''
                    if target['index'] not in (1,2,3) or target['batch'] not in (1,2) or target['color'] not in COLORS:
                        raise ValueError('目标参数无效')
                    target_options(**target)
                    if mode=='turn' and not target['code']:
                        raise ValueError('转盘顺序需要任务码')
                    policy = opts.get('policy', 'continuous' if mode in ('avoid','material','digits','qr') else 'single')
                    if policy not in ('continuous','single'):
                        raise ValueError('识别方式无效')
                    if mode in ('once','qr'):
                        policy = 'single' if mode=='once' else 'continuous'
                    cam.configure(action,dict(mode=mode,profile=profile,target=target,policy=policy))
                elif action=='close':
                    cam.configure(action,None)
                elif action == 'vision':
                    notice = switch_vision(opts)
                elif action not in ('status','claim','release','takeover','cancel','approve','reject'):
                    raise ValueError('操作无效')
                metrics = telemetry()
                states = {n:c.status() for n,c in cams.items()}
            self.reply(dict(limit=args.limit,demo=args.demo,access=access,vision=vision_mode(),managed=managed,notice=notice,cameras=states,metrics=metrics,
                            count=sum(c['active'] for c in states.values())))
        except (OSError,cv2.error,ImportError):
            self.close_connection = True
            self.reply({'message':'请检查标定文件、相机和目录权限'},503)
        except (ValueError,TypeError,KeyError,AttributeError,IndexError) as exc:
            self.reply({'message':str(exc)},400)


class Server(ThreadingMixIn,HTTPServer):
    daemon_threads = True
    request_queue_size = 32


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--port',type=int,default=8090)
    parser.add_argument('--quick-tunnel',action='store_true')
    parser.add_argument('--embed-local',action='store_true')
    parser.add_argument('--demo',action='store_true')
    parser.add_argument('--limit',type=int,choices=(1,2,3),default=3)
    for name in MODES:
        parser.add_argument('--'+name,default='/dev/cam_'+name)
    args = parser.parse_args()
    token = os.getenv('CAMERA_KEY') or secrets.token_urlsafe(18)
    key = token.encode('ascii')
    viewer = os.getenv('CAMERA_VIEW_KEY','').encode('ascii')
    if viewer == key:
        parser.error('观看码必须与控制码不同')
    if args.quick_tunnel:
        args.embed_local = True
        if os.getenv('CAMERA_KEY') or viewer:
            parser.error('临时公网模式使用随机访问码，请先取消 CAMERA_KEY 和 CAMERA_VIEW_KEY 环境变量')
        viewer = secrets.token_urlsafe(18).encode('ascii')
    member_file = os.getenv('CAMERA_MEMBER_FILE')
    managed = bool(member_file and not args.quick_tunnel and not args.demo)
    team = Team(key,viewer,member_file if managed else None)
    db_path = ROOT/'camera-users.db'
    accounts = Accounts(db_path) if managed and db_path.is_file() else None
    cv2.setNumThreads(1)
    cams = {n:Camera(n,getattr(args,n),args.demo) for n in MODES}
    server = Server(('127.0.0.1',args.port),Handler)
    print('http://127.0.0.1:{}/#vision'.format(args.port),flush=True)
    if not os.getenv('CAMERA_KEY'):
        print('Camera key:',token,flush=True)
    tunnel = None
    try:
        if args.quick_tunnel:
            print('View only:',viewer.decode('ascii'),flush=True)
            tunnel = subprocess.Popen(['cloudflared','tunnel','--url',
                                       'http://127.0.0.1:{}'.format(args.port)])
            server.timeout = 1
            while tunnel.poll() is None:
                server.handle_request()
            raise SystemExit('公网隧道已退出，请检查联网情况后重新启动')
        else:
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if tunnel and tunnel.poll() is None:
            tunnel.terminate()
            try:
                tunnel.wait(timeout=5)
            except subprocess.TimeoutExpired:
                tunnel.kill()
                tunnel.wait()
        for cam in cams.values():
            cam.configure('close',None)
        server.server_close()
