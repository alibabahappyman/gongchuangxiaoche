"""One JSON request on stdin, executed through the owner's USB SSH connection."""
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
import uuid
import dbus

NM = 'org.freedesktop.NetworkManager'
ROOT = '/org/freedesktop/NetworkManager'
WIFI = '802-11-wireless'
SEC = WIFI + '-security'


class Problem(Exception):
    pass


def run(*args):
    return subprocess.run(args, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                          timeout=9, env={'LC_ALL': 'C', 'PATH': '/usr/sbin:/usr/bin:/sbin:/bin'})


def interface(path, suffix):
    return dbus.Interface(bus.get_object(NM, path), NM + suffix)


def props(path, suffix):
    return dbus.Interface(bus.get_object(NM, path),
                          'org.freedesktop.DBus.Properties').GetAll(NM + suffix)


def name(raw):
    return bytes(raw).decode('utf8', 'replace')


def profiles():
    result = {}
    for path in settings.ListConnections():
        c = interface(path, '.Settings.Connection').GetSettings()
        info = c['connection']
        if WIFI not in c or c[WIFI].get('mode','infrastructure') != 'infrastructure':
            continue
        if info.get('interface-name', 'wlan0') not in ('', 'wlan0'):
            continue
        result[str(info['uuid'])] = dict(ssid=name(c[WIFI]['ssid']),
            priority=int(info.get('autoconnect-priority', 0)),
            auto=bool(info.get('autoconnect', True)), path=str(path))
    return result


def snapshot(scan=False):
    notice = ''
    if scan:
        try:
            wireless.RequestScan(dbus.Dictionary({},signature='sv'))
            time.sleep(3)
        except dbus.DBusException:
            raise Problem('暂时无法扫描，请确认 WiFi 已开启，稍后重试')
    d = props(device, '.Device')
    ap = props(device, '.Device.Wireless')['ActiveAccessPoint']
    active = d['ActiveConnection']
    current = ''
    if active != '/':
        current = str(props(active, '.Connection.Active')['Uuid'])
    connected = int(d['State']) == 100
    nearby = {}
    strength = None
    ssid = ''
    for path in wireless.GetAccessPoints():
        try:
            a = props(path, '.AccessPoint')
        except dbus.DBusException:
            continue
        label = name(a['Ssid'])
        if not label:
            continue
        level = int(a['Strength'])
        if path == ap:
            strength, ssid = level, label
        flags = int(a['RsnFlags']) | int(a['WpaFlags'])
        if label not in nearby or level > nearby[label]['signal']:
            nearby[label] = dict(ssid=label,signal=level,psk=bool(flags & 256))
    ip = ''
    if connected and d['Ip4Config'] != '/':
        addresses = props(d['Ip4Config'], '.IP4Config').get('AddressData', [])
        if addresses:
            ip = str(addresses[0]['address'])
    saved = profiles()
    for uid, item in saved.items():
        item.pop('path')
        item.update(uuid=uid, current=uid == current)
    service = run('systemctl','show','robot-ecs-tunnel.service','-p','MainPID','--value').stdout.strip()
    sockets = run('ss','-Hntp','state','established').stdout.splitlines()
    tunnel = service.isdigit() and service != b'0' and any(
        b'8.217.153.127:443' in line and b'pid='+service+b',' in line for line in sockets)
    return dict(vision=vision_mode(),message=notice,connected=connected, ssid=ssid or saved.get(current,{}).get('ssid',''),
                state=int(d['State']), signal=strength, ip=ip, tunnel=tunnel,
                saved=sorted(saved.values(),key=lambda x:-x['priority']),
                nearby=sorted(nearby.values(),key=lambda x:-x['signal']))


BENCH = 'robot-camera-bench.service'
MATCH = 'robot-match-vision.service'


def vision_processes():
    # The original boot job predates systemd. Match only the robot user's exact commands.
    result = {'guard': [], 'vision': []}
    for path in Path('/proc').glob('[0-9]*'):
        try:
            if path.owner() != 'jetson':
                continue
            args = path.joinpath('cmdline').read_bytes().split(b'\0')
            if args[:2] == [b'bash', b'/home/jetson/pm_vision/run_forever.sh']:
                result['guard'].append(path.name)
            if (args[:4] == [b'python3', b'-u', b'vision_main.py', b'--serial'] and
                    os.readlink(str(path/'cwd')) == '/home/jetson/pm_vision'):
                result['vision'].append(path.name)
        except (OSError, KeyError):
            continue
    return result


def listening(port):
    try:
        with socket.create_connection(('127.0.0.1', port), timeout=.25):
            return True
    except OSError:
        return False


READY = Path('/run/yyb-debug-ready')


def vision_mode():
    if listening(8000):
        return 'match'
    if READY.exists() and listening(8090):
        return 'debug'
    return 'starting' if any(vision_processes().values()) else 'off'


def switch_mode(req):
    target = req.get('target')
    if target not in ('debug', 'match') or req.get('stationary') is not True:
        raise Problem('请确认小车静止且没有任务运行')
    if vision_mode() == target:
        return dict(message='已处于所选模式')
    if float(Path('/proc/uptime').read_text().split()[0]) < 15:
        raise Problem('Nano 启动中，请稍后重试')
    if target == 'debug':
        if run('systemctl','stop',MATCH).returncode:
            raise Problem('比赛服务未停止')
        for role in ('guard','vision'):
            for pid in vision_processes()[role]:
                run('runuser','-u','jetson','--','/bin/kill','-TERM',pid)
        for _ in range(15):
            if not any(vision_processes().values()) and not listening(8000):
                break
            time.sleep(.2)
        else:
            raise Problem('比赛视觉仍在运行，未启动调试程序')
        READY.touch()
        return dict(message='已切换至调试模式')
    else:
        if any(vision_processes().values()) or listening(8000):
            raise Problem('比赛程序正在启动或端口被占用，请刷新')
        if not list(Path('/dev/serial/by-id').glob('*')):
            raise Problem('未检测到电控串口，保持调试模式')
        if READY.exists():
            READY.unlink()
        unit, port = MATCH, 8000
    if run('systemctl','start',unit).returncode:
        raise Problem('目标服务启动失败，请刷新状态')
    for _ in range(20):
        if listening(port):
            return dict(message='已切换到调试模式' if target=='debug' else '已切换到比赛模式')
        time.sleep(.25)
    return dict(message='已请求启动，请刷新确认实际状态')


def manage_team(req):
    import hashlib
    import secrets
    import shlex
    lines = Path('/etc/robot-camera-bench.env').read_text().splitlines()
    code = next(shlex.split(line.split('=',1)[1])[0] for line in lines if line.startswith('CAMERA_KEY='))
    if not code or not secrets.compare_digest(hashlib.sha256(code.encode()).hexdigest(),req.get('adminProof','')):
        raise Problem('请用管理员电脑重启「启动调试台.cmd」')
    import grp
    import tempfile
    path = Path('/etc/robot-camera-members.json')
    data = json.loads(path.read_text())
    if 'members' not in data:
        data = dict(admin='视觉管理员',members={k:dict(name='电控 '+k,enabled=True,digest=v)
                                               for k,v in data.items()})
    rows = data['members']
    slot, op = req.get('slot'), req.get('op','list')
    if op != 'list':
        if slot != 'admin' and slot not in rows:
            raise Problem('成员不存在')
        if op == 'rename':
            name = str(req.get('name','')).strip()
            if not 1 <= len(name) <= 12 or not name.isprintable() or name=='观看者':
                raise Problem('请输入 1 至 12 个可显示字符')
            if slot == 'admin':
                data['admin'] = name
            else:
                rows[slot]['name'] = name
            names = [data['admin']] + [r['name'] for r in rows.values()]
            if len(set(names)) != len(names):
                raise Problem('昵称重复')
        elif slot != 'admin' and op in ('enable','disable'):
            rows[slot]['enabled'] = op == 'enable'
        elif slot != 'admin' and op == 'reset':
            digest = req.get('digest','')
            if len(digest)!=64 or any(c not in '0123456789abcdef' for c in digest):
                raise Problem('请重启电脑上的调试台服务后重试')
            rows[slot]['digest'] = digest
        else:
            raise Problem('操作无效')
        with tempfile.NamedTemporaryFile(mode='w',dir='/etc',delete=False) as f:
            json.dump(data,f)
            os.fchown(f.fileno(),0,grp.getgrnam('jetson').gr_gid)
            os.fchmod(f.fileno(),0o640)
        os.replace(f.name,str(path))
    return dict(admin=data['admin'],members={k:dict(name=v['name'],enabled=v['enabled'])
                                            for k,v in rows.items()})


def handle(req):
    action = req.get('action')
    if action == 'team':
        return manage_team(req)
    if action == 'vision':
        return switch_mode(req)
    if action in ('status','scan'):
        return snapshot(action=='scan')
    saved = profiles()
    priority = req.get('priority')
    if action in ('add','priority') and (type(priority)!=int or not -999<=priority<=999):
        raise Problem('优先级应为 -999 到 999 的整数')
    if action == 'add':
        ssid, password = req.get('ssid'), req.get('password')
        if not isinstance(ssid,str) or not 1<=len(ssid.encode())<=32 or any(ord(c)<32 for c in ssid):
            raise Problem('热点名需要 1 至 32 个字节')
        if not isinstance(password,str) or not 8<=len(password)<=63 or not all(32<=ord(c)<=126 for c in password):
            raise Problem('请使用 8 至 63 位英文、数字或可打印符号的 WPA2 密码')
        if any(p['ssid']==ssid for p in saved.values()):
            raise Problem('同名热点已保存。更换密码请先删除该热点再添加')
        profile = {
          'connection': {'id':ssid,'uuid':str(uuid.uuid4()),'type':WIFI,
                         'interface-name':'wlan0','autoconnect':dbus.Boolean(True),
                         'autoconnect-priority':dbus.Int32(priority)},
          WIFI: {'ssid':dbus.ByteArray(ssid.encode()),'mode':'infrastructure','security':SEC},
          SEC: {'key-mgmt':'wpa-psk','psk':password},
          'ipv4':{'method':'auto'},'ipv6':{'method':'auto'}}
        settings.AddConnection(dbus.Dictionary(profile, signature='sa{sv}'))
        return {'message':'已保存并开启自动连接。可点「连接」验证密码'}
    uid = req.get('uuid')
    if not isinstance(uid,str) or uid not in saved:
        raise Problem('未找到该热点，请刷新')
    if action == 'priority':
        if run('nmcli','con','modify','uuid',uid,'connection.autoconnect','yes',
               'connection.autoconnect-priority',str(priority)).returncode:
            raise Problem('优先级保存失败')
        return {'message':'优先级已保存，下次自动选网时生效'}
    if action == 'delete':
        active = props(device,'.Device')['ActiveConnection']
        if active != '/' and str(props(active,'.Connection.Active')['Uuid']) == uid:
            raise Problem('该热点正在连接或使用中，请先切换网络')
        interface(saved[uid]['path'],'.Settings.Connection').Delete()
        return {'message':'已删除热点'}
    if action == 'connect':
        manager.ActivateConnection(dbus.ObjectPath(saved[uid]['path']),device,dbus.ObjectPath('/'))
        return {'message':'已请求切换，请查看连接状态和 IP'}
    raise Problem('未知操作')


if __name__ == '__main__':
    try:
        req = json.loads(sys.stdin.buffer.read(8192).decode())
        if req.get('action') in ('team','vision'):
            print(json.dumps(dict(code=200,message='success',data=handle(req))))
            sys.exit(0)
        bus = dbus.SystemBus()
        manager = interface(ROOT,'')
        settings = interface(ROOT+'/Settings','.Settings')
        device = manager.GetDeviceByIpIface('wlan0')
        wireless = interface(device,'.Device.Wireless')
        result = handle(req)
        reply = dict(code=200,message='success',data=result)
    except Problem as exc:
        reply = dict(code=400,message=str(exc),data=None)
    except Exception as exc:
        reply = dict(code=503,message='Nano 网络操作失败，请检查网卡或热点设置',data=None)
    print(json.dumps(reply))
