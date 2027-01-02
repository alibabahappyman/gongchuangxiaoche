"""One JSON request on stdin, executed through the owner's USB SSH connection."""
import json
import os
import re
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
            auto=bool(info.get('autoconnect', True)), path=str(path),
            editable=c.get(SEC, {}).get('key-mgmt') == 'wpa-psk')
    return result


def recent_failures():
    # The active profile often disappears before the next browser poll.
    # Match by UUID only and keep journal data off the wire.
    try:
        result = run('journalctl','-b','-u','NetworkManager.service','--since=-15min',
                     '-n','400','--no-pager','-o','cat')
    except (OSError, subprocess.SubprocessError):
        return {}
    if result.returncode:
        return {}
    failures = {}
    current = None
    for line in result.stdout.decode('utf8','replace').splitlines():
        if 'device (wlan0):' not in line:
            continue
        if 'Activation: starting connection' in line:
            match = re.search(r'\(([a-fA-F0-9-]{36})\)\s*$', line)
            current = match.group(1).lower() if match else None
        elif current and '-> activated' in line:
            failures.pop(current, None)
            current = None
        elif current and '-> failed' in line:
            reason = re.search(r"reason '([a-z0-9-]+)'", line)
            code = reason.group(1) if reason else ''
            failures[current] = {
                'no-secrets':'未取得凭据，请核对密码',
                'ssid-not-found':'未找到热点，请检查名称和频段',
                'supplicant-timeout':'无线认证超时，请检查信号和加密方式',
                'supplicant-disconnect':'无线认证中断，请检查密码和信号',
                'supplicant-failed':'无线认证失败',
                'ip-config-unavailable':'未取得 IP 地址，请检查热点地址分配',
                'dhcp-failed':'DHCP 分配地址失败',
            }.get(code, '连接失败，原因未确认')
            current = None
        elif '-> disconnected' in line:
            current = None
    return failures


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
    failures = recent_failures() if saved else {}
    for uid, item in saved.items():
        item.pop('path')
        item.update(uuid=uid, current=uid == current, visible=item['ssid'] in nearby,
                    lastFailure='' if uid == current else failures.get(uid, ''))
    service = run('systemctl','show','robot-ecs-tunnel.service','-p','MainPID','--value').stdout.strip()
    sockets = run('ss','-Hntp','state','established').stdout.splitlines()
    tunnel = service.isdigit() and service != b'0' and any(
        any(b'8.217.153.127:'+port in line.split() for port in (b'443', b'2222', b'22')) and b'pid='+service+b',' in line for line in sockets)
    return dict(temporaryDisconnect=True,vision=vision_mode(),bootMode=boot_mode(),message=notice,connected=connected, ssid=ssid or saved.get(current,{}).get('ssid',''),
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


MODE = Path('/var/lib/yyb-vision/mode')
TUNNEL = 'robot-ecs-tunnel.service'
SERIAL = Path('/dev/serial/by-id')


def boot_mode():
    try:
        value = MODE.read_text().strip()
        return value if value in ('debug','match') else 'invalid'
    except OSError:
        return 'invalid'


def remember(target):
    import tempfile
    f = tempfile.NamedTemporaryFile(dir=str(MODE.parent),delete=False)
    try:
        with f:
            os.fchmod(f.fileno(),0o644)
            f.write((target+'\n').encode())
            f.flush()
            os.fsync(f.fileno())
        os.replace(f.name,str(MODE))
    finally:
        if os.path.exists(f.name):
            os.unlink(f.name)
    if os.name != 'posix':
        return
    fd = os.open(str(MODE.parent),os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def service(*args):
    if run('systemctl',*args).returncode:
        raise Problem('服务操作失败，请检查运行模式和服务日志')


def revoke_debug():
    if READY.exists():
        READY.unlink()


def enter_debug():
    service('stop',MATCH)
    if any(vision_processes().values()) or listening(8000):
        raise Problem('比赛进程或旧自启项仍在运行，调试相机保持锁定')
    READY.touch()
    service('--no-block','start',TUNNEL)


def start_preview_tunnel():
    try:
        run('systemctl','--no-block','start',TUNNEL)
    except (OSError, subprocess.TimeoutExpired):
        pass  # Preview availability must not affect competition startup.


def restore_at_boot():
    # Called by systemd only. Never wait for WiFi, DNS or ECS.
    if READY.exists():
        raise Problem('只允许在开机时恢复模式')
    target = boot_mode()
    if target == 'match':
        if any(vision_processes().values()) or listening(8000):
            raise Problem('检测到其他比赛启动项')
        service('--no-block','start',MATCH)
        start_preview_tunnel()
    elif target == 'debug':
        enter_debug()
    else:
        raise Problem('上电模式文件缺失或损坏，请从直连管理页重新选择')


def switch_mode(req):
    target = req.get('target')
    if target not in ('debug','match') or req.get('stationary') is not True:
        raise Problem('请确认小车静止且没有任务运行')
    if not MODE.parent.is_dir():
        raise Problem('尚未安装上电模式服务')
    import fcntl
    with open('/run/yyb-switch.lock','a') as guard:
        try:
            fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            raise Problem('正在切换模式，请稍后重试')
        if float(Path('/proc/uptime').read_text().split()[0]) < 15:
            raise Problem('Nano 启动中，请稍后重试')
        return transition(target)


def transition(target):
    if target == 'debug':
        enter_debug()
    else:
        if not list(SERIAL.glob('*')):
            raise Problem('未检测到电控串口，未切换')
        if listening(8000) or any(vision_processes().values()):
            raise Problem('比赛程序正在运行或端口被占用，请先切回调试')
        was_debug = READY.exists()
        revoke_debug()
        try:
            service('start',MATCH)
            for _ in range(40):
                if listening(8000) and run('systemctl','is-active','--quiet',MATCH).returncode==0:
                    break
                time.sleep(.25)
            else:
                raise Problem('比赛预览端口未就绪，未保存比赛模式')
        except (Problem, OSError, subprocess.SubprocessError):
            if was_debug:
                enter_debug()
            else:
                service('stop',MATCH)
            raise
    try:
        remember(target)
    except OSError:
        if target == 'match':
            service('stop',MATCH)
            if was_debug:
                enter_debug()
        raise Problem('上电设置写入未确认，请刷新核对当前和上电模式')
    if target == 'match':
        start_preview_tunnel()
    return dict(message='已切换并保存下次上电模式')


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


def set_auto(uid, enabled):
    if run('nmcli','con','modify','uuid',uid,'connection.autoconnect',
           'yes' if enabled else 'no').returncode:
        raise Problem('自动连接设置未保存，请刷新检查')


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
    if action in ('add', 'password'):
        password = req.get('password')
        if not isinstance(password,str) or not 8<=len(password)<=63 or not all(32<=ord(c)<=126 for c in password):
            raise Problem('请使用 8 至 63 位英文、数字或可打印符号的 WPA2 密码')
    if action == 'add':
        ssid = req.get('ssid')
        if not isinstance(ssid,str) or not 1<=len(ssid.encode())<=32 or any(ord(c)<32 for c in ssid):
            raise Problem('热点名需要 1 至 32 个字节')
        if any(p['ssid']==ssid for p in saved.values()):
            raise Problem('同名热点已保存。请在已保存热点中修改密码')
        profile = {
          'connection': {'id':ssid,'uuid':str(uuid.uuid4()),'type':WIFI,
                         'interface-name':'wlan0','autoconnect':dbus.Boolean(True),
                         'autoconnect-priority':dbus.Int32(priority),
                         'autoconnect-retries':dbus.Int32(1)},
          WIFI: {'ssid':dbus.ByteArray(ssid.encode()),'mode':'infrastructure','security':SEC},
          SEC: {'key-mgmt':'wpa-psk','psk':password},
          'ipv4':{'method':'auto'},'ipv6':{'method':'auto'}}
        settings.AddConnection(dbus.Dictionary(profile, signature='sa{sv}'))
        return {'message':'已保存并开启自动连接。可点「连接」验证密码'}
    uid = req.get('uuid')
    if not isinstance(uid,str) or uid not in saved:
        raise Problem('未找到该热点，请刷新')
    if action == 'password':
        profile = interface(saved[uid]['path'], '.Settings.Connection')
        config = profile.GetSettings()
        if config.get(SEC, {}).get('key-mgmt') != 'wpa-psk':
            raise Problem('仅支持修改 WPA2 个人热点密码')
        config[SEC]['psk'] = dbus.String(password)
        config[SEC]['psk-flags'] = dbus.UInt32(0)
        profile.Update(config)
        return {'message':'已更新 Nano 保存的密码，下次连接时验证。手机热点密码不会改变'}
    if action == 'auto':
        enabled = req.get('enabled')
        if type(enabled) is not bool:
            raise Problem('自动连接设置无效')
        set_auto(uid, enabled)
        return {'message':'已开启自动连接' if enabled else '已关闭自动连接，当前连接保持不变'}
    if action == 'disconnect':
        active = props(device,'.Device')['ActiveConnection']
        if active == '/' or str(props(active,'.Connection.Active')['Uuid']) != uid:
            raise Problem('当前热点已变化，请刷新')
        # Deactivate this connection without changing the profile or disabling wlan0.
        try:
            manager.DeactivateConnection(active)
        except dbus.DBusException:
            raise Problem('断开未确认，请刷新查看网络状态')
        return {'message':'已请求临时断开，密码和自动连接设置不变。可点「连接」恢复'}
    if action == 'priority':
        if run('nmcli','con','modify','uuid',uid,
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
    if sys.argv[1:] == ['--restore-mode']:
        restore_at_boot()
        sys.exit(0)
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
        if req.get('action') == 'status':
            result = handle(req)
        else:
            import fcntl
            with open('/run/yyb-switch.lock','a') as guard:
                try:
                    fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
                except BlockingIOError:
                    raise Problem('正在切换模式或配网，请稍后再试')
                if vision_mode() != 'debug':
                    raise Problem('仅调试模式允许扫描或修改热点')
                result = handle(req)
        reply = dict(code=200,message='success',data=result)
    except Problem as exc:
        reply = dict(code=400,message=str(exc),data=None)
    except (OSError,subprocess.SubprocessError) as exc:
        reply = dict(code=503,message='服务执行异常，请刷新核对当前状态',data=None)
    except Exception as exc:
        reply = dict(code=503,message='Nano 网络操作失败，请检查网卡或热点设置',data=None)
    print(json.dumps(reply))
