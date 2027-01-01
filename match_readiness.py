"""Read-only match checks. Never open cameras, serial devices or raw log endpoints."""
import json
import os
import re
from pathlib import Path

FIELD = Path('/home/jetson/pm_vision')


def config_status(folder):
    from vision_modules import align_settings, circle_settings, ring_settings
    bad, saved = [], []
    for title, filename, reader in [
            ('数字环', 'ring7.json', ring_settings.read),
            ('物料圆', 'material_circles.json', circle_settings.read),
            ('圆盘', 'align.json', align_settings.read),
            ('颜色', 'material_color_thresholds.json', validate_color)]:
        p = folder / filename
        if not p.exists():
            continue
        try:
            reader(p)
            saved.append(title)
        except (ValueError, OSError, TypeError, KeyError, AttributeError):
            bad.append(title)
    if bad:
        return False, '请检查' + '、'.join(bad) + '配置'
    return True, ('已校验' + '、'.join(saved) + ('，其余用默认值' if len(saved)<4 else '') if saved else '使用默认值')


def validate_color(path):
    colors = json.loads(path.read_text(encoding='utf8'))['ranges']
    if not isinstance(colors, dict) or not colors:
        raise ValueError()
    for color, item in colors.items():
        if color == 'black':
            continue
        for suffix in (('1', '2') if color == 'red' else ('',)):
            lo, hi = item['lower'+suffix], item['upper'+suffix]
            if not all(isinstance(v, list) and len(v) == 3 for v in (lo, hi)):
                raise ValueError()
            if not all(type(a) is int and type(b) is int and 0 <= a <= b <= m
                       for a,b,m in zip(lo, hi, (180,255,255))):
                raise ValueError()


def current_process():
    group = Path('/sys/fs/cgroup/systemd/system.slice/robot-match-vision.service/cgroup.procs')
    try:
        for pid in group.read_text().split():
            proc = Path('/proc') / pid
            try:
                cmd = (proc / 'cmdline').read_bytes().split(b'\0')
                if b'vision_main.py' in cmd and b'--serial' in cmd and (proc/'cwd').resolve() == FIELD:
                    fds = set()
                    for f in (proc/'fd').iterdir():
                        try:
                            fds.add(os.readlink(str(f)))
                        except FileNotFoundError:
                            continue
                    return pid, fds
            except (OSError, RuntimeError):
                continue
    except OSError:
        pass
    return None, set()


def current_log(pid, path):
    if not pid:
        return ''
    try:
        with path.open('rb') as f:
            f.seek(max(0, f.seek(0, 2)-524288))
            tail = f.read(524288).decode('utf8', 'replace')
        segment = tail.rsplit(' start_vision ====', 1)
        if len(segment) == 2 and re.search(r'vision_main started pid=' + str(pid) + r'\b', segment[1]):
            return segment[1]
    except OSError:
        pass
    return ''


def serial_history(log):
    """Only expose protocol fields from the verified current process."""
    from collections import deque
    rows = deque(maxlen=30)
    for line in log.splitlines():
        rx = re.search(r"\[串口收\] '(end|[1234abc7890mnogdxklprt])'$", line)
        if rx:
            rows.append('STM32 → Nano　' + rx.group(1))
        elif '[串口发]' in line or '[串口] 重连补发:' in line:
            tx = re.search(r' -> ff ((?:[0-9a-f]{2} ){9})fe$', line)
            if tx:
                value = bytes.fromhex(tx.group(1)).decode('ascii', 'replace')
                if re.fullmatch(r'[0-9A-Fa-f+ -]{9}', value):
                    label = '重连补发' if '重连补发:' in line else '握手写入' if value == '987654321' else 'Nano → STM32'
                    rows.append(label + '　' + value)
        elif '[串口] 发送失败' in line or '[串口] 补发失败' in line:
            rows.append('串口写入失败，等待重连')
        elif '[兜底]' in line and '无回包' in line:
            rows.append('任务超时，触发兜底')
    return list(reversed(rows))


def evidence(log):
    serial = 'wait'
    sent, command, events = False, '', []
    for line in log.splitlines():
        msg = ''
        if '回退到键盘模式' in line or '[键盘模式]' in line:
            sent, command = False, ''
            serial, msg = 'keyboard', '串口初始化失败，回退键盘模式'
        elif '串口已打开:' in line or '掉线重连成功' in line:
            serial, msg = 'ok', '串口已打开' if '串口已打开:' in line else '串口已重连'
        elif '[串口]' in line and any(k in line for k in ('收发异常','发送失败','掉线,','补发失败')):
            sent, command = False, ''
            serial, msg = 'lost', '串口异常，等待恢复'
        elif re.search(r"\[串口(?:发|\] 重连补发:)\]?\s*'987654321' -> ff 39 38 37 36 35 34 33 32 31 fe", line):
            sent, msg = True, '握手帧写入成功'
        elif '>>> 激活任务:' in line:
            match = re.search(r'激活任务:\s*([a-z0-9])\b', line)
            if match and serial == 'ok':
                command = match.group(1)
                msg = '收到任务 ' + command
        elif '相机:' in line and ('[OK]' in line or '[X]' in line):
            msg = next((n for n in ('扫码相机','避障相机','朝下相机') if n in line), '相机')
            msg += '启动成功' if '[OK]' in line else '启动失败'
        if msg and (not events or events[-1] != msg):
            events.append(msg)
    return serial, sent, command, events[-12:]


def report(mode, boot, busy):
    rows = []
    def add(title, status, detail):
        rows.append([title,status,detail])
    match = mode == 'match'
    pid, fds = current_process()
    path = FIELD/'start_vision.log'
    log = ''
    if pid and str(path) in fds:
        try:
            if path.stat().st_mtime >= Path('/proc', pid).stat().st_ctime - 3:
                log = current_log(pid, path)
        except OSError:
            pass
    serial, sent, cmd, events = evidence(log)
    add('调试相机','wait' if busy and mode=='debug' else 'bad' if busy else 'ok',
        '切换时自动关闭' if busy and mode=='debug' else '仍在占用' if busy else '已释放')
    cams = [('避障','obstacle'),('扫码','front'),('朝下','down')]
    nodes = [(n,Path('/dev/cam_'+k)) for n,k in cams]
    missing = [n for n,p in nodes if not p.is_char_device()]
    if len({str(p.resolve()) for n,p in nodes}) != 3:
        add('相机设备','bad','设备映射重复')
    else:
        add('相机设备','bad' if missing else 'ok','缺少'+'、'.join(missing) if missing else '三路设备在位，未试拍')
    ports = [str(p.resolve()) for p in Path('/dev/serial/by-id').glob('*') if p.is_char_device()]
    add('电控串口','ok' if len(ports)==1 else 'bad',
        '已枚举' if len(ports)==1 else '未检测到' if not ports else '多个串口，请核对')
    valid, detail = config_status(FIELD/'config')
    add('标定文件','ok' if valid else 'bad',detail)
    waiting = 'wait' if mode=='debug' else 'bad'
    add('比赛视觉','ok' if match and pid else waiting,
        '进程及预览端口正常' if match and pid else '尚未启动' if mode=='debug' else '进程或端口未就绪')
    if match and pid:
        failed = [n for n,k in cams if re.search(n+'相机:.*?\\[X\\]', log)]
        opened = all(re.search(n+r'相机:.*?\[OK\]',log) for n in ('扫码','避障'))
        add('启动取流','bad' if failed else 'ok' if opened else 'wait',
            '、'.join(failed)+'启动失败' if failed else '扫码和避障已打开，朝下按需启动' if opened else '启动记录不足')
    linked = bool(set(ports) & fds)
    ok = linked and serial == 'ok'
    add('串口模式','ok' if ok else 'bad' if serial in ('lost','keyboard') or (pid and not linked) else 'wait',
        {'keyboard':'已回退键盘模式','lost':'串口异常，等待重连'}.get(serial,'比赛进程持有串口' if ok else '未打开串口' if pid and not linked else '待核实'))
    add('握手发送','ok' if sent else 'bad' if match and log else 'wait',
        '已写入 987654321，未验证对端接收' if sent else '未确认写入')
    add('主控指令','ok' if cmd else 'wait','最近任务 '+cmd if cmd else '等待 STM32 指令' if ok and sent else '等待通信就绪')
    add('下次上电','ok' if boot=='match' else 'wait' if boot=='debug' and mode=='debug' else 'bad',
        {'match':'比赛模式','debug':'调试模式'}.get(boot,'配置异常'))
    wifi = Path('/sys/class/net/wlan0/operstate')
    try:
        up = wifi.read_text().strip()=='up'
    except OSError:
        up = False
    return dict(rows=rows,events=events,network='Wi-Fi 已连接' if up else 'Wi-Fi 未连接或未知',
                mode=mode,boot=boot,serialHistory=serial_history(log) if match and log else None)
