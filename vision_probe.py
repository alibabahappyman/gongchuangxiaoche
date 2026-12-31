"""One isolated request using the installed competition dispatcher. Python 3.6."""
import json
import os
from pathlib import Path
import re
import secrets
import subprocess
import sys
import tempfile
import threading
import time

HOME = Path('/home/jetson/pm_vision')
COMMANDS = ('k','l','1','x','7','7fine','2','3','4','a','b','c','m','n','o')


def validate(opts):
    task = opts.get('task')
    if opts.get('stationary') is not True or task not in COMMANDS:
        raise ValueError('请确认静止并选择联调任务')
    code = opts.get('code','') if task in '234abcmno' else ''
    if task in '234abcmno' and not re.fullmatch(r'[1-6]{3}\+[123]{3}\+[1-6]{3}\+[123]{3}',code):
        raise ValueError('请填写四组任务码')
    return task, code


class Probe:
    """All calls serialized by the camera service lock."""
    proc = None

    def active(self):
        return self.proc is not None and self.proc.poll() is None

    def stop(self):
        if self.active():
            self.proc.kill()
            try:
                self.proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                raise ValueError('联调未退出，请检查 Nano')

    def watch(self, proc, lock):
        while proc.poll() is None:
            time.sleep(.5)
            with lock:
                if self.proc is not proc:
                    return
                if time.monotonic() > self.until or not Path('/run/yyb-debug-ready').exists():
                    self.stop()
                    return

    def request(self, opts, actor, lock):
        op = opts.get('op')
        if op == 'start':
            task, code = validate(opts)
            ports = list(Path('/dev/serial/by-id').glob('*'))
            if len(ports)!=1 or not (HOME/'vision_main.py').is_file():
                raise ValueError('请确认比赛程序存在，且 by-id 下只有一个主控串口')
            if self.active():
                raise ValueError('已有联调任务')
            if hasattr(self,'tmp'):
                self.tmp.cleanup()
            self.tmp = tempfile.TemporaryDirectory()
            self.path = Path(self.tmp.name)/'result'
            self.actor, self.token = actor, secrets.token_hex(12)
            self.until = time.monotonic()+7
            self.proc = subprocess.Popen([sys.executable,'-u',os.path.abspath(__file__),
                str(self.path),task,code,str(ports[0])],cwd=str(HOME))
            threading.Thread(target=self.watch,args=(self.proc,lock),daemon=True).start()
        elif not self.proc or self.actor!=actor or opts.get('token')!=self.token:
            raise ValueError('联调会话已变化')
        elif op=='cancel':
            self.stop()
            return {'phase':'cancelled'}
        elif op!='poll':
            raise ValueError('联调操作无效')
        self.until = time.monotonic()+7
        alive = self.active()
        data = json.loads(self.path.read_text()) if self.path.exists() else dict(phase='loading')
        if not alive and data['phase'] not in ('done','error'):
            data.update(phase='error',message='联调已退出，请检查串口、相机或 Nano 日志')
        return dict(data,token=self.token)


def adapt(source):
    # Only the child process sees these changes. Reject incompatible sources.
    for old,new in [
        ('    cap_front = open_camera(front_idx)\n','    cap_front = open_camera(front_idx) if probe.camera=="front" else None\n'),
        ('    cap_down = None   #','    cap_down = open_camera(down_idx, down_undistorter) if probe.camera=="down" else None   #'),
        ("    _switched = {'front_closed': False,", "    _switched = {'front_closed': probe.camera=='down',"),
        ('    sink.handshake()', '    if not use_serial: raise RuntimeError("serial")'),
        ('    ring_align_stage = 0       #','    ring_align_stage = int(probe.task=="7fine")  #'),
        ('        cmd = cmd_src.get_command()', '''        if probe.finished:
            break
        cmd = probe.receive(frame_front, frame_down, frame_obstacle, parsed_task)'''),
        ('        cmd_src, sink = comm.make_backends(use_serial, port, baudrate)',
         '        cmd_src, sink = probe.connect(comm, port, baudrate)'),
        ('                        switch_front_to_down()\n                else:\n                    qr_tracker.reset()',
         '                        pass\n                else:\n                    qr_tracker.reset()')]:
        if source.count(old)!=1:
            raise ValueError('不兼容的比赛程序')
        source = source.replace(old,new)
    return source


class Worker:
    def __init__(self,path,task):
        self.path, self.task = path,task
        self.camera = 'front' if task=='1' else 'obstacle' if task in ('k','l') else 'down'
        self.state = dict(events=[])
        self.finished = False

    def report(self,phase,**fields):
        self.state.update(phase=phase,**fields)
        Path(self.path+'.tmp').write_text(json.dumps(self.state))
        os.replace(self.path+'.tmp',self.path)

    def connect(self,comm,port,baud):
        import serial
        self.uart = serial.Serial(port,baud,timeout=0,write_timeout=1,exclusive=True)
        return self,comm.SerialResultSink(self)

    def close(self):
        self.uart.close()

    def receive(self,front,down,obstacle,parsed):
        if self.state.get('phase')=='reading':
            return None
        if 'camera' not in self.state:
            if dict(front=front,down=down,obstacle=obstacle)[self.camera] is None:
                return None
            color = None
            if self.task in '234abcmno':
                batch = 'batch1' if self.task in '234' else 'batch2'
                color = parsed[batch]['colors']['234abcmno'.index(self.task)%3]
            self.uart.reset_input_buffer()
            self.report('ready',camera=self.camera,color=color)
        raw = self.uart.read(1)
        if not raw:
            return None
        self.start = time.monotonic()
        self.state['events'].append(dict(rx=raw.hex()))
        self.report('reading')
        if raw!=self.task[0].encode():
            raise ValueError('串口指令不符')
        return raw.decode()

    def write(self,pkt):
        if self.state.get('phase')!='reading' or len(pkt)!=11 or pkt[0]!=255 or pkt[-1]!=254:
            raise SystemExit('unexpected packet')
        try:
            if self.uart.write(pkt)!=len(pkt):
                raise IOError()
            self.uart.flush()
        except Exception:
            self.report('error',message='串口发送失败，未确认')
            raise SystemExit(1)
        self.state['events'][-1].update(tx=pkt.hex(),ms=round(1000*(time.monotonic()-self.start)))
        self.finished = not (self.task=='1' and len(self.state['events'])==1 and
                             re.fullmatch(b'[1-6]{6}000',pkt[1:-1]))
        self.report('done' if self.finished else 'ready')
        return len(pkt)


if __name__=='__main__':
    import signal
    signal.alarm(60)
    path,task,code,port = sys.argv[1:]
    probe = Worker(path,task)
    sys.path.insert(0,str(HOME))
    file = HOME/'vision_main.py'
    try:
        scope = dict(__name__='probe_dispatch',__file__=str(file),probe=probe)
        exec(compile(adapt(file.read_text(encoding='utf-8-sig')),str(file),'exec'),scope)
        scope['main']('/dev/cam_front','/dev/cam_down',use_serial=True,port=port,
                      nogui=True,mock_task=code,obstacle_idx='/dev/cam_obstacle' if task in ('k','l') else None)
    except Exception:
        probe.report('error',message='联调失败，请核对比赛版本、设备及服务日志')
        raise
