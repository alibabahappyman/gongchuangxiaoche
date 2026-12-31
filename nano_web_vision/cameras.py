import os
import threading
import time
import cv2
from recognize import BASE, MODES, Task

PROFILES = {'fast':(320,240,25,55), 'normal':(640,480,20,70), 'hd':(1280,720,12,80)}
clock = time.monotonic


def spawn(fn, *args):
    threading.Thread(target=fn, args=args, daemon=True).start()


def size(mode, profile):
    if mode.startswith('zone'):
        return (1280,720)
    if mode in ('qr','once') and profile=='fast':
        return (320,240)
    if mode=='fine':
        return (1920,1080)
    if mode!='raw':
        return (640,480)
    return PROFILES[profile][:2]


def adapt_preview(cameras, failed, revision):
    # This USB hub fits both 720p cameras when the scanner uses 320x240.
    # Caller holds the camera command lock. Never reconfigure recognition.
    with failed.cv:
        if failed.closing or failed.rev != revision:
            return True
    live = [c for c in cameras.values() if c.active and not c.closing]
    if len(live) < 2:
        return False
    scanner = cameras.get('front')
    candidates = [scanner, failed] if len(live) == 3 else [failed]
    for cam in candidates:
        if cam not in live:
            continue
        with cam.cv:
            if cam.closing or cam.mode != 'raw' or cam.profile == 'fast':
                continue
            cam.profile = 'fast' if cam is scanner or cam.profile == 'normal' else 'normal'
            cam.reset()
            cam.adapted = True
            cam.cv.notify_all()
            return True
    return False


class Camera:
    def __init__(self, name, path, demo):
        self.name, self.path, self.demo = name, path, demo
        self.cv = threading.Condition()
        self.active = self.closing = False
        self.mode = 'raw'
        self.profile = "fast"
        self.on_start_failure = None
        self.policy = 'continuous'
        self.rev = 0
        self.readers = [0, 0]
        self.reset()
        spawn(self.analyze)
        spawn(self.encode)

    def reset(self):
        self.rev += 1
        self.recovering = False
        self.adapted = False
        self.result = self.error = self.resolution = ''
        self.latest = self.marked = None
        self.done = False
        self.debug = []
        self.rounds = 0
        self.confirmed = False
        self.jpeg = {}
        self.jpeg_seq = {0: 0, 1: 0}
        self.stamp = self.fps = 0
        self.analysis_ms = None
        self.analysis_fps = 0

    def status(self):
        with self.cv:
            state = '已关闭'
            if self.active:
                state = '关闭中' if self.closing else ('启动中' if not self.stamp else
                    ('实时' if clock()-self.stamp<2 else '画面中断'))
            if self.active and self.recovering and not self.closing:
                state = '等待 USB 重连'
            return dict(state=state, active=self.active, adapted=self.adapted, mode=self.mode, profile=self.profile,
                        result=self.result,error=self.error, fps=self.fps, analysis_ms=self.analysis_ms, analysis_fps=self.analysis_fps, size=self.resolution,
                        rev=self.rev,done=self.done,debug=self.debug,policy=self.policy,rounds=self.rounds,confirmed=self.confirmed)

    def configure(self, action, options):
        with self.cv:
            if action=='close':
                if self.active:
                    self.closing = True
                    self.cv.notify_all()
                return
            if self.closing:
                raise ValueError('相机正在释放，请稍后重试')
            if action=='open' and self.active:
                return
            if action=='mode' and not self.active:
                raise ValueError('请先开启相机')
            self.mode = options['mode']
            self.options = options['target']
            self.policy = options['policy']
            self.profile = options['profile']
            self.reset()
            if not self.active:
                self.active = True
                spawn(self.capture)
            self.cv.notify_all()

    def device_id(self):
        try:
            st = os.stat(self.path)
            return st.st_rdev, st.st_ino
        except OSError:
            return None

    def recover_usb(self, rev):
        with self.cv:
            if self.closing or self.rev != rev:
                return True
            self.reset()
            self.recovering = True
            self.error = 'USB 已断开，请在 60 秒内插回原接口，或点击关闭'
            self.cv.notify_all()
            deadline = clock() + 60
            while not self.closing and self.recovering:
                if clock() >= deadline:
                    raise RuntimeError('USB 重连超时，请插回原接口后手动开启')
                if self.device_id() is not None:
                    self.cv.wait_for(lambda: self.closing or not self.recovering, timeout=.5)
                    if self.device_id() is not None:
                        break
                self.cv.wait(.4)
            if self.recovering:
                self.recovering = False
                self.error = ''
            return True

    def capture(self):
        cap = None
        config = None
        try:
            if self.demo:
                source = cv2.imread(str(BASE/'samples'/(self.name+'.jpg')))
                if source is None:
                    import numpy as np
                    source = np.full((480,640,3),100,np.uint8)
            while True:
                with self.cv:
                    if self.closing:
                        break
                    rev, mode, profile = self.rev, self.mode, self.profile
                w,h = size(mode,profile)
                fps = PROFILES[profile][2]
                starting = config != (w,h,fps)
                if starting:
                    if not self.demo:
                        if cap is not None:
                            cap.release()
                            time.sleep(.25)
                        device = self.device_id()
                        cap = cv2.VideoCapture(int(self.path) if self.path.isdigit() else self.path, cv2.CAP_V4L2)
                        if not cap.isOpened():
                            raise RuntimeError('相机不可用，请检查路径和设备占用')
                        for prop,val in [(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*'MJPG')),
                                         (cv2.CAP_PROP_FRAME_WIDTH,w),(cv2.CAP_PROP_FRAME_HEIGHT,h),
                                         (cv2.CAP_PROP_FPS,fps),(cv2.CAP_PROP_BUFFERSIZE,1)]:
                            cap.set(prop,val)
                    config = (w,h,fps)
                if self.demo:
                    time.sleep(1/fps)
                    img = cv2.resize(source,(w,h))
                    cv2.putText(img,'DEMO '+time.strftime('%H:%M:%S'),(6,20),0,.5,(0,150,255),2)
                else:
                    try:
                        ok,img = cap.read()
                    except cv2.error:
                        ok = False
                    if not ok and self.path.startswith('/dev/cam_') and device != self.device_id():
                        cap.release()
                        cap = config = None
                        if mode != 'raw' or starting:
                            raise RuntimeError('USB 已断开，请插回原接口后重新开启任务')
                        self.recover_usb(rev)
                        continue
                    if not ok and starting and self.on_start_failure:
                        cap.release()
                        cap = config = None
                        if self.on_start_failure(self, rev):
                            # Allow a running scanner to close and renegotiate USB.
                            time.sleep(.55)
                            continue
                    if not ok:
                        raise RuntimeError('取帧失败，请降低分辨率或关闭一路后重试')
                    if mode!='raw' and img.shape[:2]!=(h,w):
                        raise RuntimeError('相机不支持识别所需的 {}x{}'.format(w,h))
                now = clock()
                with self.cv:
                    if rev!=self.rev:
                        continue
                    if not self.stamp:
                        start,count = now,0
                    count += 1
                    if now-start>=1:
                        self.fps = round(count/(now-start),1)
                        start,count = now,0
                    self.stamp = now
                    self.latest = img
                    self.resolution = '{}×{}'.format(img.shape[1],img.shape[0])
                    self.cv.notify_all()
        except Exception as exc:
            with self.cv:
                self.error = str(exc)
        finally:
            if cap is not None:
                cap.release()
            with self.cv:
                self.active = self.closing = False
                self.rev += 1
                self.latest = self.marked = None
                self.jpeg.clear()
                self.mode = 'raw'
                self.result = ''
                self.done = False
                self.fps = 0
                self.analysis_ms = None
                self.cv.notify_all()

    def analyze(self):
        prev = task = None
        last_rev = -1
        while True:
            with self.cv:
                self.cv.wait_for(lambda: self.rev!=last_rev or (self.latest is not None and
                    self.latest is not prev and self.mode!='raw' and not self.done))
                if self.rev!=last_rev:
                    task = prev = None
                    last_rev = self.rev
                    window, count = clock(), 0
                if self.mode=='raw' or self.latest is None:
                    continue
                prev,mode,opts,policy = self.latest,self.mode,self.options,self.policy
            try:
                if task is None:
                    task = Task(mode,opts)
                # Keep the loaded model and refined calibration across voting rounds.
                zone = mode.startswith('zone')
                if zone and task.done:
                    fitted = task.t.last_autofit_ok
                    task.t.reset()
                    task.t.last_autofit_ok = fitted
                    task.done = False
                started = clock()
                view,result = task.run(prev)
                elapsed = round(1000*(clock()-started), 1)
                complete = task.done or (mode in ('avoid','material','digits','qr') and result!='等待目标或判稳')
                debug = list(task.t.last_details) if mode.startswith('zone') else []
                with self.cv:
                    if self.rev==last_rev:
                        count += 1
                        now = clock()
                        if now-window >= 1:
                            self.analysis_fps = round(count/(now-window), 1)
                            window, count = now, 0
                        self.analysis_ms = elapsed
                        self.marked = view
                        self.done = complete and policy=='single'
                        if self.done:
                            self.jpeg.pop(1, None)
                        self.confirmed = complete
                        if complete:
                            self.rounds += 1
                        if complete or not self.rounds or mode=='qr':
                            self.result,self.debug = result,debug
                        self.cv.notify_all()
                if task.done and not zone:
                    task = None
            except Exception as exc:
                with self.cv:
                    if self.rev==last_rev:
                        self.error,self.done = '识别失败 · '+str(exc),True
            # Budget a full cycle, leaving CPU time for capture under load.
            period = .14 if mode.startswith('zone') or mode=='digits' else (.08 if mode in ('qr','material') else .04)
            with self.cv:
                if self.rev == last_rev and not self.done:
                    self.cv.wait_for(lambda: self.rev != last_rev or self.closing,
                                     timeout=max(.035 if period == .14 else .008, period-(clock()-started)))

    def subscribe(self, kind, delta):
        with self.cv:
            self.readers[kind] += delta
            if not self.readers[kind]:
                self.jpeg.pop(kind, None)
            self.cv.notify_all()

    def encode(self):
        last = [None, None]
        due = [0, 0]
        generation = None
        while True:
            with self.cv:
                while True:
                    if generation != self.rev:
                        generation = self.rev
                        last, due = [None, None], [0, 0]
                    now = clock()
                    ready = []
                    for i, image in enumerate((self.latest, self.marked)):
                        if not self.readers[i]:
                            last[i] = None
                        elif image is not None and (image is not last[i] or i not in self.jpeg):
                            ready.append((due[i], i))
                    if ready:
                        deadline, kind = min(ready)
                        if deadline <= now:
                            break
                    self.cv.wait(deadline-now if ready else None)
                source = self.marked if kind else self.latest
                w,_,fps,q = PROFILES[self.profile]
                due[kind] = now + 1/fps
            img = source
            if img.shape[1]>w:
                img = cv2.resize(img,(w,round(img.shape[0]*w/img.shape[1])))
            ok,buf = cv2.imencode('.jpg',img,[cv2.IMWRITE_JPEG_QUALITY,q])
            data = buf.tobytes() if ok else None
            with self.cv:
                if data and generation==self.rev and self.readers[kind]:
                    last[kind] = source
                    self.jpeg[kind] = data
                    self.jpeg_seq[kind] += 1
                    self.cv.notify_all()
            del img, source, image
