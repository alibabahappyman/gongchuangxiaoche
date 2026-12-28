"""Down-camera calibration. Keep drafts separate from live detection until commit."""
import base64
import copy
import datetime
import importlib.util
import json
import os
import secrets
import tempfile
import threading
from collections import OrderedDict
from pathlib import Path

import cv2
from vision_modules import material

FIELD = Path('/home/jetson/pm_vision')
COLORS = material.DETECT_COLORS
mutex = threading.Lock()
studio = None


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, str(path))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class Studio:
    def __init__(self, root):
        self.path = root/'config/material_color_thresholds.json'
        self.history = self.path.parent/'web-calibration-history'
        self.sampler = module('field_sampler', root/'color_sampler.py')
        self.preview = module('preview_material', material.__file__)
        self.frames = OrderedDict()
        self.editor = None
        self.reset()

    def reset(self):
        self.original = self.path.read_bytes() if self.path.exists() else None
        self.saved = copy.deepcopy(material.DEFAULT_RANGES)
        if self.original:
            self.saved.update(json.loads(self.original.decode())['ranges'])
        self.saved['black'] = copy.deepcopy(material.DEFAULT_RANGES['black'])
        self.ranges = copy.deepcopy(self.saved)
        self.samples = {c: [] for c in COLORS}
        self.undo = {c: [] for c in COLORS}
        self.version = secrets.token_hex(10)

    def versions(self):
        return sorted((p.stem for p in self.history.glob('*.json')), reverse=True)[:20]

    def commit(self):
        if (self.path.read_bytes() if self.path.exists() else None) != self.original:
            self.reset()
            raise ValueError('文件已在外部修改，已重新载入，请重新确认')
        if self.ranges == self.saved:
            raise ValueError('阈值没有变化')
        self.history.mkdir(parents=True, exist_ok=True)
        now = datetime.datetime.now()
        backup = self.history/(now.strftime('%Y-%m-%d_%H-%M-%S_%f')+'.json')
        with backup.open('xb') as f:
            f.write(self.original or json.dumps(dict(ranges=self.saved)).encode())
        data = json.loads(self.original.decode()) if self.original else {}
        data.update(ranges=self.ranges, saved_at=now.isoformat(timespec='seconds'))
        with tempfile.NamedTemporaryFile(dir=str(self.path.parent), delete=False) as f:
            tmp = Path(f.name)
            f.write(json.dumps(data, ensure_ascii=False, indent=2).encode())
            f.flush()
            os.fsync(f.fileno())
        try:
            os.replace(str(tmp), str(self.path))
        finally:
            if tmp.exists():
                tmp.unlink()
        material.COLOR_RANGES.update(copy.deepcopy(self.ranges))
        self.reset()
        for old in sorted(self.history.glob('*.json'), reverse=True)[20:]:
            try:
                old.unlink()
            except OSError:
                pass

    def edit(self, op, c, opts, image):
        if opts.get('version') != self.version:
            raise ValueError('草稿已更新，请重试')
        if op == 'save':
            self.commit()
            return
        if op == 'history':
            name = opts['name']
            if name not in self.versions():
                raise ValueError('历史版本不存在')
            data = json.loads((self.history/(name+'.json')).read_text())['ranges']
            self.ranges = copy.deepcopy(material.DEFAULT_RANGES)
            self.ranges.update(data)
            self.ranges['black'] = self.saved['black']
            self.samples = {k: [] for k in COLORS}
            self.undo = {k: [] for k in COLORS}
        elif op == 'discard':
            self.reset()
        elif c == 'black':
            raise ValueError('黑色按亮度动态判定')
        elif op == 'undo':
            if not self.undo[c]:
                raise ValueError('没有可撤销的修改')
            self.ranges[c], self.samples[c] = self.undo[c].pop()
        else:
            previous = (copy.deepcopy(self.ranges[c]), self.samples[c][:])
            if op == 'sample':
                rect = opts['rect']
                if len(rect)!=4 or any(type(x)!=int for x in rect):
                    raise ValueError('框选坐标无效')
                if len(self.samples[c]) >= 20:
                    raise ValueError('最多累计 20 次，请先清空当前色')
                cs = self.sampler
                sample = cs.sample_rect(cv2.cvtColor(image, cv2.COLOR_BGR2HSV), *rect)
                if sample is None:
                    raise ValueError('请框选更大区域')
                if c == 'red' and sample[0]>15 and sample[1]<155:
                    raise ValueError('未采到红色，请检查选色或取样位置')
                self.samples[c].append(sample)
                cs.g_state.update(samples=self.samples, ranges=self.ranges)
                cs.apply_bounds(c, cs.envelope(c))
            elif op == 'set':
                a,b,d,e,f,g = opts['values']
                if not all(type(v)==int for v in (a,b,d,e,f,g)) or not (
                        0<=a<=b<=180 and 0<=d<=e<=255 and 0<=f<=g<=255):
                    raise ValueError('阈值范围无效')
                if c == 'red':
                    if a>15 or b<155:
                        raise ValueError('红色区间无效')
                    self.ranges[c] = dict(lower1=[0,d,f],upper1=[a,e,g],
                                          lower2=[b,d,f],upper2=[180,e,g])
                else:
                    self.ranges[c] = dict(lower=[a,d,f],upper=[b,e,g])
            elif op in ('clear','default'):
                self.samples[c] = []
                self.ranges[c] = copy.deepcopy((self.saved if op=='clear' else material.DEFAULT_RANGES)[c])
            else:
                raise ValueError('标定操作无效')
            self.undo[c] = (self.undo[c]+[previous])[-40:]
        self.version = secrets.token_hex(10)

    def handle(self, cam, client, editable, opts):
        op, c = opts.get('op','view'), opts.get('color','red')
        if c not in COLORS:
            raise ValueError('未知颜色')
        with cam.cv:
            image, rev = cam.latest, cam.rev
            if not cam.active or cam.closing or image is None:
                raise ValueError('请先开启朝下相机')
        if editable and self.editor != client:
            self.reset()
            self.editor = client
        ref = opts.get('frame')
        if ref:
            item = self.frames.get((client,ref))
            if not item or item[0]!=rev:
                raise ValueError('冻结帧已过期，请恢复实时画面')
            image = item[1]
        if op != 'view':
            if not editable or (op=='sample' and not ref):
                raise ValueError('请用视觉管理员账号取得控制权后操作')
            self.edit(op,c,opts,image)
        changed = [k for k in COLORS if self.ranges[k]!=self.saved[k]]
        result = dict(version=self.version,editable=editable,ranges=self.ranges[c],
                      samples=len(self.samples[c]),undo=bool(self.undo[c]),changed=changed,saved=self.saved[c],
                      history=self.versions() if editable else [])
        if op!='view':
            return result
        if not ref:
            ref = secrets.token_hex(8)
            self.frames[client,ref] = (rev,image)
            keys = [k for k in self.frames if k[0]==client]
            for k in keys[:-2]:
                self.frames.pop(k)
            while len(self.frames)>16:
                self.frames.popitem(last=False)
        else:
            self.frames.move_to_end((client,ref))
        view = opts.get('view','raw')
        result.update(frame=ref,width=image.shape[1],height=image.shape[0])
        self.preview.COLOR_RANGES = self.ranges
        out = image
        if view in ('mask','binary'):
            hsv = cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
            mask = self.preview.build_mask(hsv,c,float(cv2.cvtColor(image,cv2.COLOR_BGR2GRAY).mean()))
            out = mask if view=='binary' else cv2.addWeighted(image,.24,cv2.bitwise_and(image,image,mask=mask),.76,0)
        elif view=='detect':
            out = cv2.resize(image,(640,480))
            ds = self.preview.detect_materials(out)
            self.preview.draw_detections(out,ds)
            result['detected'] = [d['color'] for d in ds]
        if out.shape[1]>800:
            out = cv2.resize(out,(800,round(out.shape[0]*800/out.shape[1])))
        ok, buf = cv2.imencode('.jpg',out,[cv2.IMWRITE_JPEG_QUALITY,80])
        if not ok:
            raise ValueError('预览生成失败')
        result['image'] = base64.b64encode(buf).decode()
        return result


def run(cam, client, editable, opts):
    global studio
    with mutex:
        if opts.get('tool') in ('circles', 'disc'):
            return circle_action(cam, client, editable, opts, FIELD/'config')
        if opts.get('tool') == 'ring7':
            return ring_action(cam, editable, opts, FIELD/'config')
        if studio is None:
            studio = Studio(FIELD)
        return studio.handle(cam, client, editable, opts)


def ring_action(cam, editable, opts, folder):
    from vision_modules import ring, ring_settings as settings
    path = folder/'ring7.json'
    history = folder/'ring7-history'
    saved = settings.read(path)
    op = opts.get('op', 'view')
    if op != 'view':
        if not editable:
            raise ValueError('请由持有控制权的视觉管理员操作')
        if saved != opts.get('base'):
            raise ValueError('比赛参数已变化，请重新读取')
        values = settings.validate(opts.get('params'))
        if op in ('fine7', 'coarse7'):
            target = dict(code='',batch=1,index=1,color='red',ring7=values)
            cam.configure('mode',dict(mode=op,profile=cam.profile,policy='single',target=target))
        elif op == 'save':
            if values == saved:
                raise ValueError('参数没有变化')
            history.mkdir(parents=True, exist_ok=True)
            stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')
            (history/(stamp+'.json')).write_text(json.dumps(saved))
            with tempfile.NamedTemporaryFile(dir=str(folder), delete=False, mode='w') as f:
                tmp = Path(f.name)
                json.dump(values, f)
                f.flush()
                os.fsync(f.fileno())
            try:
                os.replace(str(tmp),str(path))
            finally:
                if tmp.exists():
                    tmp.unlink()
            saved = values
        else:
            raise ValueError('未知操作')
    versions = sorted(history.glob('*.json'), reverse=True)[:20]
    return dict(saved=saved, defaults=settings.DEFAULT, limits=settings.LIMITS,
                editable=editable, yolo=ring._USE_YOLO_DIGIT,
                history=[dict(name=f.stem,params=settings.read(f)) for f in versions] if editable else [])

circle_frames = OrderedDict()


def circle_action(cam, client, editable, opts, folder):
    disc = opts.get('tool') == 'disc'
    if disc:
        from vision_modules import align, align_settings as cfg
        path = folder/'align.json'
        saved = cfg.read(path)
        current, defaults = saved, cfg.DEFAULT
    else:
        from vision_modules import circle_settings as cfg, stacking, claw
        task = opts.get('task')
        if not isinstance(task,str) or task not in cfg.DEFAULT:
            raise ValueError('未知物料任务')
        path = folder/'material_circles.json'
        saved = cfg.read(path)
        current, defaults = saved[task], cfg.DEFAULT[task]
    op = opts.get('op','view')
    with cam.cv:
        image, rev = cam.latest, cam.rev
        if not cam.active or cam.closing or image is None:
            raise ValueError('请先开启朝下相机')
    p = cfg.validate(current if op == 'view' and opts.get('params') is None else opts.get('params'))
    if op == 'save':
        if not editable:
            raise ValueError('请由持有控制权的视觉管理员保存')
        if opts.get('base') != current:
            raise ValueError('比赛参数已变化，请重新读取')
        if p == current:
            raise ValueError('参数没有变化')
        history = folder/('align-history' if disc else 'material-circles-history')
        history.mkdir(parents=True,exist_ok=True)
        stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')
        (history/(stamp+'.json')).write_text(json.dumps(saved,indent=2))
        if disc:
            saved = p
        else:
            saved[task] = p
        current = p
        tmp = None
        try:
            with tempfile.NamedTemporaryFile(dir=str(folder),delete=False,mode='w') as f:
                tmp = Path(f.name)
                json.dump(saved,f,indent=2)
                f.flush()
                os.fsync(f.fileno())
            os.replace(str(tmp),str(path))
        finally:
            if tmp and tmp.exists():
                tmp.unlink()
        cfg.active = saved
    elif op != 'view':
        raise ValueError('无效操作')
    result = dict(saved=current, defaults=defaults, limits=cfg.LIMITS, editable=editable)
    if op=='save':
        return result
    ref = opts.get('frame')
    if ref:
        item = circle_frames.get((client,ref))
        if not item:
            raise ValueError('冻结帧已过期，请恢复实时画面')
        image = item[1]
        circle_frames.move_to_end((client,ref))
    else:
        ref = secrets.token_hex(8)
        circle_frames[client,ref] = (rev,image)
        keys = [k for k in circle_frames if k[0]==client]
        for k in keys[:-2]:
            circle_frames.pop(k)
        while len(circle_frames)>16:
            circle_frames.popitem(last=False)
    img = cv2.resize(image,(640,480))
    out = img.copy()
    if disc:
        det = align.detect_disc_center(img, tuning=p)
        circles, hits = [], []
        if det:
            x,y,r = det['cx'],det['cy'],det['r']
            circles.append([x,y,r])
            cv2.circle(out,(x,y),r,(90,255,75),2)
            cv2.drawMarker(out,(x,y),(90,255,75),cv2.MARKER_CROSS,24,2)
            result['packet'] = '%04d%04d0' % (x,y)
    else:
        circles,hits = _material_overlay(img,out,task,p,stacking,claw)
    ok,buf = cv2.imencode('.jpg',out,[cv2.IMWRITE_JPEG_QUALITY,82])
    if not ok:
        raise ValueError('预览失败')
    result.update(frame=ref,image=base64.b64encode(buf).decode(),circles=circles,hits=hits,
                  native=image.shape[:2]==(480,640))
    return result


def _material_overlay(img,out,task,p,stacking,claw):
    zones = [(0,0,640,480)]
    ratio = material.ROI_RATIO if task=='material' else stacking.STACK_ROI_RATIO
    if task=='turn':
        zones = [claw.select_roi(i) for i in claw.DualZoneClaw.ZONES_WITH_LEFT]
        ratio = None
    circles, hits = [], []
    for x,y,w,h in zones:
        raw = []
        ds = material.detect_materials(img[y:y+h,x:x+w],tuning=p,roi_ratio=ratio,candidates=raw)
        a,b = int(w*(1-(ratio or 1))/2),int(h*(1-(ratio or 1))/2)
        cv2.rectangle(out,(x+a,y+b),(x+w-a-1,y+h-b-1),(215,170,90),1)
        for cx,cy,r in raw:
            circles.append([x+cx,y+cy,r])
            cv2.circle(out,(x+cx,y+cy),r,(0,185,255),1)
        for d in ds:
            cx,cy,r = int(d['x'])+x,int(d['y'])+y,int(d['r'])
            hits.append([cx,cy,r,d['color']])
            cv2.circle(out,(cx,cy),r,(90,255,75),2)
            cv2.drawMarker(out,(cx,cy),(90,255,75),cv2.MARKER_CROSS,12,2)
            cv2.putText(out,'r%d'%r,(cx,max(16,cy-r)),0,.5,(90,255,75),2)
    return circles,hits
