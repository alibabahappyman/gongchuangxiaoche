"""One tracker per camera and selected task. No serial output."""
import cv2
import math
from pathlib import Path
from vision_modules import (align, boundary, claw, material, obstacle, ring,
                            ringdigit, stacking, turntable, yolo_ring, task_parser)

BASE = Path(__file__).resolve().parent
MODES = {
    'front': {'once':'单次扫码', 'qr':'连续扫码'},
    'obstacle': {'zone1':'一区 YOLO+透视定位', 'zone2':'二区 YOLO+透视定位',
                 'avoid':'近距 HSV 试验检测'},
    'down': {'material':'物料识别', 'ring':'圆环定位', 'digits':'数字识别',
             'coarse7':'7 粗调','fine7':'7 细调','empty':'空环三位定位', 'fine':'圆环精标', 'align':'圆盘对中',
             'turn':'转盘顺序', 'claw':'抓取判稳', 'stack':'码垛识别',
             'map':'码垛分布', 'center':'码垛对中', 'find':'按色查找', 'yaw':'偏航角'}
}
COLORS = dict(red='红',yellow='黄',blue='蓝',green='绿',black='黑',light_blue='浅蓝')


def target_options(code, batch, index, color):
    if code:
        parsed = task_parser.parse_task_code(code)
        if not parsed or not all(c in material.CODE_TO_COLOR for c in code.replace('+','')):
            raise ValueError('任务码格式应为 156+123+516+231')
        colors = parsed['batch'+str(batch)]['colors']
        return colors, colors[index-1]
    return None, color


class Task:
    def __init__(self, mode, options):
        self.mode = mode
        options = options.copy()
        params = options.pop('ring7', None)
        self.batch, self.color = target_options(**options)
        self.done = False
        self.t = None
        if mode in ('qr','once'):
            try:
                from vision_modules.qrcode import decode_qrcode
                self.decode = decode_qrcode
            except (ImportError, OSError):
                decoder = cv2.QRCodeDetector()
                self.decode = lambda img: decoder.detectAndDecode(img)[0]
        elif mode.startswith('zone'):
            from vision_modules.bev import BevDetector
            self.t = BevDetector(*(str(BASE / f) for f in
                                   ('best.onnx','ipm_zone1.json','ipm_zone2.json')))
            self.t.set_zone(int(mode[-1]))
            if self.t.H[self.t.zone] is None:
                raise ValueError('缺少起停区标定')
        elif mode in ('coarse7','fine7'):
            self.t = ring.RingTracker()
            self.t.set_mode('digit')
            self.t.digit_phase = mode[:-1]
            if params is None:
                from vision_modules.ring_settings import read
                params = read(Path('/home/jetson/pm_vision/config/ring7.json'))
            self.t.apply_digit_settings(params)
            self.last_xy = None
        elif mode in ('ring','empty','fine'):
            self.t = ring.RingTracker()
            self.t.set_mode(dict(ring='material',empty='digit',fine='hires')[mode])
        elif mode in ('stack','map'):
            self.t = stacking.StackingTracker()
            self.t.set_mode('single' if mode=='stack' else 'stack_map')
        elif mode=='yaw':
            self.t = stacking.StackCenterTracker()
            self.angle = boundary.BoundaryTracker()
        elif mode=='claw':
            self.t = claw.DualZoneClaw()
            self.t.set_zones((1,2) if options['index']==1 else self.t.ZONES_WITH_LEFT)
        elif mode=='turn':
            if not self.batch:
                raise ValueError('转盘顺序需要先填任务码')
            self.t = turntable.TurntableTracker()
        elif mode=='digits' and yolo_ring._get_session() is None:
            raise RuntimeError('数字模型加载失败，请检查 onnxruntime')
        elif mode in ('find','center','align'):
            self.t = dict(find=stacking.StackFindTracker,center=stacking.StackCenterTracker,
                          align=align.AlignTracker)[mode]()

    def run(self, img):
        m, t = self.mode, self.t
        view = img.copy()
        result = None
        if m in ('qr','once'):
            result = self.decode(img)
            if result:
                self.done = m=='once'
                cv2.putText(view,str(result)[:40],(12,36),0,.75,(50,250,110),2)
        elif m=='avoid':
            d = obstacle.detect_obstacle(img)
            obstacle.draw_obstacle(view, det=d)
            if d:
                result = '{} · {} · 面积 {}'.format(d['side'],'危险' if d['danger'] else '已检测',d['area'])
        elif m.startswith('zone'):
            t.update(img)
            from vision_modules import bev
            bev.draw(view,t)
            if t.result is not None:
                result = '格号 '+str(t.result) if len(t.result) else '未发现障碍'
        elif m=='material':
            ds = material.detect_materials(img)
            material.draw_detections(view,ds)
            result = ' / '.join('{} ({}, {})'.format(COLORS[d['color']],d['x'],d['y']) for d in ds)
        elif m=='digits':
            ds = yolo_ring.detect(img)
            yolo_ring.draw_detections(view,ds)
            result = ' / '.join("{} ({}, {})".format(d['digit'],d['x'],d['y']) for d in ds)
        elif m in ('coarse7','fine7'):
            out = t.update(img)
            if t.digit_boxes:
                yolo_ring.draw_detections(view, t.digit_boxes)
            pts = t.digit_candidates
            centers = [(x,y) for digit,x,y,_ in pts if digit == 2]
            xy = centers[0] if len(centers)==1 else None
            delta = '—'
            if xy and self.last_xy:
                delta = '({:+d}, {:+d})'.format(xy[0]-self.last_xy[0],xy[1]-self.last_xy[1])
            self.last_xy = xy
            info = '稳定 {}/{} · 尝试 {}/{} · 2号帧间位移 {} px'.format(
                t._digit_stable,t.digit_stable_frames,t.attempts,t.max_attempts,delta)
            info += '\n' + ('  '.join('{}号 ({}, {})'.format(d,x,y) for d,x,y,_ in pts) or '未检测到数字')
            if out is not None:
                d,x,y,_ = out[1]
                info += '\n预计回包 {:04d}{:04d}{}'.format(x,y,d)
                self.done = True
            elif t.attempts >= t.max_attempts:
                info += '\n未判稳 · 预计失败回包 000000000'
                self.done = True
            elif m=='fine7' and sorted(p[0] for p in pts)!=[1,2,3]:
                info += ' · 需各出现一次 1、2、3'
            elif not xy:
                info += ' · 需要唯一的 2 号'
            return view, info
        elif m in ('ring','empty','fine'):
            result = t.update(img)
            ring.draw_ring(view,t)
        elif m=='claw':
            result = t.update(img,self.color,batch_colors=self.batch)
            for i,z in enumerate(t.ZONES):
                claw.draw_claw(view,t.trackers[z],z,self.color,hud_y=400+36*i)
        elif m=='turn':
            result = t.update(img,self.batch)
            turntable.draw_turntable(view,t,self.batch)
        elif m=='find':
            result = t.update(img,self.color)
            stacking.draw_stackfind(view,t,self.color)
        elif m=='yaw':
            t.update(img)
            deg = t.tri_angle
            stacking.draw_stackcenter(view,t)
            if deg is None:
                pts = sorted(ringdigit.find_digit_positions(cv2.cvtColor(img,cv2.COLOR_BGR2GRAY)),key=lambda p:p[0])
                if len(pts)>=3:
                    x,y = pts[0][:2]
                    a,b = pts[-1][:2]
                    cv2.line(view,(int(x),int(y)),(int(a),int(b)),(0,255,255),2)
                    deg = math.degrees(math.atan2(b-y,a-x))
            yaw = self.angle.update(dict(angle_deg=deg) if deg is not None else None)
            if yaw is not None:
                result = '{:.2f}°'.format(yaw)
        else:
            result = t.update(img)
            dict(stack=stacking.draw_stacking,map=stacking.draw_stacking,
                 center=stacking.draw_stackcenter,align=align.draw_align)[m](view,t)
        if result is None or str(result)=='':
            return view, '等待目标或判稳'
        if m not in ('material','avoid','qr','once','digits'):
            self.done = True
        if m in ('ring','fine','align','stack','center','find') and isinstance(result,str) and len(result)==9 and result.isdigit():
            result = '像素中心 ({}, {}) · {}'.format(int(result[:4]),int(result[4:8]),result)
        return view,str(result)[:256]
