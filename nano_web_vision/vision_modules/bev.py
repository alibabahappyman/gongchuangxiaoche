# -*- coding: utf-8 -*-
"""
工创赛·智能搬运 —— 视觉模块:障碍区格子定位(俯视相机 + YOLO + IPM)
=============================================================================
【功能】机器人到启停区后, 俯视相机(障碍区相机, 标定用 /dev/video1)拍场地,
    YOLO 找黑圆柱 → 框底部中心 → 单应矩阵换算 mm → 查 5x5 格号(G00~G24),
    串口回报给主控: 数量 + 各障碍所在格号。

【坐标约定】场地 2400x2400mm, 原点(0,0)左下角, X 右 Y 上。
    EDGES = [0, 550, 1000, 1400, 1850, 2400]  (非均匀 5x5)
    格号 G<列><行>: 列=X 档序号(0~4), 行=Y 档序号(0~4)。
    zone1/zone2 相机各看一条对角线, 各有一套标定:
        ipm_zone1.json / ipm_zone2.json (toushi.py + verify_zone*.py 标定生成)

【主控交互】(主控告诉视觉当前 zone, 本模块不猜)
    主控发 'p'                      -> 进入障碍区检测任务
    主控发 '1' / '2' (p激活期间)    -> 选 zone1 / zone2, 视觉立即检测并发结果
    每次选 zone 后: YOLO 检测多帧稳定 → 发一次报文 → 锁定; 主控发 'r' 重开。

【报文】9 字符(FF+9+FE 框架由 comm 负责):
    '0' + '00000000'      = 无障碍(首字符0即数量0)
    '<n><G1><G2>...000'   = n 根柱子(1~4), 每格 2 字符 'Gxy'
    例: 2 根, G13 和 G02 -> "2G13G02000"
    >4 根按置信度取前 4(比赛不会超过 4)。

【依赖】Jetson 上装不了新版 ultralytics(python3.6), 这里用 onnxruntime
    加载导出的 ONNX 权重(best.onnx), 电脑上 ultralytics 导出:
        yolo export model=best.pt format=onnx opset=12
    若 Jetson 能装 ultralytics 则优先直接 YOLO('best.pt')(见 _load_model)。

对外接口:
    BevDetector(model_path, zone1_json, zone2_json)
        set_zone(1 或 2)                  选标定
        update(frame) -> 报文字符串或None  多帧稳定后返回报文(锁到 reset)
        reset()                           主控重开时调
        draw(display)                     调试画框+格号
=============================================================================
"""
import os
import json
import cv2
import numpy as np
from collections import Counter
try:
    from vision_modules import bev_autofit
except ImportError:            # 直接以模块方式导入(bev_autofit 同目录)
    import bev_autofit

EDGES = [0, 550, 1000, 1400, 1850, 2400]
FIELD = 2400

# 禁行格(规则书格号): 物料区中心格, 小车不走, 柱子落在这些格不计数不上报
EXCLUDE_GRIDS = (6, 8, 16, 18)

# ---- 检测/稳定参数 ----
CONF_THRES = 0.5      # YOLO 置信度阈值
STABLE_FRAMES = 5     # (旧连续判定参数, 保留兼容; 判定已改多数票, 见下)
STABLE_WINDOW = 10    # ★多数票滑动窗口(2026-12-20): 最近 N 帧的格号集合
STABLE_VOTES = 6      # ★窗口内某集合出现≥M次即认定稳定(偶发跳变被淹没)
EDGE_BUFFER_MM = 30   # ★格边界缓冲带(mm): 点距分界线<此值时倾向多数归属
MAX_OBST = 4          # 最多报 4 根
INPUT_SIZE = 640      # ONNX 输入边长(导出 imgsz=640)
MAX_SCAN_ATTEMPTS = 150   # 扫描帧数上限, 达到仍不稳 -> 发失败报文 900000000


def grid_num(x_mm, y_mm):
    """mm -> 规则书格号数字(0~24); 场地外返回 None。
    我们标定系: 原点左下, X向右, Y向上。
    规则书格号: 原点在启停区1(图右上角), X档向左递增, Y档向下递增,
    格号 = 5*X档 + Y档 -> 需镜像: X档=4-我们X档, Y档=4-我们Y档。
    实测验证: 我们G12(X1,Y2)->规则G17, 我们G21(X2,Y1)->规则G13。"""
    if not (0 <= x_mm <= FIELD and 0 <= y_mm <= FIELD):
        return None
    xi = yi = -1
    for i in range(5):
        lo, hi = EDGES[i], EDGES[i + 1]
        if lo <= x_mm < hi or (i == 4 and x_mm == hi):
            xi = i
        if lo <= y_mm < hi or (i == 4 and y_mm == hi):
            yi = i
    if xi < 0 or yi < 0:
        return None
    return (4 - xi) * 5 + (4 - yi)


class _YoloONNX:
    """最小 ONNX YOLOv8 推理(纯 numpy 后处理, 不依赖 ultralytics)。"""
    def __init__(self, onnx_path, input_size=INPUT_SIZE, conf=CONF_THRES):
        import onnxruntime as ort
        so = ort.SessionOptions()
        so.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        prov = ['CUDAExecutionProvider', 'CPUExecutionProvider']
        self.sess = ort.InferenceSession(onnx_path, so, providers=prov)
        self.input_name = self.sess.get_inputs()[0].name
        self.size = input_size
        self.conf = conf

    def detect(self, bgr):
        """返回 [(cx, cy, w, h, conf), ...] 像素坐标(原图尺度)。"""
        H, W = bgr.shape[:2]
        r = self.size / max(H, W)
        nw, nh = int(W * r), int(H * r)
        img = cv2.resize(bgr, (nw, nh))
        canvas = np.full((self.size, self.size, 3), 114, np.uint8)
        canvas[:nh, :nw] = img
        x = canvas[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        out = self.sess.run(None, {self.input_name: x})[0]   # (1, 4+nc, 8400)
        pred = out[0].T                                      # (8400, 5)
        # 新版导出可能已带 sigmoid; 按 v8 标准: [cx,cy,w,h, cls...]
        obj = pred[:, 4]
        keep = obj >= self.conf
        pred = pred[keep]
        if len(pred) == 0:
            return []
        # 简单 NMS(按分数排序贪心)
        order = np.argsort(-pred[:, 4])
        pred = pred[order]
        boxes = []
        while len(pred):
            b = pred[0]
            boxes.append(b)
            if len(pred) == 1:
                break
            rest = pred[1:]
            cx1, cy1 = b[0] - b[2] / 2, b[1] - b[3] / 2
            cx2, cy2 = b[0] + b[2] / 2, b[1] + b[3] / 2
            rx1 = np.maximum(cx1, rest[:, 0] - rest[:, 2] / 2)
            ry1 = np.maximum(cy1, rest[:, 1] - rest[:, 3] / 2)
            rx2 = np.minimum(cx2, rest[:, 0] + rest[:, 2] / 2)
            ry2 = np.minimum(cy2, rest[:, 1] + rest[:, 3] / 2)
            inter = np.maximum(0, rx2 - rx1) * np.maximum(0, ry2 - ry1)
            iou = inter / (b[2] * b[3] + rest[:, 2] * rest[:, 3] - inter + 1e-9)
            pred = rest[iou < 0.45]
        # 映射回原图坐标
        res = []
        for b in boxes:
            cx, cy, w, h, s = b[:5]
            res.append((cx / r, cy / r, w / r, h / r, float(s)))
        return res


def to_payload(grids):
    """规则书格号数字列表(0~24) -> 9 字符报文。
    例 [17, 13] -> '211730000' (首字符=数量, 之后每格两位数字)
    确认无障碍       -> '000000000'
    扫描失败/不可靠  -> '900000000' (由 scan_failed() 生成)
    超过 4 根按置信度取前 4。"""
    n = len(grids)
    if n == 0:
        return '000000000'
    body = ''.join('%02d' % g for g in grids[:MAX_OBST])
    s = '%d%s' % (n, body)
    return (s + '000000000')[:9]


def scan_failed():
    """扫描达上限仍不稳定/结果不可靠 -> 失败报文。"""
    return '900000000'


class BevDetector:
    def __init__(self, model_path, zone1_json, zone2_json):
        self.model = _load_model(model_path)
        self.H = {}
        self.calib_size = {}
        for z, p in ((1, zone1_json), (2, zone2_json)):
            h, sz = self._load_H(p)
            self.H[z] = h
            self.calib_size[z] = sz
        self.zone = 1
        self.reset()
        self.autofit = True       # 格线自动纠偏开关(每帧尝试, 失败用原H)
        self.H_fit_count = 0      # 调试: 纠偏成功次数
        self._res_set = False     # 进 k/l 时是否已把相机切到标定分辨率(vision_main 用)

    @staticmethod
    def _load_H(path):
        """返回 (H_px2mm 或 None, 标定图尺寸(W,H) 或 None)。
        标定在 1280x720 图上做的, 运行帧若分辨率不同须先缩放像素坐标。"""
        if not os.path.exists(path):
            print('  [bev] 警告: 标定文件不存在', path)
            return None, None
        with open(path, encoding='utf-8') as f:
            data = json.load(f)
        H = np.float32(data['H_px2mm']) if 'H_px2mm' in data else None
        size = tuple(data.get('img_size', (1280, 720)))
        return H, size

    def set_zone(self, z):
        if z in (1, 2) and z != self.zone:
            self.zone = z
            self.reset()
            self._res_set = False   # 换 zone 重切一次相机分辨率(vision_main 用)

    def reset(self):
        self.hist = []            # 最近每帧的格号集合(排序后 tuple)
        self._stable = None
        self._count = 0
        self.result = None        # 确认后的格号列表(锁定)
        self._sent = False
        self.scan_attempts = 0
        self.last_boxes = []      # 调试画图: 最近一帧 [(cx,cy,w,h,conf,grid)]
        self.last_details = []    # 网页调试: 每个 YOLO 框的透视结果与过滤原因
        self.last_autofit_ok = False  # 本次扫描是否已成功自动纠偏过

    def _detect_once(self, frame):
        """单帧: 格线自动纠偏 -> YOLO -> 底部中心 -> mm -> 格号列表。"""
        dets = self.model.detect(frame)
        H = self.H[self.zone]
        # ---- 格线自动纠偏: 用实测格线交点修正 H(失败保持原H) ----
        if self.autofit and H is not None and not self.last_autofit_ok:
            try:
                H_new, _ = bev_autofit.refine_H(
                    frame, H, self.calib_size[self.zone])
            except Exception as e:
                if self.H_fit_count == 0:
                    print('  [bev] 纠偏异常(忽略, 用原H):', e)
                H_new = None
            if H_new is not None:
                self.H[self.zone] = H_new
                H = H_new
                self.H_fit_count += 1
                self.last_autofit_ok = True   # 一次成功即够(结果锁定前不再重标)
        grids, dbg = [], []
        if H is None:
            self.last_boxes = []
            self.last_details = []
            return grids
        # 标定是在 calib_size 分辨率图上做的; 运行帧分辨率不同则按比例缩放
        calW, calH = self.calib_size[self.zone]
        fh, fw = frame.shape[:2]
        sx = float(calW) / fw
        sy = float(calH) / fh
        details = []
        for cx, cy, w, h, s in dets:
            bx, by = cx * sx, (cy + h / 2.0) * sy   # 底部中心, 缩放到标定分辨率
            p = cv2.perspectiveTransform(
                np.float32([[[bx, by]]]), H)[0, 0]
            g = grid_num(p[0], p[1])
            detail = dict(px=[round(float(cx)), round(float(cy + h / 2.0))],
                          mm=[round(float(p[0])), round(float(p[1]))],
                          confidence=round(float(s), 2), grid=g,
                          reason='outside' if g is None else
                                 'excluded' if g in EXCLUDE_GRIDS else
                                 'duplicate' if g in grids else 'valid')
            details.append(detail)
            # ★边界缓冲(2026-12-20): 点距格分界线<EDGE_BUFFER_MM 时属于骑线
            #   模糊区, 单帧归属不可靠——交给上层多数票消解(每帧如实报本帧格号,
            #   多数帧的归属会在投票中胜出)。这里只做日志标注, 不强行改判。
            if g is not None:
                xoff = min(abs(p[0] - e) for e in EDGES)
                yoff = min(abs(p[1] - e) for e in EDGES)
                if xoff < EDGE_BUFFER_MM or yoff < EDGE_BUFFER_MM:
                    g = g   # 骑线点: 保持本帧判定, 由多数票定夺
            if g in EXCLUDE_GRIDS:
                # 禁行格(06/08/16/18): 不计数不上报, 视为该格无障碍
                print('  [bev调试] px(%.0f,%.0f) conf%.2f -> G%02d (禁行格, 忽略)'
                      % (cx, cy, s, g))
                dbg.append((cx, cy, w, h, s, None))
                continue
            print('  [bev调试] px(%.0f,%.0f) conf%.2f -> mm(%.0f,%.0f) -> G%02d'
                  % (cx, cy, s, p[0], p[1], g if g is not None else -1))
            dbg.append((cx, cy, w, h, s, g))
            if g is not None and g not in grids:
                grids.append(g)
        self.last_boxes = dbg
        self.last_details = details
        return grids[:MAX_OBST]

    def update(self, frame):
        """每帧喂俯视图。稳定后返回报文字符串并锁定; 未稳/无结果返回 None。
        ★多数票判定(2026-12-20): 柱子骑格线时 IPM 毫米坐标微抖 → 格号集合
        在邻格间翻转(实测 G05/G10), 旧的"连续N帧完全一致"永远凑不齐 →
        8s 兜底误发全零。改为滑动窗口多数票: 最近 W 窗内出现≥M 次的集合
        即认定稳定, 偶发跳变被多数票淹没。"""
        if self.result is not None:
            return None                        # 已锁定(发报由 vision_main 管)
        self.scan_attempts += 1
        grids = self._detect_once(frame)
        key = tuple(sorted(grids))
        self.hist.append(key)
        if len(self.hist) > STABLE_WINDOW:
            self.hist.pop(0)
        # 多数票: 窗口内出现最多的集合, 次数≥STABLE_VOTES 即锁定
        if len(self.hist) >= STABLE_VOTES:
            counts = {}
            for k in self.hist:
                counts[k] = counts.get(k, 0) + 1
            best = max(counts, key=counts.get)
            if counts[best] >= STABLE_VOTES:
                self._stable = best
                self.result = list(best)
                return to_payload(self.result)
        return None

    @property
    def attempts(self):
        return self.scan_attempts

    @property
    def sent(self):
        return self._sent


def _load_model(path):
    if path.endswith('.onnx'):
        return _YoloONNX(path)
    try:
        from ultralytics import YOLO
        return YOLO(path)
    except ImportError:
        raise RuntimeError(
            'Jetson 无 ultralytics 且 %s 不是 onnx。'
            '在电脑上: yolo export model=best.pt format=onnx opset=12' % path)


def draw(display, det):
    """调试: 画检测框+格号+稳定计数, 并把25格中心投影回画面(品红字)。
    品红 Gxx = 系统认为该格中心在画面里的位置, 摆柱子对着它放可验证标定。"""
    H = det.H[det.zone]
    if H is not None:
        fh, fw = display.shape[:2]
        calW, calH = det.calib_size[det.zone]
        sx, sy = fw / float(calW), fh / float(calH)   # mm->运行帧像素
        Hinv = np.linalg.inv(H)
        for xi in range(5):
            for yi in range(5):
                rule = (4 - xi) * 5 + (4 - yi)
                mx = (EDGES[xi] + EDGES[xi + 1]) / 2.0
                my = (EDGES[yi] + EDGES[yi + 1]) / 2.0
                p = cv2.perspectiveTransform(
                    np.float32([[[mx, my]]]), Hinv)[0, 0]
                px, py = int(p[0] * sx), int(p[1] * sy)
                if 0 <= px < fw and 0 <= py < fh:
                    cv2.putText(display, '%02d' % rule, (px - 14, py + 5),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                                (255, 0, 255), 1)
    for cx, cy, w, h, s, g in det.last_boxes:
        x1, y1 = int(cx - w / 2), int(cy - h / 2)
        x2, y2 = int(cx + w / 2), int(cy + h / 2)
        cv2.rectangle(display, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.putText(display, '%s %.2f' % (g or '?', s), (x1, y1 - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    if det.result is not None:
        cv2.putText(display, 'LOCKED: ' + ','.join(str(g) for g in det.result), (8, 460),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    else:
        cv2.putText(display, 'stable %d/%d zone%d fit%s' %
                    (det._count, STABLE_FRAMES, det.zone,
                     'ok%d' % det.H_fit_count if det.last_autofit_ok else 'no'),
                    (8, 460),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 255), 2)
    return display
