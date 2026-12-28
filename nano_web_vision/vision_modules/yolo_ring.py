# -*- coding: utf-8 -*-
"""
工创赛·智能搬运 —— 视觉模块:色环数字 YOLO 检测(1/2/3 定位+分类合一)
=============================================================================
【为什么有这个模块】原链路 ringdigit.find_digit_positions(黑字法定位)+
recognize_digit(CNN 分类) 在背景有黑块杂质时会定位错位(弱特征=黑块,
Otsu 分不开)。YOLOv8n 用 106 张真板图训练(mAP50=0.995), 检测即分类,
逐个检测不依赖 3 个同框, 背景杂质天然过滤。ring.py 状态机不动,
只把"怎么找数字"换成本模块。

【模型】ring_yolo.onnx (yolov8n, imgsz=480, 3 类: 1/2/3)
    云训练: 矩池云 4090, 120 epochs, 数据 D:/code/hardware/ring_dataset_yolo
    输出 (1, 7, 4725): 4(box cx,cy,w,h 像素@480) + 3(cls 已 sigmoid)

对外接口(对齐 ringdigit, 供 ring.py._update_digit 换用):
    detect(frame) -> list[{'digit','conf','x','y','w','h'}]   单帧全部检测
    find_digit_positions(frame) -> list[(digit, cx, cy, r)]    空板找数字位
        ★与 ringdigit.find_digit_positions 返回形状不同: 首元素是【位号
        1/2/3】(YOLO 直接分类出来), 不再需要 recognize_digit 二次确认。
        r = 框宽高均值//2 (等效半径, 裁 ROI/画框用)。
    DigitTrackerY  连续 N 帧同结果才算稳(照 DigitTracker 思路, 稳的是
        "整帧 3 位集合"或单块), update(frame) -> list[(digit,cx,cy,r)] 或 None
    draw_detections(display, dets)   画框+数字+置信度
    MODEL_PATH / is_ready()          模型文件检查
=============================================================================
"""
import os
import threading
import time
import cv2
import numpy as np

try:
    import onnxruntime as ort
    _HAS_ORT = True
except ImportError:
    _HAS_ORT = False

# ---- 模型参数(与云训练命令一致, 不可乱改) ----
INPUT_SIZE = 480          # 训练 imgsz=480
NUM_CLASSES = 3
CLASSES = (1, 2, 3)       # 类别索引 0/1/2 -> 位号 1/2/3
CONF_THRESHOLD = 0.5      # 检测置信度阈值(训练 val P=0.98, 0.5 稳)
NMS_THRESHOLD = 0.45      # NMS IoU 阈值

# ---- 稳定确认参数(照 ringdigit 思路) ----
STABLE_FRAMES = 5         # 连续 N 帧结果一致才算稳
MAX_SCAN_ATTEMPTS = 90

# ---- 模型路径 ----
_HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_PATH = os.path.join(_HERE, 'ring_yolo.onnx')

IMPLEMENTED = True
HINT = '色环数字YOLO: 检测即分类(定位+认数字合一), 替代黑字法+CNN'


_session = None
_model_missing_warned = False
_session_lock = threading.Lock()
_preload_thread = None


def is_ready():
    """模型+onnxruntime 是否可用(调度器可据此降级回 ringdigit 链路)。"""
    return _HAS_ORT and os.path.exists(MODEL_PATH)


def _get_session():
    """懒加载 ONNX session。缺失/失败返回 None(只警告一次, 不抛不卡)。"""
    global _session, _model_missing_warned
    if _session is not None:
        return _session
    # 后台预加载与首次'7'可能同时到来, 只允许创建一份 session。
    with _session_lock:
        if _session is not None:
            return _session
        if not _HAS_ORT:
            if not _model_missing_warned:
                print('  [色环YOLO] onnxruntime 未安装, YOLO 链路不可用')
                _model_missing_warned = True
            return None
        if not os.path.exists(MODEL_PATH):
            if not _model_missing_warned:
                print(f'  [色环YOLO] 模型未找到 {MODEL_PATH}')
                _model_missing_warned = True
            return None
        try:
            # Nano CPU: 多线程数沿用现场已验证配置。
            try:
                so = ort.SessionOptions()
                so.intra_op_num_threads = 3
                _session = ort.InferenceSession(
                    MODEL_PATH, sess_options=so,
                    providers=['CPUExecutionProvider'])
            except Exception:
                _session = ort.InferenceSession(
                    MODEL_PATH, providers=['CPUExecutionProvider'])
            return _session
        except Exception as e:
            if not _model_missing_warned:
                print(f'  [色环YOLO] 模型加载失败: {e}')
                _model_missing_warned = True
            return None


def preload_async():
    """在后台提前创建一次 ONNX session; 后续'7'复用同一份。"""
    global _preload_thread
    if not is_ready() or _session is not None:
        return False
    if _preload_thread is not None and _preload_thread.is_alive():
        return False

    def _load():
        started = time.monotonic()
        if _get_session() is not None:
            print(f'  [色环YOLO] 预加载完成 ({time.monotonic() - started:.2f}s)')

    _preload_thread = threading.Thread(target=_load, name='ring-yolo-preload', daemon=True)
    _preload_thread.start()
    print('  [色环YOLO] 指令4已回包, 后台预加载中')
    return True


def reset_warn():
    global _model_missing_warned
    _model_missing_warned = False


# =============================================================================
# letterbox 前处理 + 后处理
# =============================================================================
def _letterbox(bgr):
    """等比缩放 BGR 图到 480x480, 灰边填充。返回 (blob, scale, dx, dy):
    scale=缩放比, dx/dy=左边/上边 padding 像素(反算原图坐标用)。"""
    H, W = bgr.shape[:2]
    scale = min(INPUT_SIZE / W, INPUT_SIZE / H)
    nw, nh = int(round(W * scale)), int(round(H * scale))
    resized = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    dx = (INPUT_SIZE - nw) // 2
    dy = (INPUT_SIZE - nh) // 2
    canvas = np.full((INPUT_SIZE, INPUT_SIZE, 3), 114, dtype=np.uint8)
    canvas[dy:dy + nh, dx:dx + nw] = resized
    # BGR->RGB, HWC->NCHW, /255
    blob = canvas[:, :, ::-1].transpose(2, 0, 1).astype(np.float32) / 255.0
    return blob[None], scale, dx, dy


def _postprocess(out, scale, dx, dy, conf=CONF_THRESHOLD, nms=NMS_THRESHOLD):
    """(1,7,N) 原始张量 -> 检测列表(原图坐标)。
    行 0-3: cx,cy,w,h(480 图像素); 行 4-6: 三类分数(已 sigmoid)。"""
    dets = []
    pred = out[0]                      # (7, N)
    boxes = pred[:4]                   # (4, N)
    scores_all = pred[4:4 + NUM_CLASSES]   # (3, N)
    cls_ids = np.argmax(scores_all, axis=0)
    confs = scores_all[cls_ids, np.arange(scores_all.shape[1])]
    keep = confs >= conf
    if not keep.any():
        return dets
    boxes = boxes[:, keep]
    confs = confs[keep]
    cls_ids = cls_ids[keep]
    # cx,cy,w,h -> xyxy(480 图)
    xyxy = np.empty_like(boxes)
    xyxy[0] = boxes[0] - boxes[2] / 2
    xyxy[1] = boxes[1] - boxes[3] / 2
    xyxy[2] = boxes[0] + boxes[2] / 2
    xyxy[3] = boxes[1] + boxes[3] / 2
    # NMS(cv2 要 (N,4) 左上右下 + 分数列表)
    b = xyxy.T.copy()                  # (K, 4) float32
    b[:, [0, 2]] -= dx
    b[:, [1, 3]] -= dy
    b /= scale                         # 反算原图坐标
    idxs = cv2.dnn.NMSBoxes(
        [list(map(float, v)) for v in b],
        [float(c) for c in confs],
        conf, nms)
    for i in np.array(idxs).flatten():
        x1, y1, x2, y2 = b[i]
        dets.append({
            'digit': CLASSES[int(cls_ids[i])],
            'conf': float(confs[i]),
            'x': int((x1 + x2) / 2), 'y': int((y1 + y2) / 2),
            'w': int(x2 - x1), 'h': int(y2 - y1),
        })
    return dets


# =============================================================================
# 对外主接口
# =============================================================================
def detect(frame, conf=CONF_THRESHOLD, nms=NMS_THRESHOLD):
    """
    【对外主接口·单帧】BGR 整图 -> 全部数字检测。
    返回 list[{'digit':1/2/3, 'conf':float, 'x','y','w','h'(像素框)}],
    按位号升序。模型缺失/无检测返回 [](空表, 不返回 None 方便 len 判断)。
    """
    sess = _get_session()
    if sess is None:
        return []
    blob, scale, dx, dy = _letterbox(frame)
    out = sess.run(None, {sess.get_inputs()[0].name: blob})[0]
    dets = _postprocess(out, scale, dx, dy, conf, nms)
    dets.sort(key=lambda d: d['digit'])
    return dets


def find_digit_positions(frame):
    """
    【对外接口·空板找数字位】对齐 ringdigit.find_digit_positions 的位置:
    返回 list[(digit, cx, cy, r)] 按 1/2/3 升序。r=框宽高均值//2(等效半径,
    画框/裁 ROI 用)。模型不可用返回 []。
    """
    dets = detect(frame)
    return [(d['digit'], d['x'], d['y'], max(4, (d['w'] + d['h']) // 4))
            for d in dets]


class DigitTrackerY:
    """
    数字位稳定确认(照 ringdigit.DigitTracker 思路): 连续 STABLE_FRAMES 帧
    检测结果一致(同位号集合+每位中心抖动<R)、且每帧置信度达标 -> 确认锁定。
    update(frame) -> list[(digit,cx,cy,r)](确认) 或 None(还没稳)。
    一个实例管一次确认, 下次 reset() 再跑。
    """
    POS_TOL = 25          # 同一位跨帧中心抖动容忍(像素, 与 ring.py DIGIT_POS_TOL 一致)

    def __init__(self, stable_frames=STABLE_FRAMES, pos_tol=POS_TOL,
                 max_attempts=MAX_SCAN_ATTEMPTS):
        self.stable_frames = stable_frames
        self.pos_tol = pos_tol
        self.max_attempts = max_attempts
        self.result = None
        self.scan_attempts = 0
        self._last = None       # 上一帧 (digit,cx,cy,r) 列表
        self._same = 0
        self.last_dets = []     # 最近一帧原始检测(画框用)

    def reset(self):
        self.result = None
        self.scan_attempts = 0
        self._last = None
        self._same = 0
        self.last_dets = []

    @staticmethod
    def _match(a, b, tol):
        """两组 (digit,cx,cy,r) 是否"同结果": 位号集合相同且对应中心抖动<tol。"""
        if a is None or b is None or len(a) != len(b):
            return False
        for (d1, x1, y1, _), (d2, x2, y2, _) in zip(a, b):
            if d1 != d2 or abs(x1 - x2) > tol or abs(y1 - y2) > tol:
                return False
        return True

    def update(self, frame):
        if self.result is not None:
            return self.result   # 已确认, 锁定
        self.scan_attempts += 1
        dets = detect(frame)
        self.last_dets = dets
        if not dets:
            return None          # 空帧不清计数(防抖动, 同 ringdigit 思路)
        cur = [(d['digit'], d['x'], d['y'], max(4, (d['w'] + d['h']) // 4))
               for d in dets]
        if self._match(cur, self._last, self.pos_tol):
            self._same += 1
        else:
            self._same = 1
        self._last = cur
        if self._same >= self.stable_frames:
            self.result = cur
            return cur
        return None


def draw_detections(display, dets, color=(0, 200, 255)):
    """把检测框+数字+置信度画到 display。dets 是 detect() 的返回。"""
    for d in dets:
        x1 = d['x'] - d['w'] // 2
        y1 = d['y'] - d['h'] // 2
        cv2.rectangle(display, (x1, y1), (x1 + d['w'], y1 + d['h']),
                      color, 2)
        cv2.putText(display, f"{d['digit']}({d['conf']:.2f})",
                    (x1, y1 - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
        cv2.circle(display, (d['x'], d['y']), 3, color, -1)
    return display
