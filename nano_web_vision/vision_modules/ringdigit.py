# -*- coding: utf-8 -*-
"""
工创赛·智能搬运 —— 视觉模块:色环中心数字识别(1/2/3)
=============================================================================
★这是金牌方案【没有】的功能, 需自写(2026-08-30 与用户确认)。

【为什么需要】比赛规则(比赛规则提取.txt L117-118): 圆环中间标有数字, 物料
放置时应按任务码要求放置在对应位置。任务码第2组=batch1三物料分别放几号位,
第4组=batch2三物料分别放几号位。例 156+123: 第一批红/黑/浅蓝依次放 1/2/3 号位。
所以视觉必须读出色环中心的数字(1/2/3), 才能告诉机械臂"这是几号位"。

【为什么只认 1/2/3】用户确认: 1-6 是二维码扫出的颜色编号, 真正印在色环中间
要识别的数字只有 1/2/3(每个区 3 个放置位)。4/5/6 是 6 环评分档位不是印的数字。

【方案】OpenCV 提 ROI + 小 CNN 分类(不是 YOLO)。理由: 任务本质是 3 类分类,
且环心位置已由 ring.py 的 HoughCircles 定位好, YOLO 的检测步骤是重复劳动。
CNN 用合成数据训初始模型, 装车拿真色环板数据微调。

【接入方式】并入 7/8 色环任务(不单开指令): ring.py 找到环心后, 顺带裁中心
ROI 喂本模块认数字, 一帧出"坐标+颜色+环号"。报文从 9 字符扩到 10 字符
f"{x:04}{y:04}{color}{ring_no}", 协议包长改动留装车跟队友对齐(见 comm.py)。

【CNN 输入】32x32 灰度。3 类(1/2/3)。模型 ONNX, 用 onnxruntime 推理。
   ★模型文件 ring_digit_cnn.onnx 现在还没有(要训练), 推理接口在模型缺失时
     优雅降级: 返回 None + 打印提示, 不抛异常不卡死色环流程。装车训好放进
     vision_modules/ 即可。

对外接口:
    find_digit_positions(gray) -> list[(cx, cy, r)]
        【空板定位】在空色环板灰度图上找 3 个数字位(黑字法)。★先认数字再放
        物料(放物料会盖住数字), 所以定位在空板上做, 不依赖 ring.py 的物料圆。
    recognize_digit(frame, cx, cy, r) -> {'digit':1/2/3, 'conf':float} 或 None
        单帧: 在 (cx,cy) 裁 ROI 喂 CNN。cx/cy/r 来自 find_digit_positions。
    DigitTracker               环号稳定确认状态机(连续N帧同数字)
        update(frame, cx, cy, r) -> int(1/2/3) 或 None
        reset()
    draw_digit(display, tracker, cx, cy, r)   画 ROI框+数字+置信度
=============================================================================
"""
import os
import cv2
import numpy as np

try:
    import onnxruntime as ort
    _HAS_ORT = True
except ImportError:
    _HAS_ORT = False

# ---- CNN 输入参数 ----
DIGIT_INPUT_SIZE = 32          # 32x32 灰度
DIGIT_CLASSES = (1, 2, 3)      # 只认 1/2/3(色环中间印的放置位号)

# ---- ROI 裁取参数 ----
# 环心数字相对定位半径 r 的比例。
# ★空板定位(ringdigit.find_digit_positions 给的黑字块等效半径, 实测≈68px):
#   黑字块已含一点白底余量, 用 0.95 裁刚好框住数字+少量白底。
# ROI 半边长 = clip(ROI_SCALE * r, ROI_MIN_HALF, ROI_MAX_HALF)。
# ★ROI_MAX_HALF 提到 80: 真实数字块 r≈68, 0.95*68≈65, 不能被 60 截断(截断会切掉半个数字)。
ROI_SCALE = 0.95
# ROI 最小/最大像素半边长, 防止 r 过小裁出几个像素 / 过大裁进色环圈
ROI_MIN_HALF = 10
ROI_MAX_HALF = 80

# ---- 稳定性参数(照 ring.py 双阈值思路, 这里只稳数字) ----
STABLE_FRAMES = 5              # 连续N帧同数字才算稳
CONF_THRESHOLD = 0.6           # CNN 置信度低于此值不采纳(防低置信抖动)
MAX_SCAN_ATTEMPTS = 90         # 扫不到/不稳的重试上限, 超了让调度方发兜底

# ---- 空板数字位定位参数(黑字法) ----
# 数字是【黑字白底】。找白底会和背景白色连成片; 找黑字(gray<=THRESH)则每个数字
# 是一团离散黑笔画, 实测极稳定(3 个块面积 9000~11000px, 长宽比≈1)。
# ★阈值用 Otsu 自适应(2026-08-30 改): 原 BLACK_THRESH=80 在真色环板上把数字切没
# (真图 mean=96, otsu_t=92, 80 太死), 换 Otsu 跟着曝光漂。
# ★去掉固定 BAND_Y(原 [230,440]): 真图数字在 y~200, 不在原波段内, 全被滤掉。
#   改用行聚类(find_row)自动挑"y 相近的 >=3 个候选"作为数字行。
BLACK_CLOSE_K = 9           # 闭运算核: 把同一数字笔画连成一团(★k9 真图实测最稳:
                            #   k4/k5 笔画没连上, 碎成 <4000 面积小块被滤掉)
BLACK_OPEN_K = 3            # 开运算核: 去小噪点
POS_AREA_MIN = 1500         # 与当前 Nano 现场数字区域阈值一致
POS_AREA_MAX = 16000        # 上限: 排除过大背景块
POS_ASPECT_MAX = 1.4        # 长宽比上限(数字块近似正方形)
POS_DEDUP = 50              # 中心距<此值算同块碎片
ROW_Y_TOL = 60              # 行聚类 y 容差: 同一数字行 cy 跨度<=此值归一组


# ---- 模型路径 ----
_HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_PATH = os.path.join(_HERE, 'ring_digit_cnn.onnx')

IMPLEMENTED = True
HINT = '色环数字: 需先按7找到环内物料, 再认环心数字(1/2/3)。模型未训练时降级跳过'


# =============================================================================
# 模型加载(单例, 懒加载)
# =============================================================================
_session = None
_model_missing_warned = False


def _get_session():
    """懒加载 ONNX 推理 session。模型缺失返回 None(只警告一次)。"""
    global _session, _model_missing_warned
    if _session is not None:
        return _session
    if not _HAS_ORT:
        if not _model_missing_warned:
            print('  [色环数字] onnxruntime 未安装, 数字识别降级跳过(装车: pip install onnxruntime)')
            _model_missing_warned = True
        return None
    if not os.path.exists(MODEL_PATH):
        if not _model_missing_warned:
            print(f'  [色环数字] 模型未找到 {MODEL_PATH}, 数字识别降级跳过(跑 train_ring_digit.py 训练)')
            _model_missing_warned = True
        return None
    try:
        _session = ort.InferenceSession(MODEL_PATH, providers=['CPUExecutionProvider'])
        return _session
    except Exception as e:
        if not _model_missing_warned:
            print(f'  [色环数字] 模型加载失败: {e}, 降级跳过')
            _model_missing_warned = True
        return None


def reset_warn():
    """调度器切换任务时调用, 允许下次模型缺失再警告一次(换个场景重新提示)。"""
    global _model_missing_warned
    _model_missing_warned = False


# =============================================================================
# 空板数字位定位(黑字法)
# =============================================================================
def find_digit_positions(gray):
    """
    【对外接口】在【空色环板】灰度图上找 3 个数字位中心。

    原理: 数字是黑字白底。Otsu 自适应取黑像素(替代原硬编码 BLACK_THRESH=80,
    跟曝光漂), 闭运算把同一数字的笔画连成一团, 连通域里面积 4000~16000、
    长宽比<1.4 的块是候选; 再用行聚类(替代原固定 BAND_Y)自动挑 y 相近的 3 个
    作为数字行——空板上 3 个数字一字排开, y 跨度小。

    入参: gray —— BGR 全图转的灰度图。
    返回: list[(cx, cy, r_equiv, ww, hh, area, aspect)] 按从左到右; 不足 3 个
          时返回找到的全部。r_equiv = max(块宽,块高)//2, 作为 crop_digit_roi 的 r。
    """
    # 1) Otsu 自适应阈值(THRESH_BINARY_INV: 黑像素=255), 替代固定 BLACK_THRESH
    _, bw = cv2.threshold(gray, 0, 255,
                          cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    # 2) 形态学: 闭运算连笔画(★k9 真图实测: k4/k5 笔画碎开被滤), 开运算去噪
    k_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                        (BLACK_CLOSE_K, BLACK_CLOSE_K))
    bw = cv2.morphologyEx(bw, cv2.MORPH_CLOSE, k_close)
    k_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                       (BLACK_OPEN_K, BLACK_OPEN_K))
    bw = cv2.morphologyEx(bw, cv2.MORPH_OPEN, k_open)

    # 3) 连通域 + area/aspect 过滤(不再用固定 BAND_Y, 改下面行聚类挑行)
    n, labels, stats, cent = cv2.connectedComponentsWithStats(bw, 8)
    cands = []
    for i in range(1, n):
        x, y, ww, hh, area = stats[i]
        cx, cy = int(cent[i][0]), int(cent[i][1])
        if area < POS_AREA_MIN or area > POS_AREA_MAX:
            continue
        aspect = max(ww, hh) / max(1, min(ww, hh))
        if aspect > POS_ASPECT_MAX:
            continue
        r_equiv = max(ww, hh) // 2
        cands.append((cx, cy, r_equiv, ww, hh, area, aspect))

    # 4) 中心去重(<POS_DEDUP 算同块碎片, 取面积大的)
    dedup = []
    for c in cands:
        too_close = False
        for k in range(len(dedup)):
            if abs(dedup[k][0] - c[0]) < POS_DEDUP and \
               abs(dedup[k][1] - c[1]) < POS_DEDUP:
                if c[5] > dedup[k][5]:
                    dedup[k] = c
                too_close = True
                break
        if not too_close:
            dedup.append(c)

    # 5) 行聚类: 在候选里找 y 相近(跨度<=ROW_Y_TOL)且 >=3 个的一组, 取 y 跨度
    #    最小的那组作为数字行(替代原固定 BAND_Y)。不足 3 返回全部(按 x 排序)。
    row = _find_row(dedup, ROW_Y_TOL)
    if row:
        row.sort(key=lambda c: c[0])   # 按 x: 左到右
        return row
    # 行聚类没找到 3 个一行: 回退返回所有去重候选(按 x), 调用方自行判断
    dedup.sort(key=lambda c: c[0])
    return dedup


def _find_row(cands, y_tol):
    """在候选里找同一行(y 跨度<=y_tol)的 >=3 个, 取面积最大的 3 个按 x 排序返回。"""
    if len(cands) < 3:
        return []
    cs = sorted(cands, key=lambda c: c[1])   # 按 y
    best_group = None
    best_span = 1e9
    for i in range(len(cs)):
        group = [cs[i]]
        for j in range(i + 1, len(cs)):
            if cs[j][1] - cs[i][1] <= y_tol:
                group.append(cs[j])
            else:
                break
        if len(group) >= 3:
            span = group[-1][1] - group[0][1]
            if span < best_span:
                best_span = span
                best_group = group
    if best_group is None:
        return []
    # 同一行可能 >3 个(噪点/碎片), 取面积最大的 3 个再按 x 排序
    if len(best_group) > 3:
        best_group = sorted(best_group, key=lambda c: c[5], reverse=True)[:3]
    best_group.sort(key=lambda c: c[0])
    return best_group


# =============================================================================
# ROI 裁取 + 预处理
# =============================================================================
def crop_digit_roi(frame, cx, cy, r, scale=ROI_SCALE,
                   min_half=ROI_MIN_HALF, max_half=ROI_MAX_HALF):
    """
    在环心 (cx,cy) 裁一个正方形 ROI, 供 CNN 认数字。
    ROI 半边长 = clip(scale*r, min_half, max_half)。
    返回 (roi_gray, half, x0, y0) 或 None(裁出空块)。
    x0,y0 是 ROI 左上角在全图的坐标(画框用)。
    """
    half = int(scale * r)
    half = max(min_half, min(max_half, half))
    H, W = frame.shape[:2]
    x0 = max(0, cx - half)
    y0 = max(0, cy - half)
    x1 = min(W, cx + half)
    y1 = min(H, cy + half)
    if x1 - x0 < 8 or y1 - y0 < 8:
        return None   # 裁太小, 没法认
    roi = frame[y0:y1, x0:x1]
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    return gray, half, x0, y0


def _preprocess(gray):
    """ROI 灰度图 -> CNN 输入 (1,1,32,32) float32 归一化。

    ★与 train_ring_digit.py.preprocess 必须一字不差(否则训练/推理分布错位)。
    步骤: CLAHE 拉对比度(淡笔画变清晰) -> 缩 32x32 INTER_AREA -> /255 归一化 -> NCHW。
    CLAHE 解决位3对比度低 conf=0.609 的问题, 同时让训练(手拖框,光照不一)和
    推理(算法裁,固定机位)的对比度分布对齐。
    """
    # 1) CLAHE: 自适应直方图均衡, 把淡笔画拉清晰(位3的根因)
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(4, 4))
    g = clahe.apply(gray)
    # 2) 缩到统一尺寸; INTER_AREA 缩小抗锯齿
    g = cv2.resize(g, (DIGIT_INPUT_SIZE, DIGIT_INPUT_SIZE),
                   interpolation=cv2.INTER_AREA)
    # 3) 归一化到 [0,1]
    arr = g.astype(np.float32) / 255.0
    # 4) NCHW
    return arr.reshape(1, 1, DIGIT_INPUT_SIZE, DIGIT_INPUT_SIZE)


# =============================================================================
# 单帧识别
# =============================================================================
def recognize_digit(frame, cx, cy, r):
    """
    【对外主接口·单帧】在 (cx,cy) 裁 ROI 喂 CNN, 认 1/2/3。
    cx/cy/r 来自 find_digit_positions 在空板上定位出的数字位(空板定位,
    先认数字再放物料)。返回 {'digit':1/2/3, 'conf':float} 或 None(模型缺失/裁空/低置信)。
    """
    sess = _get_session()
    if sess is None:
        return None   # 模型缺失, 降级
    crop = crop_digit_roi(frame, cx, cy, r)
    if crop is None:
        return None
    gray, half, x0, y0 = crop
    inp = _preprocess(gray)
    # ONNX 前向
    out = sess.run(None, {sess.get_inputs()[0].name: inp})
    logits = out[0][0]               # (3,) 三类 logits
    # softmax 算置信度
    e = np.exp(logits - logits.max())
    probs = e / e.sum()
    idx = int(np.argmax(probs))
    conf = float(probs[idx])
    digit = DIGIT_CLASSES[idx]
    if conf < CONF_THRESHOLD:
        return None   # 低置信不采纳
    return {'digit': digit, 'conf': conf}


# =============================================================================
# 稳定确认状态机
# =============================================================================
class DigitTracker:
    """
    环号稳定确认(照 ring.py 双阈值思路, 这里只稳数字)。
    连续 STABLE_FRAMES 帧认出同一数字(且每帧置信度达标) -> 确认该数字。
    一个实例管「一次稳定确认」, 下次由调度器 reset() 后再跑。

    用法:
        t = DigitTracker()
        digit = t.update(frame, cx, cy, r)   # 每帧喂环心坐标
        # 返回 1/2/3(确认) 或 None(还没稳/模型缺失)
    """
    def __init__(self, stable_frames=STABLE_FRAMES, max_attempts=MAX_SCAN_ATTEMPTS):
        self.stable_frames = stable_frames
        self.max_attempts = max_attempts
        self.reset()

    def reset(self):
        self._hist = []            # 最近几帧认出的数字(含 None)
        self._last_digit = None    # 上一帧数字(防抖比较)
        self._same_count = 0       # 连续同数字计数
        self.result = None         # 确认后的数字 1/2/3
        self._sent = False
        self.scan_attempts = 0
        self._last_det = None      # 最近一帧单帧结果(供调试显示)
        self._last_crop = None     # 最近一帧 ROI 画框用 (x0,y0,half)

    def update(self, frame, cx, cy, r):
        """
        传入本帧图 + 环心坐标(来自 ring.py)。返回 1/2/3(确认) 或 None。
        模型缺失时永远返回 None(降级), 由调度方发兜底或跳过。
        """
        if self.result is not None:
            return self.result   # 已确认, 锁定

        self.scan_attempts += 1
        det = recognize_digit(frame, cx, cy, r)
        self._last_det = det

        # 记 ROI 框位置(不管 det 是否 None, 画框用)
        crop = crop_digit_roi(frame, cx, cy, r)
        if crop is not None:
            _, half, x0, y0 = crop
            self._last_crop = (x0, y0, half)

        if det is None:
            # 本帧没认出(模型缺/裁空/低置信): 不衰减也不清零(防丢帧抖动)
            self._hist.append(None)
            if len(self._hist) > self.stable_frames * 2:
                self._hist = self._hist[-self.stable_frames * 2:]
            return None

        digit = det['digit']
        self._hist.append(digit)
        if len(self._hist) > self.stable_frames * 2:
            self._hist = self._hist[-self.stable_frames * 2:]

        # 连续同数字计数
        if digit == self._last_digit:
            self._same_count += 1
        else:
            self._last_digit = digit
            self._same_count = 1

        # 连续 STABLE_FRAMES 帧同数字 -> 确认
        if self._same_count >= self.stable_frames:
            self.result = digit
            return digit

        return None

    @property
    def attempts(self):
        return self.scan_attempts


# =============================================================================
# 可视化
# =============================================================================
def draw_digit(display, tracker, cx, cy, r):
    """
    把色环数字识别状态画到 display: 环心 ROI 框 + 当前数字+置信度 + 稳定计数。
    tracker 可以是 None(只画提示)。cx/cy/r 是本帧环心(ring.py 的物料圆)。
    """
    if tracker is not None and tracker._last_crop is not None:
        x0, y0, half = tracker._last_crop
        cv2.rectangle(display, (x0, y0), (x0 + 2 * half, y0 + 2 * half),
                      (0, 200, 255), 1)
        det = tracker._last_det
        if det is not None:
            txt = f"{det['digit']}({det['conf']:.2f})"
        else:
            txt = '?'
        cv2.putText(display, txt, (x0, y0 - 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2)

    if tracker is None:
        return display

    info = [
        f'digit: stable={tracker._same_count}/{tracker.stable_frames}  '
        f'attempts={tracker.attempts}',
        f'cur={tracker._last_det["digit"] if tracker._last_det else None}',
    ]
    if tracker.result is not None:
        info.append(f'OK -> ring_no={tracker.result}')
    for i, t in enumerate(info):
        cv2.putText(display, t, (8, 340 + i * 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
    return display
