# -*- coding: utf-8 -*-
"""
工创赛·智能搬运 —— 视觉模块:圆盘对准(盘心定位)
=============================================================================
【目的】小车开到转盘抓取位后,STM32 发指令,视觉检测圆盘圆心像素坐标,
    按 9 字符 f"{cx:04}{cy:04}0" 发回。主控用 transfer_position_wukuai()
    把像素偏差换算成物理位移,驱动小车微调(TX/TY 目标值写在主控侧)。

【算法】(2026-09-16 标定图 align_calib.png 验证, 补光灯下稳定单解)
    1. 灰度 + GaussianBlur(9,9) σ2
    2. HoughCircles(dp=1, minDist=250, param1=110, param2=45,
                    minRadius=140, maxRadius=220)  ← 半径窗按现场标定调
       取最大的圆 = 盘外圆
    3. 用圆周边缘覆盖度验证候选圆; Hough 失败或外沿证据不足时返回 None

【分工约定】(2026-09-15 与主控确认)
    视觉只发原始像素坐标, 不做像素→物理换算——
    主控 transfer_position_wukuai 已有 bilichi(distance) 公式和偏移基准。
    主控 TX/TY 目标常数需现场重标(金牌的 322/165 是他们的相机, 不通用)。

【标定流程】(现场)
    1. 车摆到"完美抓取位"(人眼确认圆盘在爪子正中)
    2. 视觉拍一帧记下此时盘心像素 → 写进主控 TX/TY
    3. 之后每次停车视觉报盘心, 主控算 (TX-cx, TY-cy) → 物理微调

对外接口:
    detect_disc_center(frame) -> dict {'cx','cy','r','dx','dy','method'} 或 None
        dx/dy = 盘心 - 画面中心(调试参考, 主控不依赖)
    AlignTracker   逐帧稳定状态机
        update(frame) -> 9字符 或 None
        reset()
=============================================================================
"""
import cv2
import numpy as np
import time
from collections import deque

# ---- HoughCircles 参数(640x480, 2026-09-16 标定图验证) ----
HOUGH_DP = 1
HOUGH_MINDIST = 250        # 只允许一个圆 → 直接排除双解
HOUGH_PARAM1 = 110          # Canny 高阈值(盘边缘对比度高, 110 足够)
HOUGH_PARAM2 = 45           # 圆心累加器阈值(越大越严; 现场误检时调大)
HOUGH_PARTIAL_PARAM2 = 40   # 外圆被画面裁切时, 首次失败才放宽候选阈值
DISC_MIN_R = 140            # 半径窗: 盘半径≈171px@当前安装高度, ±50 余量
DISC_MAX_R = 220

# ---- 稳定性参数 ----
STABLE_FRAMES = 5           # 连续N帧盘心抖动<POS_THRESHOLD 才算稳
POS_THRESHOLD = 10          # px, 两帧盘心距离小于此算同位置
MAX_ATTEMPTS = 60           # 找不到盘的重试上限(帧), 超了由调度方发兜底
MAX_SCAN_SECONDS = 6.0      # x 指令最长检测时间, 不随相机帧率变化
STABLE_SECONDS = 0.5        # 连续半秒盘心和半径都稳定才回坐标


def _outer_arc_support(edges, cx, cy, r):
    """检查候选圆周上有多少分散的真实边缘; 画面外的弧不计入分母。"""
    h, w = edges.shape
    visible = supported = 0
    angles = []
    for i in range(72):
        a = 2 * np.pi * i / 72
        x = int(round(cx + r * np.cos(a)))
        y = int(round(cy + r * np.sin(a)))
        if x < 5 or y < 5 or x >= w - 5 or y >= h - 5:
            continue
        visible += 1
        if np.any(edges[y - 4:y + 5, x - 4:x + 5]):
            supported += 1
            angles.append(i)
    if visible < 20 or supported < 16 or supported < visible * 0.45:
        return 0.0
    # 边缘点至少覆盖150°, 防止只用短弧/背景直线推断一个虚假圆心。
    gaps = [(angles[(j + 1) % len(angles)] - angles[j]) % 72
            for j in range(len(angles))]
    if 72 - max(gaps) < 30:
        return 0.0
    return supported / float(visible)

IMPLEMENTED = True
HINT = '圆盘对准: 车停到抓取位后发指令, 视觉报盘心像素坐标'


from . import align_settings


def detect_disc_center(frame, tuning=None):
    """
    【单帧】检测圆盘圆心。
    返回 {'cx','cy','r','dx','dy','method'} 或 None。
        cx/cy   盘心像素坐标
        r       盘半径(px)
        dx/dy   盘心-画面中心(调试用; 主控用的是自己算的 TX/TY 差)
        method  'hough'(经过外圆弧验证)
    """
    H, W = frame.shape[:2]
    ccx, ccy = W // 2, H // 2

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (9, 9), 2)

    edges = None
    p = align_settings.active if tuning is None else tuning
    for param2 in dict.fromkeys((p['votes'], p['partial'])):
        circles = cv2.HoughCircles(
            blur, cv2.HOUGH_GRADIENT, dp=HOUGH_DP, minDist=HOUGH_MINDIST,
            param1=HOUGH_PARAM1, param2=param2,
            minRadius=p['low'], maxRadius=p['high'])
        if circles is None:
            continue
        if edges is None:
            edges = cv2.Canny(blur, 55, 110)
        candidates = []
        for c in circles[0]:
            cx, cy, r = float(c[0]), float(c[1]), float(c[2])
            support = _outer_arc_support(edges, cx, cy, r)
            if support > 0:
                candidates.append((support, cx, cy, r))
        if candidates:
            _, cx, cy, r = max(candidates)
            return {'cx': int(round(cx)), 'cy': int(round(cy)), 'r': int(round(r)),
                    'dx': int(round(cx - ccx)), 'dy': int(round(cy - ccy)),
                    'method': 'hough'}
    return None


class AlignTracker:
    """
    圆盘对准状态机。用法: 每帧 update(frame),
    半秒内圆心和半径均稳定后返回 9字符 f"{cx:04}{cy:04}0"。
    第9位 '0' 是占位色号——对准报的是位置不是物料, 主控按指令类型解析。
    """
    def __init__(self, stable_frames=STABLE_FRAMES, pos_threshold=POS_THRESHOLD,
                 max_attempts=MAX_ATTEMPTS):
        self.stable_frames = stable_frames
        self.pos_threshold = pos_threshold
        self.max_attempts = max_attempts
        self.reset()

    def reset(self):
        self._last_center = None
        self._stable_count = 0
        self.result = None
        self._sent = False
        self.scan_attempts = 0
        self._last_det = None      # 最近一帧检测(dict, 供调试显示)
        self._history = deque()
        self._scan_started = None

    def update(self, frame):
        if self.result is not None:
            return self.result     # 已锁定, 只发一次

        self.scan_attempts += 1
        now = time.monotonic()
        if self._scan_started is None:
            self._scan_started = now
        det = detect_disc_center(frame)
        self._last_det = det

        if det is None:
            self._history.clear()
            self._stable_count = 0
            return None

        self._history.append((now, det['cx'], det['cy'], det['r']))
        while self._history and now - self._history[0][0] > 0.7:
            self._history.popleft()
        xs = [p[1] for p in self._history]
        ys = [p[2] for p in self._history]
        rs = [p[3] for p in self._history]
        if max(max(xs) - min(xs), max(ys) - min(ys), max(rs) - min(rs)) > self.pos_threshold:
            self._history.clear()
            self._history.append((now, det['cx'], det['cy'], det['r']))
        self._stable_count = len(self._history)
        if self._stable_count >= self.stable_frames and \
                now - self._history[0][0] >= STABLE_SECONDS:
            self.result = f"{int(np.median(xs)):04}{int(np.median(ys)):04}0"
            return self.result
        return None

    @property
    def attempts(self):
        return self.scan_attempts

    @property
    def timed_out(self):
        return self._scan_started is not None and \
            time.monotonic() - self._scan_started >= MAX_SCAN_SECONDS


def draw_align(display, tracker):
    """把盘心检测结果画到 display: 检出的圆 + 画面中心十字 + 偏差文字。"""
    H, W = display.shape[:2]
    ccx, ccy = W // 2, H // 2
    cv2.drawMarker(display, (ccx, ccy), (255, 0, 0), cv2.MARKER_CROSS, 20, 1)

    if tracker is None:
        return display

    det = tracker._last_det
    if det is not None:
        color = (0, 0, 255) if det['method'] == 'hough' else (0, 255, 255)
        if det['r'] > 0:
            cv2.circle(display, (det['cx'], det['cy']), det['r'], color, 2)
        cv2.drawMarker(display, (det['cx'], det['cy']), color,
                       cv2.MARKER_TILTED_CROSS, 16, 2)
        cv2.putText(display, f"({det['cx']},{det['cy']}) d=({det['dx']},{det['dy']})",
                    (det['cx'] - 60, det['cy'] + det['r'] + 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

    info = [
        f'align: stable={tracker._stable_count}/{tracker.stable_frames}  '
        f'attempts={tracker.attempts}',
    ]
    if tracker.result is not None:
        info.append(f'OK -> {tracker.result}')
    for i, t in enumerate(info):
        cv2.putText(display, t, (8, 460 + i * 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    return display
