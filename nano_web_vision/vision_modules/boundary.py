# -*- coding: utf-8 -*-
"""
工创赛·智能搬运 —— 视觉模块:线校正(直线纠偏角度)
=============================================================================
从金牌 detect_boundary_line() 抽取【识别核心】,供调度器调用。
金牌原函数是自包含循环(自己开相机、自己发串口),这里只留"给一帧→算角度",
循环/稳定性确认/打包发送交给调度器。

【对应金牌函数】detect_boundary_line (zongchengxu20250724chusai.py 第887行)
【对应串口指令】"d"(色环检测的直线纠偏)
【相机】模组 朝下

【算法】(照金牌)
    1. ROI 裁中央(去掉边缘杂物),金牌用 0.1~0.9
    2. 灰度→高斯模糊→Canny(50,150)
    3. HoughLinesP 找直线, threshold=20, minLineLength=140, maxLineGap=10
    4. 每条线算角度 atan2(dy,dx), 用线段长度做权重, 加权平均
    5. 连续 3 次有效检测, 方差<=1.0 才算稳定
    6. 稳定后: 减 2.0° 校准, 限幅 ±9.9°
    7. 打包: f"000000{sign}{int}{dec}"  sign=1正/0负, int=整数位, dec=小数位
       例 +3.5° -> "000000 1 3 5" -> "000000135"
          -2.0° -> "000000 0 2 0" -> "000000020"

对外接口:
    detect_line_angle(frame) -> {'angle_deg', 'lines'} 或 None   单帧检测
    BoundaryTracker          稳定性确认(连续3次方差<=1.0)
    format_angle(angle)      角度打包成9字符(给 sink.send)
    FAIL_SIGNAL              检测失败的兜底串(复用 comm.FAIL_SIGNAL)
=============================================================================
"""
import cv2
import numpy as np

# ---- 金牌参数(照搬) ----
CANNY_TH1 = 50
CANNY_TH2 = 150
HOUGH_THRESHOLD = 20
MIN_LINE_LENGTH = 140
MAX_LINE_GAP = 10
ROI_TOP, ROI_BOTTOM = 0.1, 0.9
ROI_LEFT, ROI_RIGHT = 0.1, 0.9

# 稳定性参数(金牌: 3次有效检测, 方差<=1.0)
STABLE_SAMPLES = 3
VARIANCE_THRESHOLD = 1.0
ANGLE_CALIBRATION = 2.0   # 金牌减 2.0° 校准(原码 -2.0, 注释里写0.7, 用代码里的2.0)
ANGLE_LIMIT = 9.9         # 限幅 ±9.9°

IMPLEMENTED = True
HINT = '线校正: 把待校正直线放进C100中央视野'


def detect_line_angle(frame):
    """
    【对外主接口】给一帧图, 检测直线加权平均角度。
    返回 {'angle_deg': float, 'lines': [(x1,y1,x2,y2),...]} 或 None(没找到线)。
    """
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    h, w = gray.shape
    # ROI 裁中央
    roi = gray[int(h * ROI_TOP):int(h * ROI_BOTTOM),
               int(w * ROI_LEFT):int(w * ROI_RIGHT)]
    blurred = cv2.GaussianBlur(roi, (5, 5), 0)
    edges = cv2.Canny(blurred, CANNY_TH1, CANNY_TH2)
    lines = cv2.HoughLinesP(edges, 1, np.pi / 180, threshold=HOUGH_THRESHOLD,
                            minLineLength=MIN_LINE_LENGTH, maxLineGap=MAX_LINE_GAP)
    if lines is None:
        return None

    angles, weights, line_segs = [], [], []
    for line in lines:
        # OpenCV 版本兼容: HoughLinesP 返回 (N,1,4) 或 (N,4), 都压成一维取4个数
        x1, y1, x2, y2 = np.asarray(line).reshape(-1)[:4]
        x1, y1, x2, y2 = int(x1), int(y1), int(x2), int(y2)
        # ★角度归一化到 [0, 180): HoughLinesP 检出的线段【有方向】, 同一条线
        # 可能检出为 (x1,y1)->(x2,y2) 或反向, atan2 会差 180°(竖线 +90° vs -90°)。
        # 若不归一化, +90° 和 -90° 加权平均成 0° → 完全错。车道线接近竖直最易触发。
        # 线不分方向: 把角度映射到 [0,pi) 再加权平均。
        angle = np.arctan2(y2 - y1, x2 - x1)
        if angle < 0:
            angle += np.pi
        # 超过 pi 的情况(理论上归一化后不会, 兜底)
        if angle >= np.pi:
            angle -= np.pi
        length = np.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)
        angles.append(angle)
        weights.append(length)
        # ROI 内坐标还原到全图(画图用)
        off_x = int(w * ROI_LEFT)
        off_y = int(h * ROI_TOP)
        line_segs.append((x1 + off_x, y1 + off_y, x2 + off_x, y2 + off_y))

    total_w = sum(weights)
    avg_rad = sum(a * w for a, w in zip(angles, weights)) / total_w
    avg_deg = float(np.degrees(avg_rad))
    return {'angle_deg': avg_deg, 'lines': line_segs}


class BoundaryTracker:
    """
    稳定性确认(照金牌: 收集3次有效检测, 方差<=1.0 才算稳定)。
    用法和 MaterialTracker 一样: 每帧 update(), 返回稳定后的最终角度或 None。

    金牌原逻辑: 3次一组算方差, 不通过就 attempt_count++ 重来, 最多10组。
    这里改成: 维护最近 STABLE_SAMPLES 次有效检测, 一旦方差<=阈值就锁定输出。
    """
    def __init__(self, samples=STABLE_SAMPLES, var_thresh=VARIANCE_THRESHOLD,
                 max_attempts=10):
        self.samples = samples
        self.var_thresh = var_thresh
        self.max_attempts = max_attempts
        self.reset()

    def reset(self):
        self.results = []        # 最近的有效角度(度)
        self.attempts = 0        # 已尝试的组数(方差超了的次数)
        self._total_frames = 0   # 调用过 update 的总帧数(det=None 也算), 用于失败兜底
        self.confirmed = None    # 确认后的最终角度(度, 已校准+限幅)
        self._sent = False       # 是否已发过结果(确认后只发一次)

    def update(self, det):
        """
        传入 detect_line_angle 的结果(或 None)。
        返回稳定后的最终角度(度, 已校准+限幅) 或 None(还没稳)。
        det=None 表示本帧没检测到线, 跳过(不衰减, 金牌也是只收有效检测),
        但 _total_frames 仍累加, 用于"一直检测不到线"时触发失败兜底。
        """
        if self.confirmed is not None:
            return self.confirmed
        self._total_frames += 1
        if det is None:
            # 一直检测不到线时也要能兜底: 用总帧数达上限触发(否则 attempts 永远为 0)
            if self._total_frames >= self.max_attempts * self.samples:
                return None
            return None

        self.results.append(det['angle_deg'])

        # 攒够 samples 次有效检测, 算方差
        if len(self.results) >= self.samples:
            variance = float(np.var(self.results[-self.samples:]))
            if variance <= self.var_thresh:
                avg = float(np.mean(self.results[-self.samples:]))
                # 【2026-11-08】金牌的 -2.0° 标定已删: 那是旧直线检测在当年
                # 相机摆位下的零点偏移, 对三圆心连线没有依据, 留着只会凭空
                # 偏 2°(实测 -1.3° 被报成 -3.3°)。装车后如需零点标定再把
                # 车摆正测出的偏差填回 ANGLE_CALIBRATION。
                final = avg
                final = max(-ANGLE_LIMIT, min(ANGLE_LIMIT, final))
                self.confirmed = final
                return final
            else:
                # 方差超了, 丢掉最早一个, 继续攒(滑动窗口), 算一次尝试
                self.results = self.results[-self.samples + 1:]
                self.attempts += 1
                if self.attempts >= self.max_attempts:
                    # 达上限还没稳, 金牌发失败兜底; 这里返回 None 让调用方发 FAIL
                    return None
        return None


def format_angle(angle):
    """
    把角度打包成9字符。【2026-11-08 格式改版(与主控队已对齐)】
    旧金牌格式 000000{sign}{int}{dec} 整数位只有1格, 装不下>9.9°;
    新格式: {sign}{int2}{dec} + 补0 —— 符号1位(1正0负), 整数2位(±99°),
    小数1位(0.1°精度), 后5位补0。量程覆盖一切物理可能的停车偏差, 不再限幅。
        +3.5°  -> "103500000"
        -12.4° -> "012400000"
        +0.0°  -> "100000000"
    供 sink.send('d', ...) 用。
    """
    sign = 1 if angle >= 0 else 0
    tenths = int(round(abs(angle) * 10))   # 角度×10 (0.1°分辨率), 0~999
    tenths = min(tenths, 999)              # 兜底: >99.9° 按满量程发(物理上到不了)
    return f"{sign}{tenths:03d}00000"


def draw_lines(display, det, confirmed=None):
    """把检测到的线+角度画到 display。det=detect_line_angle 的返回。"""
    if det is None:
        return display
    for (x1, y1, x2, y2) in det['lines']:
        cv2.line(display, (x1, y1), (x2, y2), (0, 255, 0), 2)
    cv2.putText(display, f"angle={det['angle_deg']:.1f}",
                (8, 440), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
    if confirmed is not None:
        cv2.putText(display, f"OK {confirmed:+.1f}deg -> {format_angle(confirmed)}",
                    (8, 465), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    return display
