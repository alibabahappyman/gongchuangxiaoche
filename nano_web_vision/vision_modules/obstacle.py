# -*- coding: utf-8 -*-
"""
工创赛·智能搬运 —— 视觉模块:前向避障(C100 朝前看黑圆柱障碍)
=============================================================================
27 届规则: 赛场灰色车道上随机放【黑色 φ50×100mm 圆柱】障碍, 数量位置抽签。
车只能在灰色车道(宽 400mm)上行驶, 遇障碍要在车道内避让。本模块用 C100 朝前
那台相机做【局部避障检测】: 每帧看前方有没有黑圆柱 → 告 STM32 方位+危险档,
STM32 决定怎么绕(视觉不拐弯, 只报"看到啥")。

【对应串口指令】协议待跟队友定(STM32→Nano 开/关避障指令 + Nano→STM32 障碍
   上报报文, 文档里没有, 是反向通信。定下来后在 vision_main.py 接)。
【相机】C100 朝前(平视)

【场景·为什么这么检测】
    障碍物 = 黑色圆柱, 立在灰色车道上。背景是灰车道(中灰)+白/浅底, 黑色对比强。
    C100 平视 → 车道在画面【下半部】, 障碍也在下半部; 上半可能是墙/二维码板/裁判,
    不该当障碍。所以只在画面下半 ROI 里找黑色。
    距离: 单目无真距离, 但黑圆柱离车越近成像越大 → 用【像素面积】分远/近档,
    面积超 DANGER_AREA = 太近该停。阈值装车后用真障碍标(跟半径窗一个道理)。
    方位: 黑块中心在画面左/右半 → 障碍偏左/右 → 告 STM32 往对侧绕; 居中 = 正挡。

【★和黑色物料的区分】黑色物料(任务码色5)和障碍都是黑色, HSV 同源。靠【分时
    复用】区分: 避障只在【跑动阶段】开(STM32 发开避障指令), 抓料/放料时车停且
    避障关, 不会把黑色物料当障碍。vision_main 里由 active_task 路由控制开关。

【算法】每帧:
    1. 裁画面下半 ROI(车道前方)
    2. HSV 提黑色(V 下沿低, 比物料 black 更严——障碍是实心圆柱不透光, V 更低更稳)
    3. 形态学去噪(开运算去小白点, 闭运算填黑块内部洞)
    4. findContours 找轮廓, 筛"像圆柱的": 面积区间[MIN_AREA,MAX_AREA],
       高度>=MIN_HEIGHT, 宽高比合理(竖条 0.25~1.2), 实心比>=MIN_SOLIDITY
       (这套上限/高度/实心是专门压"大片暗阴影"误检的——阴影扁平大片虚)
    5. 取最大轮廓 → 算面积/方位/危险档
    6. ObstacleTracker 连续N帧同方位才确认上报(防误判, 同 material 稳定逻辑)

【★待标定(装车后必做)】
    - BLACK_V_MAX: 现场光下重采(现场光 V 会漂, 跟 material.black 一样)
    - DANGER_AREA: 拿真 φ50 障碍在车道上摆, 量"该停"距离对应的像素面积
    - ROI_BOTTOM_CUT: C100 装车高度/俯角定了再微调(平视默认 0.55, 即下半 45%)

对外接口:
    detect_obstacle(frame) -> dict 或 None   单帧:找前方黑圆柱障碍
        None = 路径清(没障碍)
        dict = {'side','area','danger','cx','cy','w','h'}
               side: 'left'/'center'/'right'
               area: 轮廓像素面积
               danger: True(太近该停)/False(还远可绕)
    ObstacleTracker                          方位稳定状态机
        update(frame) -> dict 或 None        连续N帧同方位才确认; 确认后锁定到 reset
        reset()
    draw_obstacle(display, det, tracker)      画 ROI框+障碍框+方位/面积/危险档
=============================================================================
"""
import cv2
import numpy as np
from collections import Counter

# ---- 黑色障碍 HSV 阈值(比 material.black 更严) ----
# 障碍是实心黑色圆柱, 不透光, V 普遍很低且稳定; 灰色车道 V 中等(60-120),
# 白底 V 高(180+)。把 V 上沿压到 60, 灰车道就进不来, 只剩真黑。
# S 不卡(黑圆柱 S 也低, 0-40), 靠 V 分色。
# 【★待标定】现场光下重采 V 上沿: 现场暗就抬到 70-80, 现场亮就压到 50。
BLACK_V_MAX = 60
BLACK_S_MAX = 80
HSV_LOWER = np.array([0, 0, 0])
HSV_UPPER = np.array([180, BLACK_S_MAX, BLACK_V_MAX])

# ---- 检测区域: 画面下半部(C100 平视, 车道在前方下半) ----
# ROI_TOP=0.55 → 只看画面 55%~100% 那一段(下半 45%)。上半是天空/墙/二维码板, 不找。
# 【★待标定】C100 装车俯角定了再调: 俯角大(看脚下多)→ ROI_TOP 抬到 0.4;
#            平视/略仰 → 0.55 合适。现在按平视 0.55。
ROI_TOP = 0.55
ROI_BOTTOM = 1.0
ROI_LEFT = 0.1
ROI_RIGHT = 0.9    # 左右各裁 10%, 去画面边缘杂物(裁判手/边框)

# ---- 轮廓筛选(针对"大片阴影"误检收紧) ----
# 房间背景主要误检源 = 大片暗阴影(扁平、大片、不规则、贴地)。
# 黑圆柱障碍 = 小块、竖直、紧凑、实心。用以下约束区分:
#   - 面积上下限: 阴影大片面积远超 φ50 圆柱成像, 砍上限
#   - 宽高比: 阴影扁平(w>>h, ratio 大), 圆柱竖条(ratio 小)
#   - 实心比: contourArea/boundingRectArea。圆柱实心(>0.5), 阴影/线框虚(<0.4)
#   - 高度下限: 圆柱 100mm 高有成像高度, 贴地扁平阴影 h 很小
MIN_AREA = 300
MAX_AREA = 9000       # φ50 圆柱贴近时约 3000-8000; 阴影大片常 >10000, 砍掉
MIN_HEIGHT = 25       # 圆柱竖条至少这么高(像素); 扁平阴影 h<此值砍
# 圆柱竖条, 宽高比 w/h 约 0.3~1.0(近了变方, 远了变窄竖条); 收上限到 1.2 排扁平阴影
MIN_WH_RATIO = 0.25
MAX_WH_RATIO = 1.2
MIN_SOLIDITY = 0.45   # 实心比下限: 圆柱较实心, 阴影/不规则暗区偏虚

# ---- 危险档(距离代理) ----
# 面积 >= DANGER_AREA = 太近, 该停(不只是绕)。装车用真障碍标。
# 占位: 暂设 2500(约对应 φ50 在 30-40cm 处的成像, 纯猜, 必标)。
DANGER_AREA = 2500

# ---- 稳定性参数 ----
# 连续 N 帧同方位才算确认(防单帧误判/黑物料闪过)。方位用 left/center/right 三档。
STABLE_FRAMES = 3
MAX_SCAN_ATTEMPTS = 300   # 避障是持续检测, 上限主要防 tracker 状态泄漏, 给大点

# ---- 障碍上报报文编码(占位, 协议跟队友定后改这里) ----
# 9字节框架: 字节1=方位码 字节2=危险档 字节3-6=面积(4位补0) 字节7-9='000'补齐
#   方位: '0'=无障碍 '1'=left '2'=center '3'=right
#   危险: '0'=ok(可绕) '1'=DANGER(该停)
#   例: 左方位+DANGER+面积2500 -> "112500000"
#       无障碍          -> "000000000"
# ★协议定下来后只改 to_payload 这一个函数, 别处不动。
SIDE_CODE = {'left': '1', 'center': '2', 'right': '3'}


def to_payload(det):
    """把障碍检测结果 dict 打包成 9 字符报文字符串(给 comm._format_payload 发)。
    det=None -> '000000000'(无障碍/路径清)。协议定后改这里。"""
    if det is None:
        return '000000000'
    side = SIDE_CODE.get(det['side'], '0')
    danger = '1' if det['danger'] else '0'
    area = min(det['area'], 9999)        # 面积截到4位
    return f'{side}{danger}{area:04d}000'


IMPLEMENTED = True
HINT = '避障: C100朝前, 跑动时检测前方黑圆柱障碍, 报方位+危险档给STM32'


def _side_from_cx(cx, w):
    """画面中心左右分方位。cx=轮廓中心x, w=画面宽。
    留中间 20% 算 center(正挡), 两边算 left/right(可绕)。"""
    mid_lo = w * 0.4
    mid_hi = w * 0.6
    if cx < mid_lo:
        return 'left'
    if cx > mid_hi:
        return 'right'
    return 'center'


def detect_obstacle(frame):
    """
    【对外主接口·单帧】给一帧 C100 朝前的图, 找前方黑圆柱障碍。
    返回 dict({'side','area','danger','cx','cy','w','h'}) 或 None(没障碍)。
    """
    H, W = frame.shape[:2]
    # ---- 裁下半 ROI ----
    y0 = int(H * ROI_TOP)
    y1 = int(H * ROI_BOTTOM)
    x0 = int(W * ROI_LEFT)
    x1 = int(W * ROI_RIGHT)
    roi = frame[y0:y1, x0:x1]
    if roi.size == 0:
        return None

    # ---- HSV 提黑 ----
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, HSV_LOWER, HSV_UPPER)
    # 形态学: 开运算去小白点, 闭运算填黑块内部反光洞
    k = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k, iterations=1)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k, iterations=2)

    # ---- 找轮廓 ----
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cands = []
    for c in contours:
        a = cv2.contourArea(c)
        if a < MIN_AREA or a > MAX_AREA:
            continue
        x, y, w, h = cv2.boundingRect(c)
        if h <= 0 or h < MIN_HEIGHT:
            continue
        ratio = w / h
        if ratio < MIN_WH_RATIO or ratio > MAX_WH_RATIO:
            continue
        # 实心比: 轮廓面积 / 外接矩形面积。圆柱实心(>0.5), 扁平阴影/不规则暗区偏虚。
        rect_area = w * h
        if rect_area <= 0:
            continue
        solidity = a / rect_area
        if solidity < MIN_SOLIDITY:
            continue
        cands.append((a, x, y, w, h))
    if not cands:
        return None

    # 取最大面积那个(最近/最显眼的障碍)
    a, x, y, w, h = max(cands, key=lambda t: t[0])
    # 轮廓中心(还原到全画面坐标, 方位判定 + 画图都用全画面)
    cx = x0 + x + w // 2
    cy = y0 + y + h // 2
    side = _side_from_cx(cx, W)
    danger = a >= DANGER_AREA
    return {'side': side, 'area': int(a), 'danger': danger,
            'cx': cx, 'cy': cy, 'w': w, 'h': h}


class ObstacleTracker:
    """
    避障方位稳定状态机(同 material/ring 双阈值思路, 简化成方位稳定)。
    连续 STABLE_FRAMES 帧检测到障碍且【方位一致】才算确认上报;
    确认后锁定(不重复报同一障碍), 直到 reset()。

    用法: 跑动阶段每帧 update(frame)
        - 返回 dict = 确认有障碍(可发上报); None = 没障碍/还没稳
        - STM32 决定绕过后, 发"关避障"或 reset 由调度器调
    """
    def __init__(self, stable_frames=STABLE_FRAMES, max_attempts=MAX_SCAN_ATTEMPTS):
        self.stable_frames = stable_frames
        self._single_max_attempts = max_attempts
        self.reset()

    def reset(self):
        self.side_hist = []          # 最近帧的方位('left'/'center'/'right'/None)
        self._stable_count = 0       # 连续同方位帧数
        self._last_side = None
        self.result = None           # 确认后的障碍 dict(锁定)
        self._sent = False
        self.scan_attempts = 0
        self._last_det = None        # 上一帧原始检测(画图用)

    def update(self, frame):
        """传入本帧 C100 朝前图。返回 dict(确认障碍) 或 None(没障碍/没稳)。"""
        if self.result is not None:
            return self.result        # 已确认锁定

        self.scan_attempts += 1
        det = detect_obstacle(frame)
        self._last_det = det

        if det is None:
            # 本帧没障碍 → 不累加也不清零(防丢帧抖动, 同 ring/material 逻辑)
            self._stable_count = 0
            self._last_side = None
            return None

        side = det['side']
        if side == self._last_side:
            self._stable_count += 1
        else:
            self._stable_count = 1
            self._last_side = side

        # 连续同方位 N 帧 → 确认
        if self._stable_count >= self.stable_frames:
            self.result = det
            return det
        return None

    @property
    def attempts(self):
        return self.scan_attempts

    @property
    def max_attempts(self):
        return self._single_max_attempts


def draw_obstacle(display, det=None, tracker=None):
    """
    把避障状态画到 display: 下半 ROI 框 + 障碍框 + 方位/面积/危险档。
    det 可传当前帧检测(单帧诊断用); tracker 可传 tracker(显示稳定计数/锁定结果)。
    都可 None(只画 ROI 框)。
    """
    H, W = display.shape[:2]
    y0 = int(H * ROI_TOP)
    y1 = int(H * ROI_BOTTOM)
    x0 = int(W * ROI_LEFT)
    x1 = int(W * ROI_RIGHT)
    cv2.rectangle(display, (x0, y0), (x1, y1), (255, 255, 255), 1)
    cv2.putText(display, 'OBSTACLE ROI (lower half)', (x0, y0 - 5),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    # 优先画 tracker 锁定结果; 没有就画本帧 det
    show = None
    info_lines = []
    if tracker is not None:
        if tracker.result is not None:
            show = tracker.result
            info_lines.append(f'stable={tracker._stable_count}/{tracker.stable_frames}  LOCKED')
        elif tracker._last_det is not None:
            show = tracker._last_det
            info_lines.append(f'stable={tracker._stable_count}/{tracker.stable_frames}  (confirming)')
        else:
            info_lines.append(f'stable={tracker._stable_count}/{tracker.stable_frames}  clear')
    elif det is not None:
        show = det

    if show is not None:
        col = (0, 0, 255) if show['danger'] else (0, 200, 255)
        cv2.rectangle(display, (show['cx'] - show['w'] // 2, show['cy'] - show['h'] // 2),
                      (show['cx'] + show['w'] // 2, show['cy'] + show['h'] // 2), col, 2)
        cv2.circle(display, (show['cx'], show['cy']), 3, col, -1)
        tag = f"{show['side']} {'DANGER' if show['danger'] else 'ok'} a={show['area']}"
        cv2.putText(display, tag, (show['cx'] - show['w'] // 2,
                                   show['cy'] - show['h'] // 2 - 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)

    for i, t in enumerate(info_lines):
        cv2.putText(display, t, (8, 20 + i * 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
    return display
