# -*- coding: utf-8 -*-
"""
工创赛·智能搬运 —— 视觉模块:码垛定标(物料摞起来时找最上层物料圆+判色)
=============================================================================
照金牌 zongchengxu20250724chusai.py 的 run_maduoyuanxin2 抽成
「给一帧→推进状态机」, 循环/打包发送交给调度器。

【对应金牌函数】run_maduoyuanxin2 (line 1376) / run_maduoyuanxin2_centered (line 1591)
【对应串口指令】"9"(码垛第一次定标)、"0"(码垛精细定标)
【相机】模组 朝下

【场景·什么是"码垛"】规则L224: 第二批三个物料在暂存区【只能摞在第一批物料上】
    (叠罗汉)放置, 码垛放置以"是否平稳放置在已有物料上"来评分。
    视觉从上往下看, 看到的是【最上层那个物料的圆】(下面的被挡住),
    所以码垛检测本质和色环一样: 找最上层物料圆 + 判它的颜色 + 给坐标。
    金牌 run_maduoyuanxin2 和 run_sehuanyuanxin2 几乎一模一样, 差别只在
    半径窗和检测区域(码垛位在暂存区, 成像/位置和色环位不同)。

【★视觉的能力边界·重要】
    视觉能做: 找到最上层物料的圆 + 判对颜色 + 给坐标。
    视觉【不能】单独判断"平稳放置"——规则说的"平稳"要靠机械臂下探/压力反馈,
    视觉只看到最上面一个圆, 分不清是"稳稳摞住"还是"歪着搭边"。
    所以本模块只保证"最上层物料在不在、什么色、在哪", "稳不稳"交给机械臂判。

【金牌算法】run_maduoyuanxin2(line 1376)实测逻辑(与色环同构):
    1. HoughCircles(minRadius=20, maxRadius=27) 找最上层物料圆(金牌标定值)
    2. 在物料圆心画 1.4r 实心掩膜, 掩膜内判红/绿/蓝面积取最大 → 物料色
    3. 位置+颜色双阈值稳定(连续N帧同色且坐标抖动<阈值) → 发 f"{x:04}{y:04}{color}"
    金牌只认红绿蓝(硬编码), 本模块复用 material.detect_materials 扩展到 6 色。

【状态机化】同 ring: 每帧 update() 返回 None(还没稳) 或 9字符(可发)。

【★待标定(装车后必做)】
    半径窗 STACK_MIN_R/MAX_R 用金牌的 20/27 占位, 这是金牌摄像头标定值。
    装车后用 ring_find_diag.py 量出【摞起来后最上层物料】的真实成像 r,
    再以此为中心定窄窗(上沿务必排除相邻物料/环的圆)。
    ROI 区域 STACK_ROI_RATIO 也是占位, 暂存区码垛位的实际位置待标定。

对外接口:
    detect_stacking_material(frame) -> dict 或 None   单帧:找最上层物料(6色)
    StackingTracker                                 位置+颜色双稳定状态机
        update(frame) -> str(9字符) 或 None
        reset()
    draw_stacking(display, tracker)                 画 ROI框+阶段/颜色/坐标/结果
=============================================================================
"""
import cv2
import math
import numpy as np
from . import material

# ---- 物料圆半径窗口(独立窄窗,不复用 material 宽窗) ----
# 【★待标定】金牌 run_maduoyuanxin2 用 20/27(金牌摄像头标定值), 这里照搬占位。
# 装车后用 ring_find_diag.py 量出【摞起来后最上层物料】真实 r, 重新定为以实测 r
# 为中心的窄窗(上沿排除相邻物料/环的圆)。和 ring.py 一个道理: 窄窗避误抓。
# 注意: 码垛时摄像头离物料更近(摞起来更高), 成像半径通常比平放色环时略大,
#       所以金牌码垛窗(20/27)的下沿 20 比色环窗(18/26)还略高 —— 但以你实测为准。
STACK_MIN_R = 20
STACK_MAX_R = 27

# ---- 检测区域(照金牌 run_maduoyuanxin2 line 1389-1393) ----
# 金牌用 600×(200/300) 的扁宽方框(码垛位在暂存区, 比色环位靠边/更扁)。
# 这里用中央 80% ROI 占位, 真标定时按暂存区码垛位实际位置改 ROI 中心或比例。
STACK_ROI_RATIO = 0.8

# ---- 稳定性参数(照金牌 line 1405-1410, 与色环同构) ----
STABLE_FRAMES = 5
POS_THRESHOLD = 10
COLOR_CONF = 0.6
MAX_SCAN_ATTEMPTS = 90

# ---- batch2 暂存区码垛联动(2026-08-31): "找同色物料坐标"全表模式 ----
# 【为什么加 stack_map 模式】9/0 原码垛定标(single)是【找最上层 1 块】(物料已摞起,
#   从上看只见顶上那块), 给 9 字符报文。而 batch2 暂存区码垛前, batch1 的 3 块
#   【平放各露着】(还没摞), 视觉要【找全 3 块 + 判色】给 STM32 一张"每色一坐标"
#   全表, STM32 按当前抓的色自查表摞上去。两件事互不干扰, 照 ring.py material/digit
#   双模式同一设计: set_mode 切路由, 不清状态(各模式状态 reset 分开存)。
# 【★依赖 batch1 三色互异】任务码第 1 组 3 个互异颜色编号, batch1 3 块各一色,
#   "找同色"=唯一那块, 无同色多块择优。stack_map 每色一个坐标。
STACK_MAP_STABLE_FRAMES = 5      # stack_map 模式连续稳多少帧才算认全3块
STACK_MAP_POS_TOL = 15           # 同一色跨帧中心抖动<此值算同一位置(比 single 的10略宽, 3块定位易抖)
STACK_MAP_SCAN_ATTEMPTS = 90     # stack_map 模式扫不够3块的重试上限

# ---- batch2 码垛按色查坐标(m/n/o, 2026-09-20): 宽窗找全部→过滤目标色 ----
# 【场景】第二批码垛前, batch1 的3块平放暂存区/色环上各露着(数字被盖住, 不按环号
#   只按色)。主控发 'm'/'n'/'o' = batch2顺序第1/2/3个色, 视觉找该色物料圆心回
#   9字符(xxxx yyyy+色号)。三色互异 → 目标色命中必唯一, 无歧义。
# 【为什么用 material 宽窗(18/30)】物料平放地面/色环板, 工作距离35cm同 MAT_* 标定
#   场景(2026-09-05 实测 r≈22-24); 不用 single 窄窗(20/27, 那是摞起来找顶层用的)。
STACK_FIND_STABLE = 12      # 连续12帧抖动<阈值算稳(同 claw.STABLE_FRAMES)
STACK_FIND_TOL = 10         # 圆心抖动阈值 px
STACK_FIND_MAX = 360        # 扫描上限帧(60s@6FPS, 同 claw 兜底), 超了发失败包

# ---- 'g' 码垛对中(2026-09-26): 抗色环/线圈盘杂质三道防线 ----
# 【实测教训(2026-09-26 三张截图)】
#   ① 色环最内圈印刷环 r≈29, 落在 material 宽窗(18-30)内, Hough 把印刷环
#      拟合成假圆(绿圈案例 r=29 圆心=环心) → 上限压到 25 排掉。
#   ② 地面线圈盘/杂物出假圆且被判成 black(印刷黑环+线圈本来就黑, 掩膜内
#      黑色占比够 0.35) → y 带通: 3 真物料摆一排 y 接近, 离群假圆淘汰。
#   ③ 过滤后仍 >3 块 → 三元组几何评分: 真物料"共线+等间距(1↔3≈256px)"
#      是杂质拼不出来的特征, 枚举组合取最优。
CENTER_MIN_R = 18           # ★回退到宽窗下沿: 19-25 实测把真物料也排掉了(真圆
CENTER_MAX_R = 30           #   成像 r 可能到 27-30), 排杂质改靠 y带通+几何评分
CENTER_Y_BAND = 60          # y 带通: 离 y 中位数超此值的检出当杂质(教训②)
CENTER_RING_DIST = 128      # 相邻环心期望间距px = 150mm × 1/1.167 (教训③评分用)
CENTER_RING_DIST_TOL = 35   # 间距偏离容忍px


class StackCenterTracker:
    """码垛对中(2026-09-26, 'g'指令): 3 物料摆 3 色环上(颜色无关), 找全部物料
    → 按 x 排序取中间块 → 圆心稳定后回 f"{x:04}{y:04}0"(第9位0占位, 同 'x')。
    不判色、不依赖任务码 —— 对中阶段物料是随手摆的, 颜色与环号对不上。
    用法同 StackFindTracker: 每帧 update(frame), 返回 None(还没稳) 或 9字符。"""

    def __init__(self):
        self.reset()

    def reset(self):
        self._last = None
        self._stable = 0
        self.attempts = 0
        self.result = None
        self._sent = False
        self.last_det = None    # 本帧中间块 {'x','y','r','color'}(给 draw 用)
        self.last_dets = []     # 本帧全部检出(y带通过滤后, 给 draw 圈出用)
        self.tri_angle = None   # 【2026-11-08】首尾圆心连线角度(度), 'd'偏航用
        self.tri_pts = None     # 【2026-11-08】首尾圆心((x,y),(x,y)), draw连线用
    def update(self, frame, min_r=None, max_r=None):
        if self.result is not None:
            return self.result
        if min_r is None:
            min_r = CENTER_MIN_R
        if max_r is None:
            max_r = CENTER_MAX_R
        self.attempts += 1
        self.last_det = None
        self.last_dets = []
        dets = material.detect_materials(frame, circle_task='center', min_r=min_r, max_r=max_r,
                                         roi_ratio=STACK_ROI_RATIO)
        self.last_dets = dets   # 存原始检出给 draw 圈出(过滤前后都画, 方便看杂质)
        # ---- 防线②: y 带通 ----
        # 3 真物料摆在一排色环上, y 接近; 线圈盘/杂物假圆 y 离群(实测 y=428
        # vs 真物料 ~250)。取 y 中位数, 留带内的。
        if len(dets) >= 3:
            ys = sorted(d['y'] for d in dets)
            y_med = ys[len(ys) // 2]
            dets = [d for d in dets if abs(d['y'] - y_med) <= CENTER_Y_BAND]
        if len(dets) < 3:
            # 【2026-11-08 降刷屏】30帧一次改成整个任务周期只打一次: 'd'偏航每帧
            # 复用这条检测链, 旧版 %30 周期性刷屏看不清真正有用的偏航输出。
            # 打印条件 = 任务内第一次失败(attempts==1); 想再看现场开 draw 画面。
            if self.attempts == 1:
                print('  [码垛对中] 本帧检出%d块(过滤后, 需3块): %s' %
                      (len(dets),
                       [(d['color'][:4], d['x'], d['y'], d['r']) for d in dets]))
                # 深挖: Hough 原始圆 + 逐圆判色结果(看圆是被判色丢的还是没找到)
                import cv2 as _cv2
                gray = _cv2.cvtColor(frame, _cv2.COLOR_BGR2GRAY)
                lo, hi, votes = material.circle_settings.resolve('center', min_r, max_r)
                raw = material.find_material_circles(gray, min_r=lo,
                                                     max_r=hi, votes=votes)
                hsv = _cv2.cvtColor(frame, _cv2.COLOR_BGR2HSV)
                masks = material.build_all_masks(hsv)
                for c in masks:
                    masks[c] = material.clean_mask(masks[c])
                dbg = []
                for (cx, cy, cr) in raw[:6]:
                    col, area = material.classify_color_at(masks, cx, cy, cr)
                    dbg.append((cx, cy, cr, col, area))
                print('    [debug] Hough原始圆(判色后): %s' % dbg)
            return None
        # ---- 防线③: 三元组几何评分 ----
        # 按 x 排序枚举所有 3 块组合, 评分 = y 波动 + 间距偏离期望(128px)。
        # 真物料"共线 + 等间距"是杂质拼不出来的, 取最优组合。
        s = sorted(dets, key=lambda d: d['x'])
        best3, best_score = None, None
        for i in range(len(s)):
            for j in range(i + 1, len(s)):
                for k in range(j + 1, len(s)):
                    tri = (s[i], s[j], s[k])
                    y_spread = max(d['y'] for d in tri) - min(d['y'] for d in tri)
                    d12 = tri[1]['x'] - tri[0]['x']
                    d23 = tri[2]['x'] - tri[1]['x']
                    d13 = tri[2]['x'] - tri[0]['x']
                    # 各间距偏离期望的程度(1↔3 用 2×128, 容忍整体缩放误差)
                    dev = (abs(d12 - CENTER_RING_DIST) + abs(d23 - CENTER_RING_DIST)
                           + abs(d13 - 2 * CENTER_RING_DIST)) / 3.0
                    if d12 < CENTER_RING_DIST - CENTER_RING_DIST_TOL or \
                       d23 < CENTER_RING_DIST - CENTER_RING_DIST_TOL:
                        continue    # 两块叠到一起了, 不可能是三个环位
                    score = y_spread + dev
                    if best_score is None or score < best_score:
                        best_score, best3 = score, tri
        if best3 is None:
            if self.attempts % 30 == 1:
                print('  [码垛对中] 检出%d块但无合格三元组: %s' %
                      (len(s),
                       [(d['color'][:4], d['x'], d['y'], d['r']) for d in s]))
            return None
        d = best3[1]    # 中间块(2号环上的物料)
        self.last_det = d
        # 【2026-11-08 偏航角】首尾圆心连线角度(度, 相对画面x轴), 给'd'偏航检测用
        self.tri_angle = math.degrees(
            math.atan2(best3[2]['y'] - best3[0]['y'],
                       best3[2]['x'] - best3[0]['x']))
        self.tri_pts = ((best3[0]['x'], best3[0]['y']),
                        (best3[2]['x'], best3[2]['y']))
        cur = (d['x'], d['y'])
        if self._last is not None and \
                abs(cur[0] - self._last[0]) < STACK_FIND_TOL and \
                abs(cur[1] - self._last[1]) < STACK_FIND_TOL:
            self._stable += 1
        else:
            self._stable = 1
        self._last = cur
        if self._stable >= STACK_FIND_STABLE:
            self.result = f"{d['x']:04}{d['y']:04}0"
        return self.result


class StackFindTracker:
    """按目标色找物料圆心, 位置稳定后回 9字符。用法同 claw_tracker:
    每帧 update(frame, target_color), 返回 None(还没稳) 或 f"{x:04}{y:04}{code}"。
    指令侧(m/n/o)每条指令先 reset(), 回包后 _sent 锁防重发——同爪下判色结构。"""

    def __init__(self):
        self.reset()

    def reset(self):
        self._last = None
        self._stable = 0
        self.attempts = 0
        self.result = None
        self._sent = False
        self.last_det = None    # 本帧目标色检出 {'x','y','r'}(给 draw 画框用)

    def update(self, frame, target, min_r=None, max_r=None):
        if self.result is not None:
            return self.result
        if min_r is None:
            min_r = material.MAT_MIN_R
        if max_r is None:
            max_r = material.MAT_MAX_R
        self.attempts += 1
        self.last_det = None
        dets = material.detect_materials(frame, circle_task='find', min_r=min_r, max_r=max_r,
                                         roi_ratio=STACK_ROI_RATIO)
        dets = [d for d in dets if d['color'] == target]   # 只要目标色
        if not dets:
            return None
        # 三色互异 → 目标色唯一; 有多个(误检)取离画面中心最近的(码垛位应在中部)
        H, W = frame.shape[:2]
        d = min(dets, key=lambda x: (x['x'] - W // 2) ** 2 + (x['y'] - H // 2) ** 2)
        self.last_det = d
        cur = (d['x'], d['y'])
        if self._last is not None and \
                abs(cur[0] - self._last[0]) < STACK_FIND_TOL and \
                abs(cur[1] - self._last[1]) < STACK_FIND_TOL:
            self._stable += 1
        else:
            self._stable = 1
        self._last = cur
        if self._stable >= STACK_FIND_STABLE:
            code = material.COLOR_CODE[d['color']]
            self.result = f"{d['x']:04}{d['y']:04}{code}"
        return self.result


IMPLEMENTED = True
HINT = '码垛定标: 把物料摞到暂存区已有物料上, 按9识别最上层物料颜色+位置'


def detect_stacking_material(frame, min_r=STACK_MIN_R, max_r=STACK_MAX_R,
                             roi_ratio=STACK_ROI_RATIO):
    """
    【对外主接口·单帧】给一帧图, 找最上层物料(6色), 返回离画面中央最近的那个。
    复用 material.detect_materials(6色判色 + HoughCircles), 用独立窄窗
    只找最上层物料圆(被摞起来的那个, 从上看是顶上这一个)。

    返回 {'color','x','y','r','area'} 或 None(没找到)。
    """
    dets = material.detect_materials(frame, circle_task='stack', min_r=min_r, max_r=max_r,
                                    roi_ratio=roi_ratio)
    if not dets:
        return None
    # 最上层物料在码垛位 → 离画面中央最近的那个最可能(同 ring 逻辑)。
    H, W = frame.shape[:2]
    cx, cy = W // 2, H // 2
    best = min(dets, key=lambda d: (d['x'] - cx) ** 2 + (d['y'] - cy) ** 2)
    return best


class StackingTracker:
    """
    码垛定标状态机(对应金牌 run_maduoyuanxin2, 与 RingTracker 同构)。
    用法: 每帧 update(frame), 返回 9字符(可发 f"{x:04}{y:04}{color}") 或 None。

    稳定判据(双阈值, 照金牌):
        - 颜色: 最近 STABLE_FRAMES 帧里主色占比 >= COLOR_CONF
        - 位置: 连续帧坐标抖动 < POS_THRESHOLD
    两者都满足 → 确认, 锁定输出。
    """
    def __init__(self, stable_frames=STABLE_FRAMES, pos_threshold=POS_THRESHOLD,
                 color_conf=COLOR_CONF, max_attempts=MAX_SCAN_ATTEMPTS):
        self.stable_frames = stable_frames
        self.pos_threshold = pos_threshold
        self.color_conf = color_conf
        self._single_max_attempts = max_attempts   # single 模式上限(原 max_attempts)
        # ---- stack_map 模式参数(2026-08-31) ----
        self.stack_map_stable_frames = STACK_MAP_STABLE_FRAMES
        self.stack_map_pos_tol = STACK_MAP_POS_TOL
        self.stack_map_max_attempts = STACK_MAP_SCAN_ATTEMPTS
        self.reset()

    def reset(self):
        # ---- single 模式状态(原有, 9/0码垛定标) ----
        self.color_hist = []
        self._last_center = None
        self._stable_count = 0
        self.result = None          # single 模式确认后的9字符
        self._sent = False
        self.scan_attempts = 0
        self._last_det = None
        # ---- stack_map 模式状态(新增) ----
        # mode: 'single'(默认, 找最上层1块+9字符) / 'stack_map'(找全3块+坐标全表)
        self.mode = 'single'
        self.stack_map = None       # 确认后的 {color:(x,y)} 全表
        self._sm_hist = []          # 每帧认出的3块 [(color,x,y,r),...] 按色名排序
        self._sm_stable = 0         # 连续稳的帧数
        self._sm_attempts = 0       # stack_map 模式帧计数
        self._last_sm_frame = None  # 上一帧3块(跨帧对齐用)

    def set_mode(self, mode):
        """切换工作模式: 'single'(找最上层1块+9字符) / 'stack_map'(找全3块+坐标全表)。
        不清状态(各模式状态在 reset 里分开存), 只切路由。照 ring.set_mode 设计。"""
        if mode not in ('single', 'stack_map'):
            raise ValueError(f"mode must be 'single' or 'stack_map', got {mode!r}")
        self.mode = mode

    def update(self, frame, min_r=STACK_MIN_R, max_r=STACK_MAX_R):
        """传入本帧图。按当前 mode 路由:
          - 'stack_map': 找全3块物料+稳定 → 返回 {color:(x,y)} 全表 或 None
          - 'single'   : 找最上层1块+稳定 → 返回 9字符(可发) 或 None
        两个 result 互不干扰。★stack_map 模式不碰 9 字符报文(协议待定)。
        """
        if self.mode == 'stack_map':
            return self._update_stack_map(frame, min_r=min_r, max_r=max_r)
        return self._update_single(frame, min_r=min_r, max_r=max_r)

    # =====================================================================
    # stack_map 模式(2026-08-31): 找全3块物料 + 判色 + 稳定 → 坐标全表
    # =====================================================================
    def _update_stack_map(self, frame, min_r=None, max_r=None):
        """
        batch2 暂存区码垛用: 找画面里 batch1 的 3 块物料(平放各露着)+判色 → 给 STM32
        一张"每色一坐标"全表。每帧 material.detect_materials 找全 → 3 块且 3 色互异
        → 连续 STACK_MAP_STABLE_FRAMES 帧【同色集合 + 对应色中心抖动<tol】才算认全。
        返回 {color:(x,y)}(3 条) 或 None。

        ★不碰 9 字符报文(3 块色+坐标超 9 字符, 协议待跟队友定), 只给调度方显示/打印。
        ★依赖 batch1 三色互异: 3 块各一色, 同色多块(误检)会让 len<3 判 None。

        ★★半径窗: stack_map 用 material 自己的宽窗(MAT_MIN_R/MAT_MAX_R=18/30,
            暂存区物料放地上, 2026-09-05 装车 35cm 实测 r≈22-24), 不用
            stacking 窄窗(20/27)。窄窗是给 single 模式"摞起来找最上层1块"排除色环大圆
            用的; stack_map 是 3 块平放各露着, 都是物料圆, 不需要排除大圆, 用宽窗才能
            在不同摆位/手抖下稳定认全 3 块(窄窗下某块 r 掉出 20/27 就只剩 2 块 → None)。
            min_r/max_r 传 None 时取 material.MAT_MIN_R/MAT_MAX_R(允许调用方覆盖)。
        """
        if min_r is None:
            min_r = material.MAT_MIN_R
        if max_r is None:
            max_r = material.MAT_MAX_R
        if self.stack_map is not None:
            return self.stack_map   # 已认全, 锁定

        self._sm_attempts += 1
        dets = material.detect_materials(frame, circle_task='map', min_r=min_r, max_r=max_r,
                                         roi_ratio=STACK_ROI_RATIO)
        # 建本帧 {color:(x,y,r)}。同色多块取最后一个(互异约束下不该有; 误检兜底)。
        frame_map = {}
        for d in dets:
            frame_map[d['color']] = (d['x'], d['y'], d['r'])
        # 不足3块/有重复色(3色互异约束) → 本帧没认全, 不累加也不清零(防丢帧抖动)
        if len(frame_map) != 3:
            self._last_sm_frame = None
            return None

        # ---- 本帧齐了3块3色互异: 看跨帧是否对齐 ----
        # 按色名排序后逐色比: 同色集合 + 对应色中心抖动<tol → 算一帧稳。
        frame_list = sorted(frame_map.items())   # [(color,(x,y,r)),...] 按色名
        aligned = False
        if self._last_sm_frame is not None:
            ok = True
            for (c1, (x1, y1, _)), (c2, (x2, y2, _)) in zip(frame_list,
                                                            self._last_sm_frame):
                if c1 != c2 or abs(x1 - x2) > self.stack_map_pos_tol or \
                   abs(y1 - y2) > self.stack_map_pos_tol:
                    ok = False
                    break
            if ok:
                aligned = True
                self._sm_stable += 1
            else:
                self._sm_stable = 1   # 色集合/位置跳变, 重新计数
        else:
            self._sm_stable = 1
        self._last_sm_frame = frame_list

        if self._sm_stable >= self.stack_map_stable_frames:
            # 锁定 {color:(x,y)} 全表(丢掉 r)
            self.stack_map = {c: (xy[0], xy[1]) for c, xy in frame_map.items()}
            return self.stack_map

        return None

    # =====================================================================
    # single 模式(原有, 9/0码垛定标, 9字符报文不变)
    # =====================================================================
    def _update_single(self, frame, min_r=STACK_MIN_R, max_r=STACK_MAX_R):
        """传入本帧图。返回 9字符(可发) 或 None(还没稳)。"""
        if self.result is not None:
            return self.result

        self.scan_attempts += 1
        det = detect_stacking_material(frame, min_r=min_r, max_r=max_r)
        self._last_det = det

        if det is None:
            # 本帧没找到物料 → 不累加也不清零, 靠窗口截断自然淘汰(同 ring)。
            return None

        # ---- 颜色稳定: 窗口内主色占比 ----
        self.color_hist.append(det['color'])
        if len(self.color_hist) > self.stable_frames * 2:
            self.color_hist = self.color_hist[-self.stable_frames * 2:]
        recent = self.color_hist[-self.stable_frames:]
        non_none = [c for c in recent if c is not None]
        color_ok = False
        if len(non_none) >= self.stable_frames:
            from collections import Counter
            top, cnt = Counter(non_none).most_common(1)[0]
            color_ok = (cnt / len(non_none) >= self.color_conf and top == det['color'])

        # ---- 位置稳定: 连续帧抖动 ----
        cur_center = (det['x'], det['y'])
        if self._last_center is not None:
            dist = np.sqrt((cur_center[0] - self._last_center[0]) ** 2 +
                           (cur_center[1] - self._last_center[1]) ** 2)
            if dist < self.pos_threshold:
                self._stable_count += 1
            else:
                self._stable_count = 1
        else:
            self._stable_count = 1
        self._last_center = cur_center

        # ---- 双阈值都满足 → 确认 ----
        if color_ok and self._stable_count >= self.stable_frames:
            code = material.COLOR_CODE[det['color']]
            self.result = f"{det['x']:04}{det['y']:04}{code}"
            return self.result

        return None

    @property
    def attempts(self):
        # stack_map 模式用 _sm_attempts, single 模式用 scan_attempts
        return self._sm_attempts if self.mode == 'stack_map' else self.scan_attempts

    @property
    def max_attempts(self):
        return self.stack_map_max_attempts if self.mode == 'stack_map' \
            else self._single_max_attempts


def draw_stacking(display, tracker):
    """
    把码垛定标状态画到 display: 中央 ROI框 + 颜色/坐标/稳定计数/结果。
    tracker 可以是 None(只画提示)。
    """
    H, W = display.shape[:2]
    cx, cy = W // 2, H // 2
    hw, hh = int(W * STACK_ROI_RATIO / 2), int(H * STACK_ROI_RATIO / 2)
    cv2.rectangle(display, (cx - hw, cy - hh), (cx + hw, cy + hh),
                  (255, 255, 255), 1)
    cv2.circle(display, (cx, cy), 4, (255, 255, 255), 1)
    cv2.putText(display, 'STACK ROI', (cx - hw, cy - hh - 5),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    if tracker is None:
        return display

    # ---- stack_map 模式: 画3块物料圆框 + 色编号 + 坐标全表 ----
    if tracker.mode == 'stack_map':
        cur_frame = tracker._last_sm_frame   # [(color,(x,y,r)),...] 按色名排序
        info = [
            f'stack[map]: stable={tracker._sm_stable}/{tracker.stack_map_stable_frames}  '
            f'attempts={tracker.attempts}',
        ]
        if cur_frame is not None:
            colors_str = ','.join(material.COLOR_CODE.get(c, '?') for c, _ in cur_frame)
            info.append(f'cur colors=[{colors_str}] (3 needed, all distinct)')
        else:
            info.append('cur=None (no 3-distinct this frame)')
        if tracker.stack_map is not None:
            # 认全: 把3色坐标表打出来(给STM32"每色在哪")
            ps = ' '.join(f'c{material.COLOR_CODE.get(c,"?")}({x},{y})'
                          for c, (x, y) in sorted(tracker.stack_map.items()))
            info.append(f'OK -> {ps}')
        for i, t in enumerate(info):
            cv2.putText(display, t, (8, 400 + i * 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
        # 画本帧认出的每块物料圆框 + 色编号(用 COLOR_CODE 编号不用中文, 避 GBK 乱码)
        if cur_frame is not None:
            for c, (x, y, r) in cur_frame:
                col = material.COLOR_BGR.get(c, (0, 200, 255))
                cv2.circle(display, (x, y), r, col, 2)
                cv2.circle(display, (x, y), 3, col, -1)
                ccode = material.COLOR_CODE.get(c, '?')
                cv2.putText(display, f'c{ccode}', (x - 12, y - r - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2)
        return display

    # ---- single 模式(原有, 9/0码垛定标) ----
    det = tracker._last_det
    info = [
        f'stack: stable={tracker._stable_count}/{tracker.stable_frames}  '
        f'attempts={tracker.attempts}',
        f'cur={det["color"] if det else None}  '
        f'pos=({det["x"]},{det["y"]}) r={det["r"]}' if det else 'cur=None',
    ]
    if tracker.result is not None:
        info.append(f'OK -> {tracker.result}')
    for i, t in enumerate(info):
        cv2.putText(display, t, (8, 400 + i * 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

    if det is not None:
        col = material.COLOR_BGR.get(det['color'], (0, 255, 255))
        cv2.circle(display, (det['x'], det['y']), det['r'], col, 2)
        cv2.circle(display, (det['x'], det['y']), 3, col, -1)
    return display


def draw_stackcenter(display, tracker):
    """
    'g' 码垛对中的调试显示(2026-09-26): ROI框 + 中间块圆框 + 稳定计数/attempts。
    照 draw_stackfind 的风格, 画本帧检出全部物料(淡色) + 中间块(高亮)。
    """
    H, W = display.shape[:2]
    cx, cy = W // 2, H // 2
    hw, hh = int(W * STACK_ROI_RATIO / 2), int(H * STACK_ROI_RATIO / 2)
    cv2.rectangle(display, (cx - hw, cy - hh), (cx + hw, cy + hh),
                  (255, 255, 255), 1)
    cv2.putText(display, 'STACK CENTER ROI', (cx - hw, cy - hh - 5),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    det = tracker.last_det
    # 本帧全部检出画淡圈+坐标(2026-09-26): 调 'g' 时能直接看到每块物料
    # 被认成什么颜色、坐标多少 —— 方便量坐标喂 probe_raw / 对质杂质。
    for d in getattr(tracker, 'last_dets', []):
        is_mid = det is not None and d is det
        col = (0, 255, 255) if is_mid else (160, 160, 160)
        cv2.circle(display, (d['x'], d['y']), d['r'], col, 1)
        cv2.putText(display, '%s(%d,%d)' % (d['color'][:4], d['x'], d['y']),
                    (d['x'] - 30, d['y'] - d['r'] - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1)
    info = [
        f'stackcenter: stable={tracker._stable}/{STACK_FIND_STABLE}  '
        f'attempts={tracker.attempts}',
    ]
    if det is not None:
        info.append(f'mid=({det["x"]},{det["y"]}) r={det["r"]}')
    else:
        info.append('mid=None (need >=3 materials)')
    if tracker.result is not None:
        info.append(f'OK -> {tracker.result}')
    for i, t in enumerate(info):
        cv2.putText(display, t, (8, 400 + i * 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

    if det is not None:
        cv2.circle(display, (det['x'], det['y']), det['r'], (0, 255, 255), 3)
        cv2.circle(display, (det['x'], det['y']), 3, (0, 0, 255), -1)
        cv2.putText(display, f'MID ({det["x"]},{det["y"]})',
                    (det['x'] - 40, det['y'] - det['r'] - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

    # 【2026-11-08】'd'偏航可视化: 首尾圆心连线(有物料时), 与空环数字位
    # 兜底的黄线同款样式 —— 角度就是这条线和画面x轴的夹角。
    pts = getattr(tracker, 'tri_pts', None)
    if pts is not None and tracker.tri_angle is not None:
        cv2.line(display, (int(pts[0][0]), int(pts[0][1])),
                 (int(pts[1][0]), int(pts[1][1])), (0, 255, 255), 2)
        for p in pts:
            cv2.circle(display, (int(p[0]), int(p[1])), 5, (0, 255, 255), 2)
    return display


def draw_stackfind(display, tracker, target):
    """
    m/n/o 按色查坐标的调试显示(2026-09-25): ROI框 + 目标色检出圆框 +
    稳定计数/attempts。照 draw_stacking single 分支的风格。
    target=目标色名(不知道就传 None, 只画 ROI 框)。
    """
    H, W = display.shape[:2]
    cx, cy = W // 2, H // 2
    hw, hh = int(W * STACK_ROI_RATIO / 2), int(H * STACK_ROI_RATIO / 2)
    cv2.rectangle(display, (cx - hw, cy - hh), (cx + hw, cy + hh),
                  (255, 255, 255), 1)
    cv2.putText(display, 'STACK ROI', (cx - hw, cy - hh - 5),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    tname = material.COLOR_CODE.get(target, '?') if target else '?'
    det = tracker.last_det
    info = [
        f'stackfind[c{tname}]: stable={tracker._stable}/{STACK_FIND_STABLE}  '
        f'attempts={tracker.attempts}',
    ]
    if det is not None:
        info.append(f'det=({det["x"]},{det["y"]}) r={det["r"]}')
    else:
        info.append('det=None (target not found this frame)')
    if tracker.result is not None:
        info.append(f'OK -> {tracker.result}')
    for i, t in enumerate(info):
        cv2.putText(display, t, (8, 400 + i * 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

    if det is not None:
        col = material.COLOR_BGR.get(det['color'], (0, 255, 255))
        cv2.circle(display, (det['x'], det['y']), det['r'], col, 2)
        cv2.circle(display, (det['x'], det['y']), 3, col, -1)
        ccode = material.COLOR_CODE.get(det['color'], '?')
        cv2.putText(display, f'c{ccode}', (det['x'] - 12, det['y'] - det['r'] - 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2)
    else:
        cv2.putText(display, f'no target c{tname}', (8, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
    return display
