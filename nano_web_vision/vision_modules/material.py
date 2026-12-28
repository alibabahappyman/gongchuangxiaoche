# -*- coding: utf-8 -*-
"""
工创赛·智能搬运 —— 视觉模块:物料识别
=============================================================================
从 learn_ring_position.py 抽取【识别核心】,供调度器调用。
原 learn_ring_position.py 保持能单独跑(交互式调参),这里只留"给一帧→返回结果"。

【对应金牌函数】run_wukuaiyuanxin_1 / run_sehuanyuanxin2 里的识别部分
【对应串口指令】"2"(物块检测)、"5/6"(爪子识别物块是否稳定)
【相机】模组 朝下

对外接口:
    detect_materials(frame) -> [{'color','x','y','r','area'}, ...]
    MaterialTracker         稳定性判定(连续N帧位置+颜色一致才确认)
=============================================================================
"""
from vision_modules import circle_settings
import cv2
import numpy as np
from collections import Counter

# ---- 颜色阈值(2026-08-31 模组相机·先用 C100 放宽版阈值) ----
# 【★本版是模组版】相机对调后模组朝下认色。
# 实测发现:笔记本光下模组颜色落进 C100 放宽版阈值(暗光策略版,S/V下沿压低)内,
#   认色对且找圆稳、出结果快(1-2秒)。而按模组实测收紧的窄阈值反而掩膜面积小、
#   圆心跳动凑不够稳定帧,慢到10秒。故先用 C100 放宽版阈值跑通逻辑。
# ★装车后采"现场光"版:若现场光下某色认不出或误认,再针对该色重采窄阈值替换。
# ★分色策略:各色H区间互不重叠(红两端/黄24-32/绿52-85/浅蓝95-105/蓝106-120),
#   V下沿全压到60,靠H分色。黑色V上沿70,与亮色V下沿60留10缝。
COLOR_RANGES = {
    'red': {
        # 2026-09-05 35cm 装车高度实测:红物料 H[171-177] S[175-194] V[190-213(中心)/86(边缘)]
        # H 带不动(0-10/170-180 居中);S 下沿 85→60、V 下沿 150→40 盖边缘暗部
        # (旧 V>=150 只罩住中心 ~1100px,1.4r 盘内红占比 16% 过不了 0.35 面积比过滤)
        'lower1': [0, 60, 40],    'upper1': [10, 255, 255],
        'lower2': [170, 60, 40],  'upper2': [180, 255, 255],
    },
    # 2026-09-06 Nano 现场光实测:S 下沿 100 识别不出(S 掉到 100 以下),压到 60;
    # H 从 24-32 放宽到 20-35(离红 H<=10 / 绿 H>=52 都有安全距离)
    'yellow':  {'lower': [20, 60, 60],   'upper': [35, 255, 255]},
    # 实测 H[106-116]。V下沿从130压到60。H上沿120避浅蓝
    'blue':    {'lower': [106, 80, 60],  'upper': [120, 255, 255]},
    # 实测 H[74-80](采样时)。★现场重采发现H漂到55-68(偏黄绿,打光/物料不同)
    # H窗口从72-82挪到52-85覆盖现场值,下沿52不撞黄32,上沿85不撞浅蓝95
    # S下沿80→70(现场S掉到73),V下沿60不变
    'green':   {'lower': [52, 70, 60],   'upper': [85, 255, 255]},
    # 实测 V[6-103]。V上沿从120收到70,给亮色让出60-70以上的空间,别再吞亮色
    # ★代价:黑色物料边缘V到103会漏判(只认V≤70的中心)。打光够亮时黑色中心V<50能判
    # 2026-09-26 黑色改【相对判黑】, 本表V上限不再使用(保留仅作参考):
    # probe_raw实测黑顶面V随光照30~130+漂移, 固定上限70漏判/130勉强/再高吞白板。
    # build_mask 黑色动态: V < 全图均值×0.7 且 S<60(实测黑p50≈均值0.58, 白底≈1.8)
    'black':   {'lower': [0, 0, 0],      'upper': [180, 255, 130]},
    # 模组重采 H[100-104] S[79-122] V[233-255](中心)+边缘样点。第4次采样H到110/S到53/V到152是脏点(吃反光),弃用。
    # 2026-09-06 Nano 现场光实测:V 下沿 220 识别不出(V 掉到 150-220),压到 60。
    # 2026-09-07 复测仍不识别:暖光下 H 整体下漂,物料 H 落进 96-99——绿(≤85)和浅蓝(≥100)
    # 之间的空档谁都不罩;且现场 S 可能超旧上沿 132。窗口放宽 H96-105 / S40-200:
    # 上沿 105 仍贴死蓝 106,下沿 96 离绿 85 留 11 缓冲。仍不行跑 probe_raw.py 看 BAND 实测值
    'light_blue': {'lower': [96, 40, 60], 'upper': [105, 200, 255]},
}
# 比赛任务码颜色编号:红1 黄2 蓝3 绿4 黑5 浅蓝6
COLOR_CODE = {'red': '1', 'yellow': '2', 'blue': '3',
              'green': '4', 'black': '5', 'light_blue': '6'}
CODE_TO_COLOR = {v: k for k, v in COLOR_CODE.items()}
COLOR_BGR = {'red': (0, 0, 255), 'yellow': (0, 255, 255), 'blue': (255, 0, 0),
             'green': (0, 255, 0), 'black': (255, 255, 255), 'light_blue': (255, 255, 0)}
DETECT_COLORS = ['red', 'yellow', 'blue', 'green', 'black', 'light_blue']

import copy as _copy
DEFAULT_RANGES = _copy.deepcopy(COLOR_RANGES)

# ---- 可选加载现场标定阈值(color_sampler.py 输出) ----
# config/material_color_thresholds.json 存在则覆盖 COLOR_RANGES, 不存在行为
# 与旧版完全一致。黑色是相对判黑, JSON 里 black 值不生效(build_mask 动态算)。
import os as _os
import json as _json
_THRESH_JSON = _os.path.join(_os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))),
                             'config', 'material_color_thresholds.json')
if not _os.path.exists(_THRESH_JSON):
    # 独立网页服务部署到 Nano 时，复用比赛程序的现场标定（只读）。
    _FIELD_THRESH_JSON = '/home/jetson/pm_vision/config/material_color_thresholds.json'
    if _os.path.exists(_FIELD_THRESH_JSON):
        _THRESH_JSON = _FIELD_THRESH_JSON
if _os.path.exists(_THRESH_JSON):
    try:
        with open(_THRESH_JSON, 'r', encoding='utf-8') as _f:
            _saved = _json.load(_f).get('ranges', {})
        for _c, _r in _saved.items():
            if _c in COLOR_RANGES and _c != 'black':
                COLOR_RANGES[_c] = _r
        print(f'[material] 已加载现场标定阈值: {_THRESH_JSON}')
    except Exception as _e:
        print(f'[material] 标定JSON加载失败({_e}), 用内置阈值')

# 物料圆半径窗口(金牌模式核心参数, 480P 标定值)
# 【两套窗口, 2026-09-09 定稿】物料放的位置不同, 成像大小不同:
#   MAT_*  地面窗口: 粗加工区/暂存区物料放地上。
#          2026-09-05 装车高度(35cm)实测 φ80 成像 r≈22-24 → 窗 18-30
#   DISK_* 转盘顶面窗口: 原料区物料放转盘上, 转盘总高 80-100mm 现场随机取值。
#          工作距离缩到 25-27cm, 成像放大 1.30-1.40x → r≈29-34(连续范围)。
#          窗取 26-38 罩住全高度区间; 上限 38 在色环扇区假圆激励区(40-42)
#          之下留余量。用 DISK_* 的模块: turntable.py / claw.py(物料都在盘上)。
# ★装车现场验证: 真物料分别放地上/转盘上看 Hough 报的 r, 超窗调这几个数
MAT_MIN_R = 18
MAT_MAX_R = 30
DISK_MIN_R = 26
DISK_MAX_R = 38
# 检测区域:只认画面中央70%,滤边缘杂物(金牌 run_sehuanyuanxin2 第997行)
ROI_RATIO = 0.7


def build_mask(hsv, color, gray_mean=None):
    """根据颜色名生成二值掩膜。红色两段阈值合并。
    黑色用【相对判黑】(2026-09-26): 固定V上限追着光照跑(70→100→130都是应急,
    probe_raw实测黑顶面V随光照30~130+漂移), 改为每帧按全图亮度均值动态定:
    V < 均值×0.7 且 S<60("比周围明显暗且没颜色")。实测黑顶面V p50≈均值×0.58,
    白底≈均值×1.8, 分离清楚。gray_mean由调用方传(detect_materials算好一次共用)。"""
    if color == 'red':
        m1 = cv2.inRange(hsv, np.array(COLOR_RANGES['red']['lower1']),
                              np.array(COLOR_RANGES['red']['upper1']))
        m2 = cv2.inRange(hsv, np.array(COLOR_RANGES['red']['lower2']),
                              np.array(COLOR_RANGES['red']['upper2']))
        return cv2.bitwise_or(m1, m2)
    if color == 'black' and gray_mean is not None:
        v = hsv[:, :, 2]
        s = hsv[:, :, 1]
        return cv2.inRange(v, np.array([0]), np.array([int(gray_mean * 0.7)])) & \
               cv2.inRange(s, np.array([0]), np.array([60]))
    return cv2.inRange(hsv, np.array(COLOR_RANGES[color]['lower']),
                            np.array(COLOR_RANGES[color]['upper']))


def build_all_masks(hsv, gray_mean=None):
    return {c: build_mask(hsv, c, gray_mean=gray_mean) for c in DETECT_COLORS}


def clean_mask(mask, erode_iter=1, dilate_iter=3):
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.erode(mask, kernel, iterations=erode_iter)
    mask = cv2.dilate(mask, kernel, iterations=dilate_iter)
    return mask


def find_material_circles(gray, min_r=MAT_MIN_R, max_r=MAT_MAX_R, votes=30):
    """【金牌做法】灰度图窄窗找物料圆。返回 [(x,y,r),...] 按半径降序。"""
    blurred = cv2.GaussianBlur(gray, (3, 3), 0)
    circles = cv2.HoughCircles(
        blurred, cv2.HOUGH_GRADIENT, dp=1, minDist=30,
        param1=50, param2=votes, minRadius=min_r, maxRadius=max_r)
    if circles is not None:
        cs = np.round(circles[0, :]).astype("int").tolist()
        cs.sort(key=lambda c: c[2], reverse=True)
        return cs
    return []


def classify_color_at(masks, x, y, r, candidate_colors=None):
    """【金牌做法】圆位置算各色面积取最大。返回 (颜色名,面积) 或 (None,0)。"""
    colors_to_check = candidate_colors if candidate_colors else DETECT_COLORS
    h, w = masks[colors_to_check[0]].shape
    rr = max(1, int(1.4 * r))
    circle_mask = np.zeros((h, w), np.uint8)
    cv2.circle(circle_mask, (x, y), rr, 255, -1)
    circle_area = cv2.countNonZero(circle_mask)
    areas = {c: cv2.countNonZero(cv2.bitwise_and(masks[c], circle_mask))
             for c in colors_to_check}
    best_color = max(areas, key=areas.get)
    best_area = areas[best_color]
    if best_area < 50:
        return None, 0
    # 面积比例过滤:真物料该色占比>0.35,假圆只有零星像素
    if circle_area > 0 and best_area / circle_area < 0.35:
        return None, 0
    return best_color, best_area


def detect_materials(frame, only_color=None, min_r=None, max_r=None,
                     roi_ratio=ROI_RATIO, circle_task=None, tuning=None, candidates=None):
    """
    【对外主接口】给一帧图,返回检测到的物料列表。
    参数:
        frame       BGR图(640x480)
        only_color  None=全6色,或 'red'/'yellow'/... 限定只找一种
        min_r/max_r 物料圆半径窗口(等标准物料来再标定)
        roi_ratio   只看画面中央多大比例(0.7=中央70%)
    返回: [{'color','x','y','r','area'}, ...]
    """
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    votes = 30
    if tuning is not None:
        min_r, max_r, votes = tuning['low'], tuning['high'], tuning['votes']
    elif circle_task or (min_r is None and max_r is None):
        min_r, max_r, votes = circle_settings.resolve(circle_task or 'material', min_r, max_r)
    circles = find_material_circles(gray, min_r or MAT_MIN_R, max_r or MAT_MAX_R, votes)
    # ROI限定:只留画面中央的圆
    if roi_ratio and circles:
        H, W = gray.shape
        rcx, rcy = W // 2, H // 2
        hw, hh = int(W * roi_ratio / 2), int(H * roi_ratio / 2)
        circles = [c for c in circles
                   if rcx - hw <= c[0] <= rcx + hw and rcy - hh <= c[1] <= rcy + hh]
    if candidates is not None:
        candidates.extend(circles)
    # 6色判色(黑色走相对判黑: gray_mean=全图灰度均值, 每帧动态定V上限)
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    gray_mean = float(gray.mean())
    masks = build_all_masks(hsv, gray_mean=gray_mean)
    morph_cfg = {'red': (1, 2), 'green': (2, 6), 'blue': (1, 3)}
    for c in masks:
        e, d = morph_cfg.get(c, (1, 3))
        masks[c] = clean_mask(masks[c], erode_iter=e, dilate_iter=d)
    candidate = [only_color] if only_color else None
    detections = []
    for (cx, cy, cr) in circles:
        color, area = classify_color_at(masks, cx, cy, cr, candidate)
        if color is not None:
            # 【质心修正(2026-09-26)】浅色物料顶面和白板对比度低, Hough 圆常被
            # 底下印刷色环抢走(圆心落在环心, 偏 5-15px)。用该色掩膜在圆内的
            # 质心修正: 物料像素永远集中在真实位置, 不受印刷环影响。
            # 质心离圆心超过 r 说明修正失效(掩膜被边缘/杂物污染), 保留原圆心。
            rr = max(1, int(1.4 * cr))
            m = masks[color][max(0, cy-rr):cy+rr, max(0, cx-rr):cx+rr]
            if m is not None and cv2.countNonZero(m) > 0:
                ys_, xs_ = np.nonzero(m)
                mx = cx - rr + int(xs_.mean())
                my = cy - rr + int(ys_.mean())
                if (mx - cx) ** 2 + (my - cy) ** 2 <= cr * cr:
                    cx, cy = mx, my
            detections.append({'color': color, 'x': cx, 'y': cy, 'r': cr, 'area': area})
    # 同色去重(2026-09-16): 斜视角下同一物料常出2个圆(顶面小圆+底面大圆),
    # 颜色相同且圆心距 < 两圆半径和 → 是同一物料, 只留半径大的【底面大圆】。
    # ★质心修正(上面)会把双圆各自拉向同一物料中心, 两圆心距变小但去重
    #   仍按 半径和 判——不影响(还更容易判成同一块)。
    # 为什么取大圆: 爪子夹的是物料底部, 底面圆心=物料在盘面的真实落点;
    #   顶面圆受视角倾斜影响有视移, 且大小随物料高度/车距漂移, 不可靠。
    # 原因: find_material_circles 的 minDist=30 远小于物料直径, 挡不住这种双圆。
    deduped = []
    for det in sorted(detections, key=lambda d: d['r'], reverse=True):
        dup = False
        for keep in deduped:
            if keep['color'] == det['color']:
                dist = ((det['x'] - keep['x']) ** 2 + (det['y'] - keep['y']) ** 2) ** 0.5
                if dist < det['r'] + keep['r']:
                    dup = True
                    break
        if not dup:
            deduped.append(det)
    return deduped


class MaterialTracker:
    """
    稳定性判定(金牌做法:位置抖动<阈值 连续N帧)。
    连续N帧位置稳+颜色一致 → 首次确认,返回该目标。
    已确认的目标锁定,不重复输出(金牌 return 的效果)。
    """
    def __init__(self, pos_threshold=10, stable_frames=3, color_conf=0.7):
        self.pos_threshold = pos_threshold
        self.stable_frames = stable_frames
        self.color_conf = color_conf
        self.targets = []

    def update(self, detections):
        """传入本帧检测,返回【本帧新确认】的目标 [{'color','x','y','r','id'},...]。"""
        n_existing = len(self.targets)
        matched = [False] * n_existing
        pair = [None] * len(detections)
        for j, det in enumerate(detections):
            cx, cy, color = det['x'], det['y'], det['color']
            best_idx, best_dist = -1, 1e9
            for i in range(n_existing):
                if matched[i]:
                    continue
                t = self.targets[i]
                if t['color_hist'] and t['color_hist'][-1] is not None \
                   and t['color_hist'][-1] != color:
                    continue
                d = np.sqrt((cx - t['center'][0])**2 + (cy - t['center'][1])**2)
                if d < self.pos_threshold * 2 and d < best_dist:
                    best_idx, best_dist = i, d
            if best_idx >= 0:
                pair[j] = best_idx
                matched[best_idx] = True
        # 更新已配对
        for j, det in enumerate(detections):
            if pair[j] is not None:
                t = self.targets[pair[j]]
                prev = t['center']
                d = np.sqrt((det['x']-prev[0])**2 + (det['y']-prev[1])**2)
                t['center'] = (det['x'], det['y'])
                t['color_hist'].append(det['color'])
                if d < self.pos_threshold:
                    t['stable_count'] += 1
                else:
                    t['stable_count'] = max(0, t['stable_count'] - 2)
        # 未配对衰减
        for i in range(n_existing):
            if not matched[i]:
                self.targets[i]['color_hist'].append(None)
                self.targets[i]['stable_count'] = max(0, self.targets[i]['stable_count'] - 1)
        # 新目标
        for j, det in enumerate(detections):
            if pair[j] is None:
                self.targets.append({
                    'id': len(self.targets),
                    'center': (det['x'], det['y']),
                    'color_hist': [det['color']],
                    'stable_count': 0, 'confirmed': False, 'locked': False,
                    'r': det['r']})
        # 裁剪历史
        for t in self.targets:
            if len(t['color_hist']) > self.stable_frames * 3:
                t['color_hist'] = t['color_hist'][-self.stable_frames*3:]
        # 清理长期未配对且未确认的目标(防 targets 无限增长):
        # 已确认/锁定的目标保留(可能后续帧还要用); 未确认且连续 STALE_LIMIT 帧没配上的
        # 多半是 HoughCircles 抖出来的假圆, 直接丢弃。
        STALE_LIMIT = self.stable_frames * 5
        self.targets = [t for t in self.targets
                        if t['locked']
                        or sum(1 for c in t['color_hist'] if c is None) < STALE_LIMIT]
        # 首次确认
        newly_confirmed = []
        for t in self.targets:
            if t['locked']:
                continue
            recent = [c for c in t['color_hist'][-self.stable_frames:] if c is not None]
            if len(recent) >= self.stable_frames:
                top, cnt = Counter(recent).most_common(1)[0]
                if cnt / len(recent) >= self.color_conf \
                   and t['stable_count'] >= self.stable_frames:
                    t['confirmed'] = True
                    t['locked'] = True
                    newly_confirmed.append({'color': top, 'x': t['center'][0],
                                            'y': t['center'][1], 'r': t['r'], 'id': t['id']})
        return newly_confirmed

    def reset(self):
        self.targets = []


def draw_detections(display, detections, confirmed=None):
    """把检测结果画到 display 上(细框=检测,粗框+OK=确认)。返回 display。"""
    confirmed = confirmed or []
    for det in detections:
        c = det['color']
        cv2.circle(display, (det['x'], det['y']), det['r'], COLOR_BGR[c], 1)
    for cf in confirmed:
        c = cf['color']
        r = cf.get('r', 30)
        cv2.circle(display, (cf['x'], cf['y']), r, COLOR_BGR[c], 3)
        cv2.circle(display, (cf['x'], cf['y']), 3, COLOR_BGR[c], -1)
        send_str = f"{cf['x']:04}{cf['y']:04}{COLOR_CODE[c]}"
        cv2.putText(display, f'{c}({COLOR_CODE[c]}) {send_str}',
                    (cf['x'] - r, cf['y'] - r - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, COLOR_BGR[c], 2)
        cv2.putText(display, 'OK', (cf['x'] - 10, cf['y'] + r + 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
    return display
