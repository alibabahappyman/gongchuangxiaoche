# -*- coding: utf-8 -*-
"""
工创赛·智能搬运 —— 视觉模块:色环定标(物料落在环里的位置+颜色)
=============================================================================
把金牌 zongchengxu20250724chusai.py 的 run_sehuanyuanxin2 抽成
「给一帧→推进状态机」, 循环/打包发送交给调度器。

【对应金牌函数】run_sehuanyuanxin2 (line 983) / run_sehuanyuanxin2_centered (line 1198)
【对应串口指令】"7"(色环第一次定标)、"8"(色环精细定标)
【相机】模组 朝下

【场景】物料放到地面的色环打分区(黑环+同心圆, 1环15分→6环1分)。
    视觉要告诉机械臂:物料落在哪、什么颜色, 机械臂据此微调摆放位置以冲高分环。
    外圈黑环是场地区域标记, 金牌算法不检测黑环颜色, 只靠物料圆定位。

【金牌算法】run_sehuanyuanxin2(line 983)实测逻辑:
    1. HoughCircles(minRadius=35, maxRadius=38) 找【中间的有色物料圆】(不是外圈黑环!)
    2. 在物料圆心画 1.4r 实心掩膜, 掩膜内判红/绿/蓝面积取最大 → 物料色
    3. 位置+颜色双阈值稳定(连续N帧同色且坐标抖动<阈值) → 发 f"{x:04}{y:04}{color}"
    金牌只认红绿蓝(硬编码), 本模块复用 material.detect_materials 扩展到 6 色。

【6色说明】比赛任务码颜色编号:红1 黄2 蓝3 绿4 黑5 浅蓝6, 全部支持。
    黑色物料靠 V<=50 阈值(见 material.py COLOR_RANGES['black']), 反光弱, 打光要稳。

【状态机化】金牌是自旋 while; 本模块改逐帧 update, 同 BoundaryTracker/ClawTracker:
    每帧 update() 返回 None(还没稳) 或 9字符(可发)。
    一个实例管「一次稳定确认」, 下次由调度器 reset() 后再跑。

对外接口:
    detect_ring_material(frame) -> dict 或 None   单帧:找落在环里的物料(6色)
    RingTracker                                 位置+颜色双稳定状态机
        update(frame) -> str(9字符) 或 None
        reset()
    draw_ring(display, tracker)                 画 ROI框+阶段/颜色/坐标/结果
=============================================================================
"""
import cv2
import numpy as np
from collections import Counter
from . import material
from . import ringdigit
from . import yolo_ring, ring_settings

# ---- 空板数字位链路选择(2026-09-29 接入 YOLO) ----
# 【为什么】ringdigit 黑字法在背景有黑块杂质时会定位错位; YOLO(ring_yolo.onnx,
# mAP50=0.995) 检测即分类, 背景杂质天然过滤。模型+onnxruntime 都在就走 YOLO,
# 否则回退原 ringdigit 链路(降级备份, 不删)。对 _update_digit 的差别:
#   YOLO: find_digit_positions 直接返回 (位号,x,y,r), 不需要 recognize_digit
#   ringdigit: find_digit_positions 只定位, 还要每位 recognize_digit 认号
_USE_YOLO_DIGIT = yolo_ring.is_ready()

# ---- 物料圆半径窗口(独立窄窗,不复用 material 宽窗) ----
# 【为什么独立】material.detect_materials 用 25/60 宽窗, 会优先抓外层大圆(r~58),
# 再因 1.4r 掩膜画出圆外, 把外环白底判成黑(5) —— 色环图实测全误判为黑。
# 色环场景里要找的是【中间的有色物料内核】(生成图内核直径~56, 真物料成像类似),
# 用 20/40 窄窗专命中内核, 避开外环。黑料图内核成像略大(r~37), 仍在窗内。
# 真距离/真物料到了, 用 learn_ring_position.py 实测后微调这两个值。
INNER_MIN_R = 18
INNER_MAX_R = 26
# 向后兼容: 旧名字保留(=新值), 别处若引用不崩
RING_MIN_R = INNER_MIN_R
RING_MAX_R = INNER_MAX_R

# ---- 检测区域(照金牌 run_sehuanyuanxin2 line 997-1003) ----
# 金牌用 433×(222/240) 的大方框居中, 基本覆盖全画面; 这里用中央 80% ROI 滤边缘杂物。
# 只留画面中央的圆, 避免把画面外的杂色判成环里物料。
RING_ROI_RATIO = 0.8

# ---- 稳定性参数(照金牌 line 1013-1018) ----
# 金牌: POSITION_STABLE_THRESHOLD=10, COLOR_STABLE_THRESHOLD=5, COLOR_CONFIDENCE=0.5
STABLE_FRAMES = 5            # 颜色稳定所需帧数(非连续, 窗口内占比)
POS_THRESHOLD = 10           # 位置抖动<此值算同一位置(金牌 10 像素)
COLOR_CONF = 0.6             # 窗口内主色占比阈值(金牌 0.5, 这里收一点防抖动误判)
MAX_SCAN_ATTEMPTS = 90       # 扫不到物料的重试上限(帧), 超了发失败兜底

# ---- 空板数字位识别(2026-08-30 接入 ringdigit) ----
# 【为什么独立于物料检测】规则: 物料放在数字【正上方把数字盖住】, 所以认数字必须在
#   【空板】上做(第一轮放物料前, 3 个数字都露着)。放完物料再认就盖住了。所以空板数字
#   位识别是【另一个流程】, 和 detect_ring_material(找物料圆)互不干扰:
#     - 空板 → find_digit_positions 找3位 → 每位 recognize_digit 认1/2/3 → 存坐标
#     - 放物料后 → detect_ring_material 找物料圆(已验证流程, 9字符报文不变)
# 【3 位要逐帧都稳才确认】单帧可能定位漂/某位低置信, 连续 DIGIT_STABLE_FRAMES 帧
#   三位都对齐(同 digit 集合 + 中心抖动<阈值)才算认全。
DIGIT_STABLE_FRAMES = 5      # 空板3位连续稳多少帧才算认全
DIGIT_POS_TOL = 25           # 同一位跨帧中心抖动<此值算同一位置(定位块比物料圆大, 放宽)
DIGIT_SCAN_ATTEMPTS = 90     # 空板扫不够3位/认不稳的重试上限
# ---- 单块降级(2026-09-25): 车停偏时可能只见 2 号位的数字, 1/3 出视野 ----
# 对中只需要 ring2(2号位)坐标, 1/3 认不认得出不影响发坐标。降级条件:
# 扫满 DIGIT_FALLBACK_ATTEMPTS 帧仍没认全3位, 且候选里只有 1~2 块、CNN 把
# 某块认成 2(过稳定确认) → 用该块质心当 ring2 回包。
DIGIT_FALLBACK_ATTEMPTS = 30 # 前 N 帧只走正常3位路径, 超了才允许降级
DIGIT_X_CENTER_LO = 200      # 2号位像素 x 辅助下限(上次实测 ring2 x=273)
DIGIT_X_CENTER_HI = 400      # 2号位像素 x 辅助上限(1号≈144, 3号≈400+; 拦"3误认成2")

# ---- 放置检测 1080p 精标模式(2026-09-08, 照金牌 run_sehuanyuanxin2_centered L1198) ----
# 【为什么】放置打分看偏心量: 满环(15分)要求偏心<=1.5mm。640x480 下定位抖动±2px
#   折成物理量就吃掉大半预算; 金牌精标专用 1920x1080(同视场 1px 物理尺寸缩到 1/3),
#   配极窄半径窗(它实测 160-165)锁死物料圆, 噪声立降 3 倍。
# 【分辨率切换在调度器】本模块只认帧: _update_hires 收到非 1080p 帧直接跳过,
#   切 1920x1080/切回 640x480 由 vision_main 统一管(见 _down_is_hi 块)。
# 【★已实测收紧 2026-09-08】capture_drift.py 8帧×2轮 1080p 实测: 物料r=127~136
#   (轮内抖动±2~4px, r=115/119是顶面错圈, r=140是外缘假圆)。
#   窗[122,140]: 下沿排掉顶面错圈(115/119), 上沿容纳r缩到127的正常帧+留曝光余量。
#   r=140 外缘假圆半径窗挡不住, 靠判色过滤兜底(暗帧判色0.00会被滤掉)。
#   ★若装车后放置距离变了(视场变), 重新跑 capture_drift.py 量真r再改此窗。
HI_RES_W, HI_RES_H = 1920, 1080       # 精标专用分辨率(金牌 L1223-1224)
HI_RES_MIN_R, HI_RES_MAX_R = 122, 140 # 实测窗(2026-09-08, 见上)
HI_RES_POS_THRESHOLD = 10             # 1080p 仍 10px(金牌 MAX_PIXEL_MOVE=10), 物理上比480p严3倍
HI_RES_STABLE_FRAMES = 3              # 金牌 STABLE_THRESHOLD=3, 高分辨率抖动小可用更少帧

IMPLEMENTED = True
HINT = '色环定标: 把物料放进中央色环区, 按7识别位置+颜色'


def detect_ring_material(frame, min_r=INNER_MIN_R, max_r=INNER_MAX_R,
                         roi_ratio=RING_ROI_RATIO):
    """
    【对外主接口·单帧】给一帧图, 找落在色环里的物料(6色), 返回面积最大的那个。
    复用 material.detect_materials(6色判色 + HoughCircles), 但用【独立窄窗】
    (INNER_MIN_R/INNER_MAX_R, 默认30/45)只找物料有色内核, 不抓外环大圆。
    再按「离画面中央最近」挑出环里的那个物料(物料落在环里, 环心≈画面中央)。

    返回 {'color','x','y','r','area'} 或 None(没找到)。
    """
    dets = material.detect_materials(frame, min_r=min_r, max_r=max_r,
                                    roi_ratio=roi_ratio)
    if not dets:
        return None
    # 物料落在色环里 → 离画面中央最近的那个最可能是「环里的物料」。
    # 比单纯取面积最大更稳: 画面边角可能扫到别的杂物, 中央才是环区。
    H, W = frame.shape[:2]
    cx, cy = W // 2, H // 2
    best = min(dets, key=lambda d: (d['x'] - cx) ** 2 + (d['y'] - cy) ** 2)
    return best


class RingTracker:
    """
    色环定标状态机(对应金牌 run_sehuanyuanxin2, 去掉自旋 while, 改逐帧 update)。
    用法: 每帧 update(frame), 返回 9字符(可发 f"{x:04}{y:04}{color}") 或 None(还没稳)。
    一个实例管「一次稳定确认」, 下次(任务8)由调度器 reset() 后再跑。

    稳定判据(双阈值, 照金牌):
        - 颜色: 最近 STABLE_FRAMES 帧里主色占比 >= COLOR_CONF
        - 位置: 连续帧坐标抖动 < POS_THRESHOLD
    两者都满足 → 确认, 锁定输出(金牌 return 的效果)。
    """
    def __init__(self, stable_frames=STABLE_FRAMES, pos_threshold=POS_THRESHOLD,
                 color_conf=COLOR_CONF, max_attempts=MAX_SCAN_ATTEMPTS):
        self.stable_frames = stable_frames
        self.pos_threshold = pos_threshold
        self.color_conf = color_conf
        self._mat_max_attempts = max_attempts   # 物料模式上限(原 max_attempts)
        # ---- 空板数字位识别(2026-08-30) ----
        # mode='material'(默认, 找物料圆+发9字符) / mode='digit'(空板认3个数字位)。
        # 【为什么加 mode】认数字和找物料是两件事: 空板才能认数字(物料一放就盖住),
        # 放物料后走原 9 字符流程。调度方/用户按场景 set_mode('digit') 切到空板数字位,
        # 认全了再 set_mode('material') 回去找物料。两模式 result 各自独立。
        self.apply_digit_settings(ring_settings.field_settings())
        self.digit_max_attempts = DIGIT_SCAN_ATTEMPTS
        # ---- 放置检测 1080p 精标模式(2026-09-08) ----
        # mode='hires': 高分辨率找物料圆。与 material 模式同一套双稳定判据,
        # 但参数用 HI_RES_* (更严的位置阈值+专用窄窗), 且只认 1080p 帧。
        # result 单独存 self.hires_result, 不碰 material 模式的 9 字符链路。
        self.hi_min_r = HI_RES_MIN_R
        self.hi_max_r = HI_RES_MAX_R
        self.hi_pos_threshold = HI_RES_POS_THRESHOLD
        self.hi_stable_frames = HI_RES_STABLE_FRAMES
        self.reset()

    def apply_digit_settings(self, params):
        self.digit_settings = ring_settings.validate(params)
        self.digit_stable_frames = params['stable']
        self.digit_pos_tol = params['tolerance']

    def reset(self):
        self.digit_candidates = []
        self.digit_boxes = []
        # ---- 物料模式状态(原有) ----
        self.color_hist = []        # 最近几帧判到的颜色名(可能含 None=没找到)
        self._last_center = None    # 上一帧物料中心
        self._stable_count = 0      # 连续位置稳定计数
        self.result = None          # 确认后的9字符(物料模式)
        self._sent = False
        self.scan_attempts = 0
        self._last_det = None       # 最近一帧检测(供调试显示)
        # ---- 数字位模式状态(新增) ----
        # mode: 'material'(默认) 或 'digit'(空板数字位)
        self.mode = 'material'
        self.digit_phase = 'legacy'  # 'coarse'只确认2; 'fine'必须认全1/2/3
        self.digit_positions = None  # 确认后的3位 list[(digit,x,y,r)] 按位号升序
        self._digit_hist = []        # 每帧认出的位 [(digit,x,y,r),...] 含None位
        self._digit_stable = 0       # 连续稳的帧数
        self._digit_attempts = 0     # 数字位模式帧计数
        self._last_digit_frame = None  # 上一帧3位(对齐用)
        # ---- 数字位·单块降级状态(2026-09-25) ----
        self._fb_last = None         # 降级: 上一帧认成2的那块(对齐用)
        self._fb_stable = 0          # 降级: 连续稳定计数
        # ---- hires 模式状态 ----
        self.hires_result = None     # 确认后的9字符(1080p 精标)
        self._hi_last_center = None
        self._hi_stable_count = 0
        self._hi_color_hist = []
        self._hi_scan_attempts = 0
        self._hi_last_det = None

    def set_mode(self, mode):
        """切换工作模式: 'material'(找物料圆+9字符) / 'digit'(空板认3个数字位)
        / 'hires'(1080p 放置精标, 9字符)。
        不清状态(各模式状态在 reset 里分开存), 只切路由。"""
        if mode not in ('material', 'digit', 'hires'):
            raise ValueError(f"mode must be 'material'/'digit'/'hires', got {mode!r}")
        self.mode = mode

    def update(self, frame, min_r=INNER_MIN_R, max_r=INNER_MAX_R):
        """
        传入本帧图。按当前 mode 路由:
          - 'digit'   : 空板数字位识别 → 返回 list[(digit,x,y,r)](认全3位) 或 None
          - 'hires'   : 1080p 放置精标 → 返回 9字符 或 None(非1080p帧直接None)
          - 'material': 找物料圆+稳定 → 返回 9字符(可发) 或 None
        各模式 result 互不干扰。
        """
        if self.mode == 'digit':
            return self._update_digit(frame)
        if self.mode == 'hires':
            return self._update_hires(frame)
        return self._update_material(frame, min_r=min_r, max_r=max_r)

    # =====================================================================
    # 空板数字位识别(2026-08-30 接入 ringdigit)
    # =====================================================================
    def _update_digit(self, frame):
        """
        空板数字位检测。coarse 只确认2号位; fine 必须认全1/2/3;
        legacy 保留旧的单块降级调试行为。确认均需跨帧位置稳定。

        返回的 r 是 find_digit_positions 给的定位块等效半径, 裁 ROI 用; x/y 是像素
        坐标, 给机械臂「这是几号位, 像素在哪」用。★不碰 9 字符报文(协议待定)。
        """
        if self.digit_positions is not None:
            return self.digit_positions   # 已认全, 锁定

        self._digit_attempts += 1
        # ---- 候选获取: YOLO(检测即分类) 或 ringdigit(黑字法+CNN) ----
        frame_dets = []   # 本帧认出的 [(digit,x,y,r)]
        if _USE_YOLO_DIGIT:
            # YOLO 直接给 (位号, x, y, r), 定位+认号一步到位
            self.digit_boxes = yolo_ring.detect(frame, self.digit_settings['conf'],
                                                 self.digit_settings['nms'])
            frame_dets = [(d['digit'], d['x'], d['y'], max(4, (d['w']+d['h'])//4))
                          for d in self.digit_boxes]
        else:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            positions = ringdigit.find_digit_positions(gray)   # list[(cx,cy,r,...)]
            # 每位裁 ROI 喂 CNN
            for p in positions:
                cx, cy, r = p[0], p[1], p[2]
                res = ringdigit.recognize_digit(frame, cx, cy, r)
                if res is not None:
                    frame_dets.append((res['digit'], cx, cy, r))
        self.digit_candidates = frame_dets.copy()
        if self.digit_phase == 'coarse':
            # 粗调只要2号位。1/3号位即使出画面也不影响确认。
            ring2 = [det for det in frame_dets if det[0] == 2]
            if len(ring2) != 1:
                self._last_digit_frame = None
                self._digit_stable = 0
                return None
            cur = ring2[0]
            last = self._last_digit_frame[0] if self._last_digit_frame else None
            if (last is not None
                    and abs(cur[1] - last[1]) <= self.digit_pos_tol
                    and abs(cur[2] - last[2]) <= self.digit_pos_tol):
                self._digit_stable += 1
            else:
                self._digit_stable = 1
            self._last_digit_frame = [cur]
            if self._digit_stable >= self.digit_stable_frames:
                # 保持3槽接口; 未见到的1/3号位不提供虚构坐标。
                self.digit_positions = [(1, None, None, None),
                                        (2, cur[1], cur[2], cur[3]),
                                        (3, None, None, None)]
                return self.digit_positions
            return None

        # 细调必须恰好认出1/2/3各一个; 不走旧的单块降级。
        if (self.digit_phase == 'fine'
                and (len(frame_dets) != 3
                     or {det[0] for det in frame_dets} != {1, 2, 3})):
            self._last_digit_frame = None
            self._digit_stable = 0
            return None
        # 旧调试模式仍允许30帧后的单块降级。
        if len(frame_dets) < 3:
            self._last_digit_frame = None
            if self.digit_phase == 'legacy':
                self._try_digit_fallback(frame_dets)
            return None

        # ---- 本帧齐了3位: 看跨帧是否对齐 ----
        # 位号集合相同(都是 {1,2,3})且对应位中心抖动<DIGIT_POS_TOL → 算一帧稳。
        frame_dets.sort(key=lambda d: d[0])   # 按位号 1/2/3 升序
        aligned = False
        if self._last_digit_frame is not None:
            ok = True
            for (d1, x1, y1, _), (d2, x2, y2, _) in zip(frame_dets, self._last_digit_frame):
                if d1 != d2 or abs(x1 - x2) > self.digit_pos_tol or \
                   abs(y1 - y2) > self.digit_pos_tol:
                    ok = False
                    break
            if ok:
                aligned = True
                self._digit_stable += 1
            else:
                self._digit_stable = 1   # 位号/位置跳变, 重新计数
        else:
            self._digit_stable = 1
        self._last_digit_frame = frame_dets

        if self._digit_stable >= self.digit_stable_frames:
            self.digit_positions = frame_dets
            return frame_dets

        return None

    def _try_digit_fallback(self, frame_dets):
        """
        单块降级(2026-09-25): 车停很偏时 1/3 号数字可能出视野, 只剩 2 号(或
        2+1块)。对中只需要 ring2 坐标, 所以扫满 DIGIT_FALLBACK_ATTEMPTS 帧仍没
        认全3位时, 若候选里恰有一块被 CNN 认成 2(连续 digit_stable_frames 帧同块
        同认出, 位置抖动<digit_pos_tol)且 x 在中部区间(拦"3 误认成 2"), 用它
        当 ring2 填进 digit_positions(1/3 号填 None 占位, 保证 [1] 取到 2 号)。
        正常路径优先: 认全3位的帧永远先走上面主流程, 降级只在持续缺位时触发。
        """
        if self.digit_positions is not None:
            return
        if self._digit_attempts < DIGIT_FALLBACK_ATTEMPTS:
            self._fb_last = None      # 还没到降级窗口, 清降级对齐状态
            self._fb_stable = 0
            return
        if not (1 <= len(frame_dets) <= 2):
            self._fb_last = None      # 3位齐(走主流程)或0位(没候选), 都不降级
            self._fb_stable = 0
            return
        # 候选里找"认成2且x居中"的块; 恰好多块都认成2时取 x 最靠中的
        cands = [d for d in frame_dets
                 if d[0] == 2 and DIGIT_X_CENTER_LO <= d[1] <= DIGIT_X_CENTER_HI]
        if not cands:
            self._fb_last = None
            self._fb_stable = 0
            return
        cur = min(cands, key=lambda d: abs(d[1] - 320))
        # 连续稳定确认(同主流程: 抖动<tol 才累计, 跳变清零重数)
        if self._fb_last is not None and \
                abs(cur[1] - self._fb_last[1]) <= self.digit_pos_tol and \
                abs(cur[2] - self._fb_last[2]) <= self.digit_pos_tol:
            self._fb_stable += 1
        else:
            self._fb_stable = 1
        self._fb_last = cur
        if self._fb_stable >= self.digit_stable_frames:
            # 仍填满3槽(vision_main 取[1]当ring2, build_place_plan 按位号查表):
            # 只有2号位是真坐标, 1/3 没见到填 None(放置计划对应步 x/y=None 已有处理)
            self.digit_positions = [(1, None, None, None),
                                    (2, cur[1], cur[2], cur[3]),
                                    (3, None, None, None)]
            print(f'  [色环·降级] 扫{self._digit_attempts}帧未认全3位, '
                  f'单块CNN认出2号位({cur[1]},{cur[2]}), 降级回包(只见{len(frame_dets)}块)')

    # =====================================================================
    # 放置检测 1080p 精标(2026-09-08, 照金牌 run_sehuanyuanxin2_centered)
    # =====================================================================
    def _update_hires(self, frame):
        """
        高分辨率(1920x1080)物料圆精标。逻辑与 _update_material 同一套双稳定
        判据(颜色窗口占比+位置抖动), 但:
          - 只认 1080p 帧(非 1080p 直接返回 None——分辨率切换由调度器负责,
            分辨率不对还硬跑会把窄窗/位置阈值全用错尺度)
          - 用 HI_RES_* 窄窗与更严阈值(HI_RES_POS_THRESHOLD 物理上比 480p 严 3 倍)
          - result 存 self.hires_result, 不碰 material 模式状态
        返回 9字符 或 None。报文格式与 material 模式相同(xxxx.yyyy.color),
        调度器发哪个模式的 result 由当时 mode 决定。
        """
        if self.hires_result is not None:
            return self.hires_result   # 已确认, 锁定

        H, W = frame.shape[:2]
        if (W, H) != (HI_RES_W, HI_RES_H):
            return None   # 不是 1080p 帧, 不跑(调度器负责切分辨率)

        self._hi_scan_attempts += 1
        det = detect_ring_material(frame, min_r=self.hi_min_r,
                                   max_r=self.hi_max_r,
                                   roi_ratio=RING_ROI_RATIO)
        self._hi_last_det = det

        if det is None:
            return None   # 同 material 模式: 短暂丢帧不清窗口

        # ---- 颜色稳定(同 material 模式的窗口占比逻辑) ----
        self._hi_color_hist.append(det['color'])
        if len(self._hi_color_hist) > self.hi_stable_frames * 2:
            self._hi_color_hist = self._hi_color_hist[-self.hi_stable_frames * 2:]
        recent = self._hi_color_hist[-self.hi_stable_frames:]
        non_none = [c for c in recent if c is not None]
        color_ok = False
        if len(non_none) >= self.hi_stable_frames:
            top, cnt = Counter(non_none).most_common(1)[0]
            color_ok = (cnt / len(non_none) >= self.color_conf and top == det['color'])

        # ---- 位置稳定(对首次中心判据, 照金牌 first_center) ----
        cur_center = (det['x'], det['y'])
        if self._hi_last_center is None:
            self._hi_last_center = cur_center
            self._hi_stable_count = 1
        else:
            dist = np.sqrt((cur_center[0] - self._hi_last_center[0]) ** 2 +
                           (cur_center[1] - self._hi_last_center[1]) ** 2)
            if dist < self.hi_pos_threshold:
                self._hi_stable_count += 1
                # 稳定期不更新锚点(对首次中心, 抖动不漂移)
            else:
                # 跳变: 重新锚到新中心, 颜色历史作废(照金牌)
                self._hi_last_center = cur_center
                self._hi_stable_count = 1
                self._hi_color_hist = [det['color']]

        # ---- 双阈值都满足 → 确认 ----
        if color_ok and self._hi_stable_count >= self.hi_stable_frames:
            code = material.COLOR_CODE[det['color']]
            self.hires_result = f"{det['x']:04}{det['y']:04}{code}"
            return self.hires_result

        return None

    # =====================================================================
    # 物料圆检测(原有, 9字符报文不变)
    # =====================================================================
    def _update_material(self, frame, min_r=INNER_MIN_R, max_r=INNER_MAX_R):
        """
        传入本帧图。返回 9字符(可发) 或 None(还没稳)。
        """
        if self.result is not None:
            return self.result   # 已确认, 锁定输出

        self.scan_attempts += 1
        det = detect_ring_material(frame, min_r=min_r, max_r=max_r)
        self._last_det = det

        if det is None:
            # 本帧没找到物料 → 不累加稳定计数, 也不清零(金牌: 保持窗口状态)
            # 丢帧/抖动导致的短暂 None 不应让窗口清空; 窗口靠下面 pop 截断自然淘汰。
            # 达上限由 vision_main 调度分支统一发兜底(同 claw, 不在这里置 _sent)。
            return None

        # ---- 颜色稳定: 窗口内主色占比 ----
        self.color_hist.append(det['color'])
        if len(self.color_hist) > self.stable_frames * 2:
            self.color_hist = self.color_hist[-self.stable_frames * 2:]
        recent = self.color_hist[-self.stable_frames:]
        non_none = [c for c in recent if c is not None]
        color_ok = False
        if len(non_none) >= self.stable_frames:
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
                self._stable_count = 1   # 位置跳变, 重新计数
        else:
            self._stable_count = 1
        self._last_center = cur_center

        # ---- 双阈值都满足 → 确认 ----
        if color_ok and self._stable_count >= self.stable_frames:
            code = material.COLOR_CODE[det['color']]
            self.result = f"{det['x']:04}{det['y']:04}{code}"
            return self.result

        # 还没稳: 达上限由 vision_main 调度分支统一发兜底
        return None

    @property
    def attempts(self):
        # 数字位模式用 _digit_attempts, hires 用 _hi_scan_attempts, 物料用 scan_attempts
        if self.mode == 'digit':
            return self._digit_attempts
        if self.mode == 'hires':
            return self._hi_scan_attempts
        return self.scan_attempts

    @property
    def max_attempts(self):
        if self.mode == 'digit':
            return self.digit_max_attempts
        if self.mode == 'hires':
            return self.digit_max_attempts   # 1080p 收帧慢, 同 digit 的 90 帧上限
        return self._mat_max_attempts


def draw_ring(display, tracker):
    """
    把色环定标的状态画到 display: 中央 ROI框 + 颜色/坐标/稳定计数/结果。
    tracker 可以是 None(只画提示)。
    """
    # 中央 ROI 框(RING_ROI_RATIO 决定大小)
    H, W = display.shape[:2]
    cx, cy = W // 2, H // 2
    hw, hh = int(W * RING_ROI_RATIO / 2), int(H * RING_ROI_RATIO / 2)
    cv2.rectangle(display, (cx - hw, cy - hh), (cx + hw, cy + hh),
                  (255, 255, 255), 1)
    cv2.circle(display, (cx, cy), 4, (255, 255, 255), 1)
    cv2.putText(display, 'RING ROI', (cx - hw, cy - hh - 5),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    if tracker is None:
        return display

    # ---- 数字位模式: 画3个数字位框 + 位号 + 稳定计数 + 认全结果 ----
    if tracker.mode == 'digit':
        # 本帧认出的位(对齐前的最近一帧)
        cur_frame = tracker._last_digit_frame
        info = [
            f'ring[digit]: stable={tracker._digit_stable}/{tracker.digit_stable_frames}  '
            f'attempts={tracker.attempts}',
        ]
        if cur_frame is not None:
            digits_str = ','.join(str(d[0]) for d in cur_frame)
            info.append(f'cur digits=[{digits_str}]')
        elif tracker._fb_last is not None:
            # 降级窗口中: 显示降级候选(2号位), 网页上能看到它正被单独跟踪
            info.append(f'fallback: 2@({tracker._fb_last[1]},{tracker._fb_last[2]}) '
                        f'stable={tracker._fb_stable}/{tracker.digit_stable_frames}')
        else:
            info.append('cur=None (no 3-pos this frame)')
        if tracker.digit_positions is not None:
            # 认全: 把3位坐标打出来(给机械臂「几号位在哪」)
            ps = ' '.join(f'{d}({x},{y})' for d, x, y, _ in tracker.digit_positions)
            info.append(f'OK -> {ps}')
            # 联动放置计划摘要(若 vision_main 已生成 _place_plan): 每步 颜色编号->ring位(坐标)
            # 用 COLOR_CODE 编号(1-6)显示, 不用中文名(GBK 终端乱码 + cv2 中文要画)
            plan = getattr(tracker, '_place_plan', None)
            if plan:
                for p in plan:
                    ccode = material.COLOR_CODE.get(p['color'], '?')
                    if p['x'] is not None:
                        coord = f'({p["x"]},{p["y"]})'
                    else:
                        coord = 'no-coord'
                    info.append(f'  {p["seq"]}.c{ccode} -> ring{p["ring"]} {coord}')
        for i, t in enumerate(info):
            cv2.putText(display, t, (8, 400 + i * 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
        # 画本帧认出的每个数字位框 + 位号
        if cur_frame is not None:
            for d, x, y, r in cur_frame:
                half = int(ringdigit.ROI_SCALE * r)
                half = max(ringdigit.ROI_MIN_HALF,
                           min(ringdigit.ROI_MAX_HALF, half))
                cv2.rectangle(display, (x - half, y - half),
                              (x + half, y + half), (0, 200, 255), 2)
                cv2.putText(display, str(d), (x - 8, y - half - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 200, 255), 2)
                cv2.circle(display, (x, y), 3, (0, 200, 255), -1)
        return display

    # ---- 1080p 精标模式: 画物料圆 + 稳定计数 + 结果(同物料风格, HUD 标 hires) ----
    if tracker.mode == 'hires':
        det = tracker._hi_last_det
        H, W = display.shape[:2]
        info = [
            f'ring[HIRES {W}x{H}]: stable={tracker._hi_stable_count}/'
            f'{tracker.hi_stable_frames}  attempts={tracker.attempts}',
            f'win=[{tracker.hi_min_r}-{tracker.hi_max_r}]  '
            f'cur={det["color"] if det else None}  '
            f'pos=({det["x"]},{det["y"]}) r={det["r"]}' if det
            else f'win=[{tracker.hi_min_r}-{tracker.hi_max_r}]  cur=None',
        ]
        if tracker.hires_result is not None:
            info.append(f'OK -> {tracker.hires_result}')
        for i, t in enumerate(info):
            cv2.putText(display, t, (8, 400 + i * 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        if det is not None:
            col = material.COLOR_BGR.get(det['color'], (0, 255, 255))
            cv2.circle(display, (det['x'], det['y']), det['r'], col, 2)
            cv2.circle(display, (det['x'], det['y']), 3, col, -1)
        return display

    # ---- 物料模式(原有) ----
    det = tracker._last_det
    info = [
        f'ring: stable={tracker._stable_count}/{tracker.stable_frames}  '
        f'attempts={tracker.attempts}',
        f'cur={det["color"] if det else None}  '
        f'pos=({det["x"]},{det["y"]}) r={det["r"]}' if det else 'cur=None',
    ]
    if tracker.result is not None:
        info.append(f'OK -> {tracker.result}')
    for i, t in enumerate(info):
        cv2.putText(display, t, (8, 400 + i * 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

    # 画本帧检测到的物料圆
    if det is not None:
        col = material.COLOR_BGR.get(det['color'], (0, 255, 255))
        cv2.circle(display, (det['x'], det['y']), det['r'], col, 2)
        cv2.circle(display, (det['x'], det['y']), 3, col, -1)
    return display
