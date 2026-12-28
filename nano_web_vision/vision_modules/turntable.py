# -*- coding: utf-8 -*-
"""
工创赛·智能搬运 —— 视觉模块:转盘(原料区)任务码位置映射
=============================================================================
把金牌 zongchengxu20250724chusai.py 的 LOOP1/LOOP2「排除法判旋转方向→任务码
位置映射」逻辑抽成「给一帧→推进状态机」,循环/打包发送交给调度器。

【对应金牌函数】run_wukuaiyuanxin_A / run_wukuaiyuanxin_1 / run_wukuaiyuanxin_2 /
                main_logic_loop1 / main_logic_loop2 / LOOP1 / LOOP2
【对应串口指令】"3"(第一圈转盘)、"4"(第二圈转盘)
【相机】模组 朝下

【转盘场景】(比赛规则提取.txt)
    直径300mm电转盘,3个物料呈120°分布,6-10秒/圈,方向随机。
    3种颜色由二维码任务码指定(可取自6色中任意3种),转盘上每种各一个。

【金牌算法】
    1. 扫左下区 A1、右下区 A2 两个 ROI,纯色检测拿到颜色码。
       A1==A2 则重扫一次。
    2. 排除法:A3 = {转盘三色} - {A1,A2}。
       ★金牌硬编码 {1,2,3};本模块泛化成「任务码本批三色」集合,支持6色。
    3. 中央区先稳定抓到一个色记为 C_1(首发色)。
    4. 转盘转起来后,中央区色变成 C_2;当 C_2 != C_1,说明首发色已离开中央。
    5. is_clockwise = (A1 == C_1)   # 左区色==首发色 → 顺时针
       ★修正金牌瑕疵(2026-08-30): 金牌 B 的三元表达式两支相同, B 与 is_clockwise
         无关 → INDEX 永不随转向变(规则说"转向随机", 会抓错扇区)。本模块改成
         顺逆时针取不同的排列组(见 _build_orders), INDEX/INDEX1/INDEX2 均随转向变。
       B  = [A3, A2, A1]   (顺时针)  /  [A2, A1, A3]   (逆时针)
       B1 = [A2, A1, A3]   (顺时针)  /  [A1, A3, A2]   (逆时针)
       B2 = [A1, A3, A2]   (顺时针)  /  [A3, A2, A1]   (逆时针)
       INDEX  = B .index(任务码第1色)+1   # 第1个要抓的色在转盘第几个位置
       INDEX1 = B1.index(任务码第2色)+1
       INDEX2 = B2.index(任务码第3色)+1
    6. 发 f"{INDEX}{INDEX1}{INDEX2}456789" (9字符)
    第二圈(LOOP2)同构,用第二批任务码三色 + 各自的 C_1_loop2/C_2_loop2。

【状态机化】金牌是自旋 while 循环;本模块改成逐帧 update,避免阻塞调度器:
    阶段0 WAIT_C1 : 中央区连续N帧同色 → 记 c1, 进阶段1
    阶段1 WAIT_CHANGE: 中央区连续M帧色 != c1 → 转盘已转, 进阶段2
    阶段2 SCAN   : 扫 A1/A2/A3; 齐了就算 INDEX, 返回9字符, _sent=True

对外接口:
    detect_zone_color(frame, roi) -> 颜色码 '1'..'6' 或 None    单区单帧
    scan_three_zones(frame, batch_colors) -> (A1,A2,A3)          两区扫+排除法
    TurntableTracker                                  状态机
        update(frame, batch_colors) -> str(9字符) 或 None
        reset()
=============================================================================
"""
import cv2
import numpy as np
from . import material

# ---- ROI(640x480) ----
# 2026-09-16 相机物理转正后重标(align_calib2.png): 盘心(282,194) r≈168,
# 爪下物料在下方(~275,335), 其余两物料在左上(~186,138)/右上(~382,142)。
# 金牌 roi_params1=(150,300,160,160) 左下=A1; roi_params2=(330,300,160,160) 右下=A2
# 金牌 run_wukuaiyuanxin_2 的 detection_area=[220,80,200,200] 中央
ROI_A1 = (110, 60, 160, 160)    # 左上(黄的位置) = A1
ROI_A2 = (300, 60, 160, 160)    # 右上(绿的位置) = A2
ROI_CENTER = (190, 260, 190, 160)  # 爪下/中央(红的位置)

# ---- 稳定性参数 ----
STABLE_FRAMES = 3        # 中央区连续N帧同色才算稳(借 QRTracker 思路)
CHANGE_FRAMES = 3        # 中央区连续M帧 != c1 才认为转盘已转
MAX_SCAN_ATTEMPTS = 30   # SCAN 阶段扫不到色重试上限(帧数), 超了让调度方发失败兜底

IMPLEMENTED = True
HINT = '转盘: 把转盘放进C100下方, 先按1读任务码, 再按3/4'


def _roi_crop(frame, roi):
    """roi=(x,y,w,h) → 裁出子图。越界自动夹紧。"""
    x, y, w, h = roi
    H, W = frame.shape[:2]
    x = max(0, min(x, W - 1)); y = max(0, min(y, H - 1))
    w = max(1, min(w, W - x));  h = max(1, min(h, H - y))
    return frame[y:y + h, x:x + w]


def detect_zone_color(frame, roi, min_r=material.DISK_MIN_R, max_r=material.DISK_MAX_R):
    """
    【单区单帧】在 roi 内找物料,返回该区面积最大的物料颜色码('1'..'6')或 None。
    复用 material.detect_materials:关掉它的中央过滤(roi_ratio=None),自己喂裁好的子图。
    坐标会被 detect_materials 当作子图内坐标,这里只取颜色不取坐标,不影响。
    """
    sub = _roi_crop(frame, roi)
    if sub.size == 0:
        return None
    dets = material.detect_materials(sub, circle_task='turn', min_r=min_r, max_r=max_r, roi_ratio=None)
    if not dets:
        return None
    # 取面积最大的一个作为该区代表色
    best = max(dets, key=lambda d: d['area'])
    return material.COLOR_CODE[best['color']]


def scan_three_zones(frame, batch_colors, min_r=material.DISK_MIN_R,
                     max_r=material.DISK_MAX_R):
    """
    【两区扫 + 排除法】照金牌 run_wukuaiyuanxin_A。
    参数:
        frame         BGR图(640x480)
        batch_colors  本批任务码三色, 编号列表如 ['1','5','6'](用于排除法集合)
    返回 (A1, A2, A3), 均为颜色码 '1'..'6' 或 None。
    A1==A2 时本帧不可用(金牌会重扫, 这里返回让状态机下一帧再试)。
    """
    A1 = detect_zone_color(frame, ROI_A1, min_r, max_r)
    A2 = detect_zone_color(frame, ROI_A2, min_r, max_r)
    if A1 is None or A2 is None:
        return A1, A2, None
    # 金牌: A1==A2 重扫一次。逐帧模式下直接判为"本帧不可用"。
    if A1 == A2:
        return A1, A2, None
    # 排除法: A3 = {本批三色} - {A1, A2}
    # ★金牌硬编码 {'1','2','3'}; 这里泛化成任务码本批三色, 支持6色
    all_colors = set(str(c) for c in batch_colors)
    remaining = all_colors - {A1, A2}
    A3 = remaining.pop() if len(remaining) == 1 else None
    return A1, A2, A3


def _build_orders(A1, A2, A3, is_clockwise):
    """
    构建 B/B1/B2(转盘三区的排列), 用于在三种排列里查任务码三色。
    ★这是对金牌瑕疵的修正(2026-08-30): 金牌
        B  = [A3,A2,A1] if is_clockwise else [A3,A2,A1]   ← 两支相同, 瑕疵
        B1 = [A2,A1,A3] if is_clockwise else [A1,A3,A2]
        B2 = [A1,A3,A2] if is_clockwise else [A2,A1,A3]
    后果: B 与方向无关 → INDEX 永远不随转向变; 逆时针时只有 B1/B2 互换,
    是"半补偿"。规则明说"转向随机", 半补偿在方向反转时仍会抓错扇区。

    【几何依据】转盘三区 A1(左下)/A2(右下)/A3(排除法得出, 中央上方那块)。
    顺时针转, 物料经过三区的先后顺序是一种排列; 逆时针则顺序整体反转。
    顺时针三个查表数组 [A3,A2,A1]/[A2,A1,A3]/[A1,A3,A2] 是 A1/A2/A3 的三种
    不同循环排列。逆时针应取与顺时针【不同】的排列组——这里用整体轮换一位:
        顺时针: B=[A3,A2,A1]  B1=[A2,A1,A3]  B2=[A1,A3,A2]
        逆时针: B=[A2,A1,A3]  B1=[A1,A3,A2]  B2=[A3,A2,A1]
    特点: ① 两种方向三数组各不相同 → INDEX/INDEX1/INDEX2 都随方向变;
          ② 逆时针的 B1=顺时针的 B2、逆时针的 B2=顺时针的 B1, 与金牌
             B1/B2 互换的半补偿逻辑一致(保留金牌已验证对的部分);
          ③ 逆时针的 B 取顺时针的 B1, 补上了金牌 B 不随方向变的缺口。
    """
    if is_clockwise:
        B, B1, B2 = [A3, A2, A1], [A2, A1, A3], [A1, A3, A2]
    else:
        B, B1, B2 = [A2, A1, A3], [A1, A3, A2], [A3, A2, A1]
    return B, B1, B2


def compute_indices(A1, A2, A3, c1, batch_colors):
    """
    【核心映射】照金牌 main_logic_loop1。
    参数:
        A1,A2,A3     转盘三区颜色码
        c1           首发色(中央区最先稳定抓到的色), 颜色码
        batch_colors 本批任务码三色, 编号列表 ['1','5','6']
    返回 9 字符串 f"{INDEX}{INDEX1}{INDEX2}456789" 或 None(匹配失败)。
    """
    is_clockwise = (A1 == c1)
    B, B1, B2 = _build_orders(A1, A2, A3, is_clockwise)
    a0, a1, a2 = (str(c) for c in batch_colors[:3])
    try:
        INDEX = B.index(a0) + 1
        INDEX1 = B1.index(a1) + 1
        INDEX2 = B2.index(a2) + 1
    except ValueError:
        return None
    return f"{INDEX}{INDEX1}{INDEX2}456789"


class TurntableTracker:
    """
    转盘状态机(对应金牌 LOOP1/LOOP2, 去掉自旋 while, 改逐帧 update)。
    用法和 BoundaryTracker 一样: 每帧 update(), 返回 9 字符串或 None。
    返回 None = 还没出结果; 返回字符串 = 可发, 之后 _sent=True 只发一次。

    一个实例管"一圈"。第二圈(指令'a')由调度器 reset() 后用 batch2 再跑,
    结果快照到调度层 turntable_result2('4'=第一圈)。
    """
    # 阶段
    WAIT_C1 = 0
    WAIT_CHANGE = 1
    SCAN = 2
    DONE = 3

    def __init__(self, stable_frames=STABLE_FRAMES, change_frames=CHANGE_FRAMES,
                 max_attempts=MAX_SCAN_ATTEMPTS):
        self.stable_frames = stable_frames
        self.change_frames = change_frames
        self.max_attempts = max_attempts
        self.reset()

    def reset(self):
        self.phase = self.WAIT_C1
        self.c1 = None             # 首发色(中央区最先稳定抓到的色)
        self._center_color = None  # 中央区最近一帧的色(仅供调试显示)
        self._last_center = None   # WAIT_C1 防抖用的上一帧色(与 _center_color 分开)
        self._same_count = 0       # 中央区连续同色计数(WAIT_C1)
        self._diff_count = 0       # 中央区连续 !=c1 计数(WAIT_CHANGE)
        self.result = None         # 确认后的9字符
        self._sent = False
        self.scan_attempts = 0
        self._warned_no_task = False   # 调度方用: 没读任务码时只提醒一次
        self.INDEX = None          # 第1个要抓的色在转盘第几个位置(1/2/3)
        self.INDEX1 = None         # 第2个(任务5要用, 选扇区)
        self.INDEX2 = None         # 第3个(任务6要用, 选扇区)

    def _read_center(self, frame, min_r=material.DISK_MIN_R, max_r=material.DISK_MAX_R):
        """读中央区当前色(单帧)。"""
        return detect_zone_color(frame, ROI_CENTER, min_r, max_r)

    def update(self, frame, batch_colors, min_r=material.DISK_MIN_R,
               max_r=material.DISK_MAX_R):
        """
        传入本帧图 + 本批任务码三色(编号列表如 ['1','5','6'])。
        返回 9 字符串(可发) 或 None(还没出结果)。
        batch_colors 用于排除法集合 + INDEX 匹配, 必须是本批那 3 个色。
        """
        if self.result is not None:
            return self.result   # 已确认, 锁定输出

        cur = self._read_center(frame, min_r, max_r)
        self._center_color = cur   # 记录最近一帧中央色(供调试显示)

        # ---- 阶段0: 等首发色 C_1 ----
        # ★防抖必须用上一帧的色(_last_center)比, 不能用 _center_color——
        #   _center_color 在本函数开头第203行被 cur 覆盖了, 用它比永远 True, 防抖失效。
        if self.phase == self.WAIT_C1:
            if cur is not None:
                if cur == self._last_center:
                    self._same_count += 1
                else:
                    self._last_center = cur
                    self._same_count = 1
                if self._same_count >= self.stable_frames:
                    self.c1 = cur
                    self.phase = self.WAIT_CHANGE
                    self._diff_count = 0
            return None

        # ---- 阶段1: 等中央色变(转盘已转, 首发色离开中央) ----
        # ★金牌是"读到 c2 != c1 就跑", 逐帧版加连续M帧防抖。
        # 读不到色(cur is None)时【不衰减计数】:换盖/转盘边界瞬间常丢一帧,
        # 若用丢帧抵消已观察到的"色变", 会导致计数反复清零永远进不了SCAN。
        if self.phase == self.WAIT_CHANGE:
            if cur is None:
                pass   # 本帧没读到: 保持计数, 等下一帧
            elif cur != self.c1:
                self._diff_count += 1
            else:
                self._diff_count = max(0, self._diff_count - 1)
            if self._diff_count >= self.change_frames:
                self.phase = self.SCAN
                self.scan_attempts = 0
            return None

        # ---- 阶段2: 扫三区算 INDEX ----
        if self.phase == self.SCAN:
            self.scan_attempts += 1
            A1, A2, A3 = scan_three_zones(frame, batch_colors, min_r, max_r)
            if A1 is not None and A2 is not None and A3 is not None:
                res = compute_indices(A1, A2, A3, self.c1, batch_colors)
                if res is not None:
                    self.result = res
                    self.phase = self.DONE
                    # 解出 INDEX/INDEX1/INDEX2 供后续任务5/6选扇区
                    self.INDEX = int(res[0])
                    self.INDEX1 = int(res[1])
                    self.INDEX2 = int(res[2])
                    return res
            # 本帧没扫齐或匹配失败 → 下一帧再试, 直到达上限
            if self.scan_attempts >= self.max_attempts:
                # 达上限还没成 → 返回 None 让调度方发 FAIL_SIGNAL
                # (同 claw/ring: 不在这里置 _sent, 调度方按 attempts+result 统一发)
                self.phase = self.DONE
                return None
            return None

        return None

    @property
    def attempts(self):
        """SCAN 阶段已尝试帧数(供调度方判失败兜底, 同 BoundaryTracker.attempts)。"""
        return self.scan_attempts


def draw_turntable(display, tracker, batch_colors=None):
    """
    把转盘的 3 个 ROI 框 + 阶段/首发色/结果画到 display。
    tracker 可以是 None(只画 ROI 框和提示)。
    """
    # 实时读 A1/A2/CTR 三框的色, 画在各自框旁边(调试用: 看框到底读到啥)
    if display is not None and display.shape[0] > 0:
        for roi, name in [
            (ROI_A1, 'A1'),
            (ROI_A2, 'A2'),
            (ROI_CENTER, 'CTR'),
        ]:
            x, y, w, h = roi
            c = detect_zone_color(display, roi)
            cv2.rectangle(display, (x, y), (x + w, y + h), (255, 255, 255), 1)
            cv2.putText(display, f'{name}={c}', (x, y - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    if tracker is None:
        return display

    phase_name = {0: 'WAIT_C1', 1: 'WAIT_CHANGE', 2: 'SCAN', 3: 'DONE'}.get(
        tracker.phase, '?')
    info = [
        f'turntable: {phase_name}  c1={tracker.c1}  cur={tracker._center_color}',
        f'batch={batch_colors}  attempts={tracker.attempts}',
    ]
    if tracker.result is not None:
        info.append(f'OK -> {tracker.result}')
    for i, t in enumerate(info):
        cv2.putText(display, t, (8, 440 + i * 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    return display
