# -*- coding: utf-8 -*-
"""
工创赛·智能搬运 —— 视觉模块:爪子抓取后稳定(任务码第2/3色定位)
=============================================================================
把金牌 zongchengxu20250724chusai.py 的 run_wukuaiyuanxin_xuanzequyu 抽成
「给一帧→推进状态机」,循环/打包发送交给调度器。

【对应金牌函数】run_wukuaiyuanxin_xuanzequyu(i, yanse)
【对应串口指令】"5"(抓完第1个,识别第2个是否稳定)、
                "6"(抓完第2个,识别第3个是否稳定)
                (2026-09-09 定稿: b/c = 第二圈第2/3块, 已入 COMMANDS, 同本函数逻辑)
【相机】模组 朝下

【场景】机械臂抓完上一个物块后, 转盘还在转, 下一个要抓的物块(指定色)转到了
    某个扇区。STM32 发 5/6, 视觉在对应 ROI 找该色物块, 连续N帧位置稳定后
    报坐标, 告诉机械臂"可以去抓了"。

【金牌算法】run_wukuaiyuanxin_xuanzequyu(i, yanse):
    1. 按 i 选 ROI(物块转到的扇区):
         i=1 → 正下方A3   (220,120,200,140)
         i=2 → 右下A2     (320,300,200,160)
         i=3 → 左下A1     (80,300,200,160)
         i=0 → 爪子识别区  (210,300,220,160)  兜底
    2. 在 ROI 内 HoughCircles 找圆, 判色, 只认 yanse(指定色)的圆。
    3. 连续 stable_threshold=20 帧位置抖动<10 → 稳定 → 发数据。
    ★金牌瑕疵: ① 颜色只认红绿蓝(硬编码, 且绿码="2"跟本工程黄=2冲突);
               ② 稳定后 send_data("987654321") 发的是握手串不是真坐标。
      本模块: ① 复用 material.detect_materials(6色);
             ② 发真坐标 f"{x:04}{y:04}{区号}" —— 【2026-10-30 协议定稿】
               第9位=区号(1=正下爪下区, 2=右上), 主控据此选抓取动作;
               原第9位色号不再回传(主控发指令时已知目标色)。

【状态机化】金牌是自旋 while; 本模块改逐帧 update, 同 BoundaryTracker/TurntableTracker:
    每帧 update() 返回 None(还没稳) 或 9字符(可发)。

对外接口:
    select_roi(index)               -> roi=(x,y,w,h)   按INDEX选扇区
    detect_zone_material(frame, roi, target_color) -> dict 或 None
        在 roi 内找 target_color 的物块, 返回面积最大的那个 {'x','y','r','color','area'}
    ClawTracker                                        状态机
        update(frame, index, target_color) -> str(9字符) 或 None
        reset()
=============================================================================
"""
import time
from collections import deque

import cv2
import numpy as np
from . import material

# ---- ROI(640x480) ----
# 2026-09-16 相机物理转正后重标(align_calib2.png): 爪下物料在(~275,335)。
# ★几何变了: 金牌 A1/A2 在左下/右下, 相机转正后另外两个物料在左上/右上,
#   claw 的扇区 ROI 也要跟着转盘实际几何走(与 turntable.py 的 A1/A2 一致)。
# i=1 → 正下方爪下区; i=2 → 右上; i=3 → 左上; i=0 → 爪子识别区(兜底)
ROI_BY_INDEX = {
    # 【2026-10-29 按实际停位收紧】主控按区号执行写死抓取动作, 框=爪子容差:
    # 物料停进框才报(必然抓得到), 停不进就不报等下一圈。框中心=现场实测停位:
    #   区1: 停位散布 (302,322)/(315,300)/(290,301) → 中心取(295,308), ±65/±65
    #   区2: 停点有弧段: 蓝杯(455,105) / 黄杯(~445,115)/(红~420,105),
    #        中心取(415,110), ±80/±60
    1: (230, 243, 130, 130),   # 正下方 爪下区(停位中心295,308)
    # 【2026-10-30 临时放宽收停位】现场帧显示黄杯停在框左下角、杯底贴下沿
    #   (贴边轮廓会被丢弃→区2永远报不出)。先放大左移收集多轮 pos=(x,y),
    #   记够停位散布后再收紧成 ±容差框。旧框 (335,50,160,120)。
    2: (305, 60, 160, 150),    # 右上 (2026-12-16: 宽度对齐区3=160, 中心(385,135)不变)
    3: (110, 60, 160, 150),    # 左上 (2026-12-16: 高度对齐区2=150, 顶边同y=60)
    0: (245, 277, 110, 90),    # 兜底=爪下区
}

# ---- 稳定性参数 ----
# 【2026-10-29 两套门并存, 按物料序号分流】
#   物料1(指令2/a) → 速度门 strict=True: 物料静止+转盘随时起步, 分不清
#     "刚停稳/快转走", 必须见"从动到静"才报(见下方速度门参数)。
#   物料2/3(指令3/4/b/c) → 位置门 strict=False: 物料是随转盘转动送进白框
#     的, 进框即停稳, 连续稳定帧就报, 不等转动(转盘自主转停, 停留期足够
#     机械臂抓完; 现场实测停留过短再回调)。
# 2026-10-28 曾整体废弃位置门换速度门; 后确认转盘自主转停、物料2/3随转
# 进框无"静止起步"风险, 位置门对物料2/3恢复使用。
STABLE_FRAMES = 6           # 位置门: 连续6帧位移在容差内 → 报(物料2/3)
POS_THRESHOLD = 5           # 位置门: 帧间位移≤5px算静止(检测噪声容差)

# 速度门参数(单位 px/s, 按真实帧间隔dt折算, 不按帧数——6FPS不稳定):
# 本工程转盘转速约60-100px/s(r~100px, 6-10s/圈), 静止检测抖动约6-18px/s,
# 两个门限余量都够; 30/25之间留死区防临界抖动。
MOTION_SPEED_PX_S = 30.0    # ≥此速度连续MOTION_FRAMES帧 → 确认本周期确实转过
MOTION_FRAMES = 2
NEAR_STOP_SPEED_PX_S = 25.0 # 见过动后 ≤此速度连续STOP_FRAMES帧 → 停稳, 报坐标
STOP_FRAMES = 3
# 【2026-10-29 起步坡误报修复】报停还要求"见过真正快过"(峰值≥此值)。
# 实测漏洞: 指令发出时物块正从静止起步, 速度曲线0→慢→快, 起步慢速段
# (<25px/s)持续3帧以上被当成"停稳"误报, 随后转盘加速物料被带走, 机械臂抓空。
# 转盘正常转动60-100px/s, 真停稳前峰值必超40; 起步坡峰值~20永远不够报。
PEAK_SPEED_PX_S = 40.0
# 【2026-10-29 二次修复】单帧检测跳变伪造"快转": 质心修正/Hough↔轮廓兜底切换时
# 中心一帧跳20-30px, dt≈0.16s 算出速度>100px/s, 一帧攒满 Move=2/2 还把峰值顶过
# 40, 随后真静止被当停稳误报(实测静止发3直接返回)。转盘是真运动: 连续多帧
# 每帧都在走, 累计位移随时间涨(60px/s转半秒≥30px); 检测跳变是孤立的: 一帧
# 大跳后立刻回位/静止。所以"见过动"还要累计位移够量才算数。
MOTION_DIST_PX = 40.0       # 快速帧累计位移≥此值才认"确实在转"(跳变凑不出)
DT_MIN_S = 0.02             # 帧间隔有效范围: 卡顿/断流算出假速度 → 重建基线
DT_MAX_S = 0.25
MAX_SCAN_ATTEMPTS = 180     # 找不到该色物块的重试上限(帧), 超了发失败兜底
MAX_SCAN_SECONDS = 25.0     # 实际帧率可达30+FPS; 用时间限制覆盖一轮转盘等待
# 2026-10-29 实测: 6FPS下60帧仅10s, 转盘把目标送进区+判稳共需~15s, 必然撞线;
# 提到180帧(~30s, 约两三圈). 现场若嫌兜底等太久再按实际节奏回调

IMPLEMENTED = True
HINT = '爪子稳定: 抓完上一个后, 转盘转到位, 按5/6识别下一个物块位置'


def select_roi(index):
    """按 INDEX 选 ROI。index 不在 {0,1,2,3} 时用 0(爪子区)兜底。"""
    return ROI_BY_INDEX.get(int(index), ROI_BY_INDEX[0])


def _roi_crop(frame, roi):
    """roi=(x,y,w,h) → 裁出子图。越界自动夹紧。"""
    x, y, w, h = roi
    H, W = frame.shape[:2]
    x = max(0, min(x, W - 1)); y = max(0, min(y, H - 1))
    w = max(1, min(w, W - x));  h = max(1, min(h, H - y))
    return frame[y:y + h, x:x + w]


def detect_by_color_contour(frame, roi, target_color, min_area=800):
    """
    【纯颜色兜底 2026-10-04】物料被爪夹部分遮挡时 Hough 圆边断掉找不到,
    改用目标色掩膜轮廓质心定位,不依赖完整圆形边缘。
    返回 {'x','y','r','color','area'}(坐标已换算回全图) 或 None。
    min_area=800px(约等于 r~16 的盘面) 滤掉零星反光;质心在被挡时往露出侧
    偏几个px, 遮挡<1/4 时偏差在机械臂容差内。
    """
    x0, y0, w0, h0 = roi
    sub = _roi_crop(frame, roi)
    if sub.size == 0:
        return None
    hsv = cv2.cvtColor(sub, cv2.COLOR_BGR2HSV)
    gray = cv2.cvtColor(sub, cv2.COLOR_BGR2GRAY)
    mask = material.build_mask(hsv, target_color, gray_mean=float(gray.mean()))
    mask = material.clean_mask(mask)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < min_area:
            continue
        # 【2026-10-29】贴边轮廓不要: 转盘物料停稳后应完整落在 ROI 内,
        # 轮廓碰到 ROI 边界的必然是画外物入镜(画面顶边的红杯实测报出过
        # 假坐标)或还没转进来的物料。留2px余量防坐标取整误判。
        bx, by, bw, bh = cv2.boundingRect(cnt)
        if bx <= 2 or by <= 2 or bx + bw >= w0 - 2 or by + bh >= h0 - 2:
            continue
        if best is None or area > best[1]:
            best = (cnt, area)
    if best is None:
        return None
    cnt, area = best
    # 【2026-10-29】等效半径下限: 兜底只按面积800px(r~16)过滤, 红色小块杂物
    # (盘边反光/画外物入镜)能钻进来, 实测把杂物坐标当了目标报出。
    # 真物料成像 r 29-34(DISK窗26-38), 遮挡露出60%时等效r仍~20, 卡18既滤杂物
    # 又不误伤遮挡场景。r_eq由面积反推, 与DISK_MIN_R不同源(轮廓不完整不是整圆)。
    r_eq = int(np.sqrt(area / np.pi))
    if r_eq < 18:
        return None
    m = cv2.moments(cnt)
    if m['m00'] == 0:
        return None
    cx = int(m['m10'] / m['m00'])
    cy = int(m['m01'] / m['m00'])
    return {'x': cx + x0, 'y': cy + y0, 'r': r_eq,
            'color': target_color, 'area': area, 'source': 'contour'}


def detect_zone_material(frame, roi, target_color,
                         min_r=material.DISK_MIN_R, max_r=material.DISK_MAX_R):
    """
    【单区单帧】在 roi 内找 target_color 的物块。
    复用 material.detect_materials(roi_ratio=None 关中央过滤), 过滤出指定色,
    返回面积最大的一个 {'x','y','r','color','area'}(坐标已换算回全图) 或 None。
    target_color 是颜色名如 'red', 不是编号。
    """
    # 绿色现场圆边时隐时现, Hough 与轮廓圆心交替跳动会被速度门误判为转动。
    # 抓取任务对绿色固定用轮廓质心, 同一任务不再切换定位基准。
    if target_color == 'green':
        return detect_by_color_contour(frame, roi, target_color)
    x0, y0 = roi[0], roi[1]
    sub = _roi_crop(frame, roi)
    if sub.size == 0:
        return None
    dets = material.detect_materials(sub, circle_task='turn', min_r=min_r, max_r=max_r, roi_ratio=None)
    if not dets:
        # 【兜底 2026-10-04】Hough 找不到圆(物料被爪夹遮挡/圆边断裂)时,
        # 改用纯颜色轮廓质心定位——不依赖完整圆形, 露出一部分也能定位。
        return detect_by_color_contour(frame, roi, target_color)
    # 只留指定色
    cand = [d for d in dets if d['color'] == target_color]
    if not cand:
        # 【兜底 2026-10-04】圆找到了但全不是目标色(可能是遮挡圆被判成底色),
        # 也走颜色轮廓兜底一次——两种结果取"信得过"的: 圆法坐标准, 优先圆。
        alt = detect_by_color_contour(frame, roi, target_color)
        if alt is not None:
            return alt
        return None
    best = max(cand, key=lambda d: d['area'])
    # 坐标从子图换算回全图
    return {
        'x': best['x'] + x0,
        'y': best['y'] + y0,
        'r': best['r'],
        'color': best['color'],
        'area': best['area'],
        'source': 'hough',
    }


class ClawTracker:
    """
    爪子稳定状态机(对应金牌 run_wukuaiyuanxin_xuanzequyu, 去掉自旋 while, 改逐帧 update)。
    用法: 每帧 update(frame, index, target_color), 返回 9字符(可发) 或 None(还没稳)。
    一个实例管"一次稳定确认"。下次(任务6)由调度器 reset() 后再跑。

    index        1/2/3/0, 决定看哪个扇区(由转盘任务的 INDEX1/INDEX2 推出)
    target_color 颜色名('red'/'yellow'/...), 任务码第2/3色
    """
    def __init__(self, stable_frames=STABLE_FRAMES, pos_threshold=POS_THRESHOLD,
                 max_attempts=MAX_SCAN_ATTEMPTS, strict=True):
        # stable_frames/pos_threshold 已废弃(速度门取代位置门), 保留参数兼容旧调用
        self.stable_frames = stable_frames
        self.pos_threshold = pos_threshold
        self.max_attempts = max_attempts
        # strict=True  走"从动到静"速度门(物料1: 指令2/a, 物料静止+转盘随时
        #              起步, 分不清刚停/快走, 必须亲眼看一次转动再停才报)
        # strict=False 位置门直报(物料2/3: 指令3/4/b/c, 物料是随转盘转动
        #              送进白框的, 进框即停稳, 连续稳定帧就报, 不用等转动)
        self.strict = strict
        self.reset()

    def reset(self):
        self._prev_center = None    # 上一帧目标色中心(测速基线)
        self._prev_t = None         # 上一帧时间戳 time.monotonic()
        self._motion_frames = 0     # 连续高速帧计数(≥MOTION_SPEED_PX_S)
        self._low_frames = 0        # 连续低速帧计数(≤NEAR_STOP_SPEED_PX_S)
        self._motion_seen = False   # 本周期是否"亲眼见过转动"——铁律: 没见过
                                    # 动的静止不许报(可能是窗口尾巴)
        self._motion_dist = 0.0     # 快速帧累计位移(跳变防护用, 2026-10-29)
        self._peak_speed = 0.0      # 本周期见过的最大速度(峰值门槛用, 2026-10-29)
        self.result = None          # 确认后的9字符
        self._sent = False
        self.scan_attempts = 0
        self.scan_started = None
        self._stable_count = 0      # 位置门稳定帧计数(strict=False用, 2026-10-29)
        self._last_pos = None       # 位置门上一帧位置(strict=False用)
        self._pos_history = deque() # 最近0.6秒的目标中心, 防高帧率下慢转误报
        self._last_det = None       # 最近一帧检测(供调试显示)
        self._last_speed = 0.0      # 最近一帧速度(供HUD显示)
        self._warned_no_task = False

    def _reset_speed_baseline(self):
        """只重建测速基线, 保留 _motion_seen(短暂漏检不用从头等'见过动')。"""
        self._prev_center = None
        self._prev_t = None
        self._motion_frames = 0
        self._low_frames = 0
        self._motion_dist = 0.0
        # 峰值随基线一起重建: 漏检期间攒的旧峰值属于上一个运动周期,
        # 留着会让新周期没见过快转就借旧峰值过门槛(又是窗口尾巴风险)。
        self._peak_speed = 0.0

    def update(self, frame, index, target_color, min_r=material.DISK_MIN_R,
               max_r=material.DISK_MAX_R):
        """
        传入本帧图 + 扇区index + 目标色(颜色名)。
        返回 9字符(可发 f"{x:04}{y:04}{color}") 或 None(还没稳)。

        两套门(2026-10-29, 按 strict 分流):
        strict=True 速度门(物料1): 见过动才许报停——
          ① speed≥30px/s 连续2帧且累计位移≥40px → _motion_seen=True
          ①.5 峰值≥40px/s(挡起步坡慢速段)
          ② speed≤25px/s 连续3帧 → 停稳, 报坐标
          进来时就是静止的 → 永远卡在①, 等转盘下一轮转动。
        strict=False 位置门(物料2/3): 物料随转盘转进白框, 进框即停稳,
          连续 STABLE_FRAMES 帧位移≤pos_threshold 就报, 不等转动。
        """
        if self.result is not None:
            return self.result   # 已确认, 锁定输出

        self.scan_attempts += 1
        if self.scan_started is None:
            self.scan_started = time.monotonic()
        roi = select_roi(index)
        det = detect_zone_material(frame, roi, target_color, min_r, max_r)
        self._last_det = det

        if det is None:
            # 本帧没找到目标色 → 重建测速基线(中心遗忘), 但保留 _motion_seen。
            # (2026-10-03 修的"严格连续"精神保留: 低速计数也必须连续)
            self._reset_speed_baseline()
            self._stable_count = 0
            self._last_pos = None
            self._pos_history.clear()
            return None

        cur_center = (det['x'], det['y'])

        # 【2026-10-29 位置门直报(strict=False, 物料2/3用)】物料2/3是随转盘
        # 转动送进白框的, 进框即停稳——连续 STABLE_FRAMES 帧位置不动就报,
        # 不等"从动到静"(转盘自主转停, 停留期足够机械臂抓完)。
        # 跳动容差 pos_threshold: 质心/Hough 兜底切换会有几px检测噪声,
        # 位移<阈值算静止, 够了才累计, 任何一帧大跳清零重来。
        if not self.strict:
            now = time.monotonic()
            self._pos_history.append((now, cur_center[0], cur_center[1]))
            while self._pos_history and now - self._pos_history[0][0] > 0.6:
                self._pos_history.popleft()
            self._last_pos = cur_center
            xs = [p[1] for p in self._pos_history]
            ys = [p[2] for p in self._pos_history]
            span = max(max(xs) - min(xs), max(ys) - min(ys))
            self._stable_count = len(self._pos_history) if span <= 10 else 0
            if now - self._pos_history[0][0] >= 0.5 and span <= 10:
                # 【2026-10-30 协议定稿】第9位=区号(1=正下爪下区,2=右上),
                # 主控靠它选抓取动作; 色号不再回传(主控发指令时已知目标色)
                self.result = f"{int(np.median(xs)):04}{int(np.median(ys)):04}{int(index)}"
                return self.result
            return None

        now = time.monotonic()
        if self._prev_center is None or self._prev_t is None:
            self._prev_center = cur_center
            self._prev_t = now
            return None

        dt = now - self._prev_t
        if not (DT_MIN_S <= dt <= DT_MAX_S):
            # 帧间隔异常(卡顿/断流): 位移/dt 会算出假速度 → 重建基线,
            # 同样保留 _motion_seen(已经确认过的转动事实不因丢帧作废)。
            self._prev_center = cur_center
            self._prev_t = now
            self._motion_frames = 0
            self._low_frames = 0
            self._motion_dist = 0.0
            return None

        dist = float(np.hypot(cur_center[0] - self._prev_center[0],
                              cur_center[1] - self._prev_center[1]))
        # 【2026-10-31】3px死区: 质心轻微浮动(曝光/掩膜噪声)在15fps下1.7px/帧
        # 就够25px/s踩线, Low计数永远凑不满3连。位移<3px当静止处理,
        # 真转动每帧5-10px起步不受影响。
        if dist < 3.0:
            dist = 0.0
        speed = dist / dt
        self._last_speed = speed
        self._prev_center = cur_center
        self._prev_t = now

        if not self._motion_seen:
            # 阶段①: 攒"确实在转"的证据——高速帧 + 累计位移双保险。
            if speed >= MOTION_SPEED_PX_S:
                self._motion_frames += 1
                # 【2026-10-29】只有快速帧才累位移: 检测跳变(质心修正/Hough↔
                # 轮廓兜底切换)一帧大跳后立刻回位, 累计位移凑不出 40px;
                # 真转动连续每帧都在走, 很快攒满。
                self._motion_dist += min(dist, 60.0)
                if self._motion_frames >= MOTION_FRAMES \
                        and self._motion_dist >= MOTION_DIST_PX:
                    self._motion_seen = True
            else:
                # 初始静止不能视为本次转动结束 → 清零继续等
                self._motion_frames = 0
                self._motion_dist = 0.0
            return None

        # 【2026-10-29】阶段①.5: 峰值速度门槛。见过"动"还不够, 必须见过
        # "真正的快"(≥PEAK_SPEED_PX_S)才允许进入等停——否则起步坡的慢速段
        # 会被当成停稳误报(实测黄杯起步时报出坐标, 物料随后被转走抓空)。
        # 正常一个周期速度曲线: 0 →(起步坡,慢)→ 60-100(转) → 0(停)。
        # 起步坡整段<40, 摸不到这个门槛; 转起来后自然超过, 门槛通过。
        self._peak_speed = max(self._peak_speed, speed)
        if self._peak_speed < PEAK_SPEED_PX_S:
            return None

        # 阶段②: 见过快转, 现在等它停
        if speed > NEAR_STOP_SPEED_PX_S:
            self._low_frames = 0      # 还在动/减速中, 低速证据清零
            return None

        self._low_frames += 1
        if self._low_frames >= STOP_FRAMES:
            # 【2026-10-30 协议定稿】第9位=区号(1=正下爪下区,2=右上), 同位置门
            self.result = f"{det['x']:04}{det['y']:04}{int(index)}"
            return self.result

        # 还没稳: 达上限由 vision_main 调度分支统一发兜底(同上, 不在这里置 _sent)
        return None

    @property
    def attempts(self):
        return self.scan_attempts

    @property
    def timed_out(self):
        return self.scan_started is not None and \
            time.monotonic() - self.scan_started >= MAX_SCAN_SECONDS


class DualZoneClaw:
    """
    双区抢答调度(2026-10-28): 每区一个 ClawTracker, 每帧两区都 update,
    谁先报发谁。对外接口与 ClawTracker 对齐(update/reset/attempts/_sent/
    _warned_no_task), vision_main 的 claw 分支只需换实例、少传 index。

    用整盘可见物料的位移确认本轮转动, 不要求目标色在抓取框内转满40px。
    之后目标色进入任一区并在0.5秒窗口内保持稳定, 才回坐标。
    物块只有一个, 正常不会双报;
    万一都报(边界压线/误判), ZONES 顺序区1在前 = 正下优先兜底。

    ZONES 1=正下方爪下区, 2=右上; 左上(3)暂不盯, 需要时往元组里加。
    """
    ZONES = (1, 2)               # 默认: 正下+右上(物料1, 机械臂遮挡)
    ZONES_WITH_LEFT = (1, 2, 3)  # 物料2/3: 臂已抬开, 左上区也加入抢答
    DISC_ROI = (90, 20, 440, 380)
    MOTION_DISPLACEMENT = 40

    def __init__(self, max_attempts=MAX_SCAN_ATTEMPTS, strict=True):
        self.max_attempts = max_attempts    # 超时兜底判据(vision_main 用)
        # strict=True 要求先见整盘转动; False 只验证目标区停稳(调试用)。
        self.strict = strict
        # 目标块在抓取框内只判停稳; 转盘是否转过由全盘可见物料独立判断。
        self.trackers = {z: ClawTracker(max_attempts=max_attempts, strict=False)
                         for z in self.ZONES}
        self._sent = False
        self._warned_no_task = False
        self.reset()

    def set_strict(self, strict):
        """切换是否要求整盘转动证据, 切换时清状态重跑。"""
        if strict != self.strict:
            self.strict = strict
            for t in self.trackers.values():
                t.strict = False
                t.reset()
            self._global_start = {}
            self._global_changed = {}
            self._global_motion_seen = False

    def set_zones(self, zones):
        """按物料序号切抢答区集(2026-12-16 三区抢答)。
        物料1(seq=0): 机械臂伸到正下区会遮挡视线, 只盯 (1,2);
        物料2/3(seq>0): 臂已抬开, 左上区(3)也加入抢答, 缩短等待。
        区集变化时全部重置(等价新指令, 清上一物料的运动/停稳证据)。"""
        zones = tuple(zones)
        if zones == self.ZONES:
            return
        self.ZONES = zones
        for z in zones:
            if z not in self.trackers:
                self.trackers[z] = ClawTracker(max_attempts=self.max_attempts,
                                               strict=False)
        self.reset()

    def reset(self):
        for t in self.trackers.values():
            t.reset()
        self._sent = False
        self._warned_no_task = False
        self.scan_started = None
        self._global_start = {}
        self._global_changed = {}
        self._global_motion_seen = False

    @property
    def attempts(self):
        # 取两区最大值, 超时全0兜底沿用旧语义: 任一区扫够帧数即算达上限
        return max(t.attempts for t in self.trackers.values())

    @property
    def timed_out(self):
        return self.scan_started is not None and \
            time.monotonic() - self.scan_started >= MAX_SCAN_SECONDS

    @property
    def result(self):
        for z in self.ZONES:
            if self.trackers[z].result is not None:
                return self.trackers[z].result
        return None

    def update(self, frame, target_color, batch_colors=None,
               min_r=material.DISK_MIN_R, max_r=material.DISK_MAX_R):
        """先用全盘物料位置确认转过, 再等目标色在任一抓取区停稳。"""
        if self.scan_started is None:
            self.scan_started = time.monotonic()
        if self.strict and not self._global_motion_seen:
            for color in set(batch_colors or (target_color,)):
                det = detect_by_color_contour(frame, self.DISC_ROI, color)
                if det is None:
                    continue
                cur = (det['x'], det['y'])
                if color not in self._global_start:
                    self._global_start[color] = cur
                    continue
                dist = float(np.hypot(cur[0] - self._global_start[color][0],
                                      cur[1] - self._global_start[color][1]))
                self._global_changed[color] = self._global_changed.get(color, 0) + 1 \
                    if dist >= self.MOTION_DISPLACEMENT else 0
                if self._global_changed[color] >= 2:
                    self._global_motion_seen = True
                    break
            if not self._global_motion_seen:
                return None
        for z in self.ZONES:
            out = self.trackers[z].update(frame, z, target_color,
                                          min_r, max_r)
            if out is not None:
                return out
        return None


def draw_claw(display, tracker, index, target_color, hud_y=400):
    """
    把爪子稳定的 ROI 框 + 阶段/目标色/稳定计数/结果画到 display。
    tracker 可以是 None(只画 ROI 框和提示)。
    hud_y: HUD 文字起始行y坐标。多区时每区传不同值(如400/436/472), 避免叠字。
    框/HUD 用红色(2026-12-16): 白框在白色转盘上看不清。
    """
    roi = select_roi(index)
    x, y, w, h = roi
    cv2.rectangle(display, (x, y), (x + w, y + h), (0, 0, 255), 2)
    cv2.putText(display, f'CLAW idx={index} want={target_color}',
                (x, y - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

    if tracker is None:
        return display

    # 【2026-10-29】把最近一帧检测到的物块画出来(圆圈+圆心+颜色名), 方便肉眼确认
    if tracker is not None and tracker._last_det is not None:
        det = tracker._last_det
        c = material.COLOR_BGR.get(det['color'], (255, 255, 255))
        cv2.circle(display, (det['x'], det['y']), det['r'], c, 2)
        cv2.circle(display, (det['x'], det['y']), 3, c, -1)
        cv2.putText(display, det['color'], (det['x'] - det['r'], det['y'] - det['r'] - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 1)

    mode = 'SPEED' if tracker.strict else 'POS'
    info = [
        f'claw[{mode}]: '
        + (f'seen={int(tracker._motion_seen)}  '
           f'Move={tracker._motion_frames}/{MOTION_FRAMES}  '
           f'Dist={tracker._motion_dist:.0f}/{MOTION_DIST_PX:.0f}px  '
           f'Low={tracker._low_frames}/{STOP_FRAMES}  '
           f'Speed={tracker._last_speed:.1f}px/s  '
           if tracker.strict else
           f'Stab={tracker._stable_count}/{tracker.stable_frames}  ') +
        f'attempts={tracker.attempts}',
        f'want={target_color}  '
        f'cur={tracker._last_det["color"] if tracker._last_det else None}  '
        f'src={tracker._last_det.get("source", "?") if tracker._last_det else "-"}  '
        f'pos=({tracker._last_det["x"]},{tracker._last_det["y"]})'
        if tracker._last_det else f'want={target_color}  cur=None',
    ]
    if tracker.result is not None:
        info.append(f'OK -> {tracker.result}')
    for i, t in enumerate(info):
        cv2.putText(display, t, (8, hud_y + i * 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    return display
