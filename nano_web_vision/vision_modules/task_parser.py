# -*- coding: utf-8 -*-
"""
工创赛·智能搬运 —— 视觉模块:任务码解析
=============================================================================
把二维码读到的任务码字符串,解析成结构化的搬运任务。
纯字符串处理,不依赖相机。

【规则来源】比赛规则提取.txt 第169-177行:
    任务码由四组三位数组成,以"+"连接:
        第一组 = 第一批三个物料的颜色和搬运顺序
        第二组 = 第一批物料在粗加工区和暂存区的放置位置
        第三组 = 第二批三个物料的颜色和搬运顺序
        第四组 = 第二批物料在粗加工区的放置位置
    颜色编号:红1 黄2 蓝3 绿4 黑5 浅蓝6
    例:156+123+516+231
        第一批:红、黑、浅蓝 → 放1、2、3号环
        第二批:黑、红、浅蓝 → 放2、3、1号环(在第一批上码垛)

对外接口:
    parse_task_code(code) -> dict 或 None
    color_name(code)      '1'->'red' ...
=============================================================================
"""
from .material import CODE_TO_COLOR, COLOR_CODE

# 颜色中文名(给提示信息用)
COLOR_CN = {'red': '红', 'yellow': '黄', 'blue': '蓝',
            'green': '绿', 'black': '黑', 'light_blue': '浅蓝'}


def color_name(code):
    """'1'->'red'。无效返回 None。"""
    return CODE_TO_COLOR.get(str(code))


def parse_task_code(code):
    """
    【对外主接口】解析任务码。
    参数:
        code  字符串,如 "156+123+516+231"(也可能带空格/换行)
    返回:
        成功: {
            'raw'        原始字符串
            'batch1'     第一批 {'colors':['red','black','light_blue'], 'rings':[1,2,3]}
            'batch2'     第二批 {'colors':['black','red','light_blue'], 'rings':[2,3,1]}
            'steps'      完整步骤序列(便于直接跑):
                          [{'batch':1,'seq':1,'color':'red','ring':1}, ...]
        }
        失败(格式不对): None
    """
    if not code:
        return None
    code = code.strip().replace(' ', '')
    parts = code.split('+')
    if len(parts) != 4:
        return None
    for p in parts:
        if len(p) != 3 or not p.isdigit():
            return None
    # 每组3位:每位一个数字
    b1_colors = [color_name(parts[0][i]) for i in range(3)]
    b1_rings = [int(parts[1][i]) for i in range(3)]
    b2_colors = [color_name(parts[2][i]) for i in range(3)]
    b2_rings = [int(parts[3][i]) for i in range(3)]
    # 颜色编号必须在1-6
    if None in b1_colors or None in b2_colors:
        return None
    # 环号必须在1-6
    for r in b1_rings + b2_rings:
        if r < 1 or r > 6:
            return None
    # 完整步骤序列
    steps = []
    for i in range(3):
        steps.append({'batch': 1, 'seq': i + 1,
                      'color': b1_colors[i], 'ring': b1_rings[i]})
    for i in range(3):
        steps.append({'batch': 2, 'seq': i + 1,
                      'color': b2_colors[i], 'ring': b2_rings[i]})
    return {
        'raw': code,
        'batch1': {'colors': b1_colors, 'rings': b1_rings},
        'batch2': {'colors': b2_colors, 'rings': b2_rings},
        'steps': steps,
    }


def format_task(task):
    """把解析结果格式化成人看的字符串(打印/显示用)。"""
    if not task:
        return '任务码格式错误'
    lines = [f'任务码: {task["raw"]}']
    for i, bkey in enumerate(['batch1', 'batch2'], 1):
        b = task[bkey]
        cs = '/'.join(COLOR_CN[c] for c in b['colors'])
        rs = '/'.join(str(r) for r in b['rings'])
        action = '搬运' if i == 1 else '码垛'
        lines.append(f'  第{i}批({action}): 颜色顺序 {cs} → 放{rs}号环')
    return '\n'.join(lines)


def batch_group_code(task, batch):
    """
    【串口'1'分条应答用】今年任务码 15 字符装不进 9 字节回包, 定稿(2026-09-09):
    STM32 发两次 '1', 第一次回 A+B 组、第二次回 C+D 组, 各 6 字符。
        batch=1 -> '156123' = 第一批颜色(A) + 第一批放置环号(B)
        batch=2 -> '516231' = 第二批颜色(C) + 第二批放置环号(D)
    注意: '1' 回包补 '0' 到 9 字节后第 9 位是 '0', STM32 对 '1' 指令【不做】
    第 9 位标志判断(成功与否看首位是否 '0'), 标志位规则只约束坐标类指令。
    """
    b = task['batch1'] if batch == 1 else task['batch2']
    return ''.join(COLOR_CODE[c] for c in b['colors']) + ''.join(str(r) for r in b['rings'])


# =============================================================================
# 色环数字位 ↔ 任务码 联动(2026-08-30)
# =============================================================================
# 【场景】粗加工区/暂存区都有色环板(黑环+同心圆+中间印 1/2/3 数字)。
#   物料放数字正上方盖住数字, 所以认数字必须在【空板】上做。比赛流程要认 3 次
#   空板(每次到色环板前小车停靠位置不同, 像素坐标会变, 不能复用上次坐标):
#     ① batch1 放粗加工区(1/2/3 号位)        ← 任务7, 空板认数字
#     ② batch1 搬到暂存区(1/2/3 号位)        ← 空板认数字
#     ③ batch2 放粗加工区(2/3/1 号位)        ← 任务8, 空板认数字
#   第 ④ 步 batch2 在暂存区码垛(摞在 batch1 同色物料上), 数字被盖, 走
#   stacking/material 找同色, 不认数字, 跟本模块无关。
# 【为什么 7/8 对应 batch1/batch2】7/8 本是色环两次定标, 正好一个对应 batch1
#   放置、一个对应 batch2 放置。每次现场认一次数字位 → 只生成【当前批次】的
#   放置计划 → 用完即丢(reset 清空), 不复用坐标(每次停靠位置不同)。
# 【视觉职责边界】视觉只负责"认数字位 + 按当前批次 ring 号查坐标生成放置计划
#   显示/打印"。实际抓放顺序、何时到哪个区是 STM32 的事, 视觉不越界。
def build_place_plan(task, digit_positions, batch):
    """
    【对外接口】把【空板认出的数字位坐标】和【任务码】联动, 生成【当前批次】
    的放置计划: 每个物料该放到哪个像素坐标。

    参数:
        task             parse_task_code 的返回(要有 batch1/batch2 的 rings)
        digit_positions  ring.RingTracker 在 digit 模式认全后的
                         [(digit, x, y, r), ...] 按 digit 升序(digit∈{1,2,3})
        batch            1 或 2(7->batch1, 8->batch2)

    返回:
        成功: [{'batch','seq','color','ring','x','y'}, ...] 按任务码顺序(seq 1-3)
              x/y 是该 ring 号位的像素坐标(给机械臂"往这放")
        失败(None): task/digit_positions 无效, 或数字位不全(认数字时没认齐 3 位)
    """
    if task is None or digit_positions is None:
        return None
    if batch not in (1, 2):
        return None
    # 建 {ring_no: (x, y)} 坐标表。digit_positions 每项 (digit, x, y, r)
    coord = {}
    for item in digit_positions:
        digit, x, y = item[0], item[1], item[2]
        coord[digit] = (x, y)
    # 必须齐 1/2/3 三位(空板认数字时要认全, 缺位就没法查坐标)
    if not all(d in coord for d in (1, 2, 3)):
        return None

    bkey = 'batch1' if batch == 1 else 'batch2'
    b = task[bkey]
    plan = []
    for i in range(3):
        color = b['colors'][i]
        ring = b['rings'][i]
        # ring 号必须是 1/2/3(粗加工/暂存区只有 3 个放置位)。任务码第 2/4 组
        # 每位就是放置位号, 若出现 4/5/6 是 6 环评分档位误入(规则上不应出现),
        # 查不到坐标 → 该步 x/y=None, 让调用方知道这步有问题。
        x, y = coord.get(ring, (None, None))
        plan.append({
            'batch': batch,
            'seq': i + 1,
            'color': color,
            'ring': ring,
            'x': x,
            'y': y,
        })
    return plan


def format_place_plan(plan):
    """
    把 build_place_plan 的结果格式化成人读字符串(控制台 print / 画面 OSD 用)。
    plan 为 None 时返回提示串。颜色用 COLOR_CN 中文名, 坐标 4 位补零。
    """
    if not plan:
        return '[放置计划] 无(任务码未读 或 数字位未认全)'
    batch = plan[0]['batch']
    lines = [f'[放置计划·第{batch}批] (认数字位→按ring号查坐标)']
    for p in plan:
        cn = COLOR_CN.get(p['color'], p['color'])
        if p['x'] is not None:
            coord = f'({p["x"]:04d},{p["y"]:04d})'
        else:
            coord = '(无坐标:ring号不在1/2/3)'
        lines.append(f'  {p["seq"]}. {cn} -> {p["ring"]}号位 {coord}')
    return '\n'.join(lines)


# =============================================================================
# batch2 暂存区码垛 · "找同色物料坐标"联动(2026-08-31)
# =============================================================================
# 【场景】比赛流程第⑥步: batch2 从粗加工区搬到暂存区, 要【摞在 batch1 同色物料
#   正上方】(规则: 第二批在暂存区只能摞在第一批物料上, 颜色要一致)。此时暂存区
#   板上 batch1 的 3 块还在(数字被盖住), 所以【不认数字位】, 改【找画面里 3 块
#   物料圆 + 判色】, 给 STM32 一张"每色一个坐标"的全表。
# 【与认数字位的区别】认数字位(步骤②③⑤)是空板找印刷 1/2/3; 码垛找同色(步骤⑥)
#   是板上有物料找物料圆。两套流程互不干扰(前者用 ring.digit 模式, 后者用
#   stacking.stack_map 模式)。
# 【★依赖 batch1 三色互异】任务码第 1 组是 3 个互异颜色编号(用户确认不会重复),
#   所以 batch1 的 3 块各一色, "找同色"=唯一那块, 没有同色多块择优问题。坐标表
#   里每色恰好一个坐标。
# 【视觉职责边界】视觉只报"画面 3 块物料各什么色、在哪", STM32 控制机械臂、知道
#   当前抓的色, 自己查这张表拿同色坐标摞上去。视觉【不被告知当前色、不挑摞哪块】。
#   "平稳放置"仍由机械臂力反馈判(见 stacking.py 能力边界), 视觉不参与。
def build_stack_map(material_detections):
    """
    【对外接口】把【画面里认出的物料圆】联动成【码垛坐标全表】。
    给 STM32: 它知道当前抓的色, 自己查这张表拿【同色物料】坐标摞上去。

    参数:
        material_detections  material.detect_materials 的返回
                             [{'color','x','y','r','area'}, ...]

    返回:
        成功: {color: (x, y)}  3 条, 每色一个坐标(batch1 三色互异, 每色唯一)
        失败(None): 没认到物料, 或不足 3 块, 或有重复色(违反 batch1 互异约束)
    """
    if not material_detections:
        return None
    # 同色只取【最后一个】(理论上 batch1 互异不该有同色; 若误检出现同色多块,
    # 取最后一个只是兜底, 不影响"3 色互异"校验——重复色会让 len<3 判 None)。
    stack_map = {}
    for d in material_detections:
        stack_map[d['color']] = (d['x'], d['y'])
    # 必须 3 块且 3 色互异(batch1 三色互异约束)。认不到 3 块/有重复色 -> None
    if len(stack_map) != 3:
        return None
    return stack_map


def format_stack_map(stack_map):
    """
    把 build_stack_map 的结果格式化成人读字符串(控制台 print / 画面 OSD 用)。
    stack_map 为 None 时返回提示串。颜色用 COLOR_CN 中文名, 坐标 4 位补零。
    """
    if not stack_map:
        return '[码垛坐标表] 无(画面未认到3块互异物料)'
    lines = ['[码垛坐标表] (找同色物料坐标, STM32按当前色查表)']
    for color, (x, y) in sorted(stack_map.items()):
        cn = COLOR_CN.get(color, color)
        lines.append(f'  {cn} -> ({x:04d},{y:04d})')
    return '\n'.join(lines)
