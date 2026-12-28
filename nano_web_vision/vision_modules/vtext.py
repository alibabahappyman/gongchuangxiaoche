# -*- coding: utf-8 -*-
"""
工创赛·智能搬运 —— 视觉模块:中文文字绘制
=============================================================================
【为什么需要它 2026-10-29】cv2.putText 不支持非 ASCII 字符, 画面上的中文
(HUD提示/按键说明)全部显示成 ?????(问号)。借鉴创源启明 cyqm_vision_gongxun
的做法: 用 PIL(Pillow) 加载 TTF 字体绘制中文, 再转回 numpy 给 OpenCV。
参考: https://gitee.com/linsen06/cyqm_vision_gongxun

对外接口:
    draw_text(img, text, pos, color=(0,255,0), size=18) -> img
        在 img 上画一段文字(支持中英混排), 返回 img。PIL不可用时退回
        cv2.putText(中文会变?, 但程序不崩)。
    draw_lines(img, lines, pos=(8,22), line_h=24, ...) -> img
        多行文字一次画完(替代 vision_main 里 info 列表的 for putText)。
=============================================================================
"""
import cv2
import numpy as np

# ---- 延迟导入 PIL: 没装 Pillow 也能跑(退回cv2, 中文变?但不崩) ----
try:
    from PIL import Image, ImageDraw, ImageFont
    _PIL_OK = True
except ImportError:
    _PIL_OK = False

# ---- 候选字体: 按顺序找第一个存在的(Jetson/树莓派/PC 常见中文字体) ----
_FONT_CANDIDATES = [
    '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc',      # Jetson/Ubuntu 文泉驿正黑
    '/usr/share/fonts/truetype/wqy/wqy-microhei.ttc',    # 文泉驿微米黑
    '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',  # Noto CJK
    '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',   # 无中文时的兜底(只有拉丁)
    'C:/Windows/Fonts/msyh.ttc',                         # Windows 微软雅黑(调试用)
    'C:/Windows/Fonts/simhei.ttf',                       # Windows 黑体
]
_font_cache = {}   # size -> ImageFont, 同字号只加载一次(字体加载不便宜)


def _get_font(size):
    if not _PIL_OK:
        return None
    if size in _font_cache:
        return _font_cache[size]
    # 【2026-10-30 性能】强制 BASIC 排版引擎: 默认 Raqm(复杂文字排版, 阿拉伯
    # 文连写用)在 Nano 上病态慢——实测 getlength 39ms vs BASIC 1.5ms,
    # draw 85ms vs 9.3ms, 一帧 HUD 画 7 行拖掉 400+ms(FPS 15→2 的真凶,
    # 比旧版每行全图往返还狠)。纯中文/拉丁用 BASIC 毫无差别。
    font = None
    for path in _FONT_CANDIDATES:
        try:
            if hasattr(ImageFont, 'LAYOUT_BASIC'):
                font = ImageFont.truetype(path, size,
                                          layout_engine=ImageFont.LAYOUT_BASIC)
            else:
                font = ImageFont.truetype(path, size)
            break
        except Exception:
            continue
    _font_cache[size] = font        # 找不到也缓存 None, 别每帧重试
    return font


def draw_text(img, text, pos, color=(0, 255, 0), size=18):
    """在 BGR img 上【原地】画文字(支持中文), 返回 img。
    pos=(x, y) 是文字左上角(和 cv2.putText 的 org 语义不同, 那是基线)。"""
    font = _get_font(size)
    if font is None:
        # 没PIL/没字体: 退回 cv2, 中文变?但不崩
        cv2.putText(img, text, pos, cv2.FONT_HERSHEY_SIMPLEX,
                    max(0.4, size / 40.0), color, 1)
        return img
    # numpy(BGR) -> PIL(RGB) -> 画字 -> 转回, 原地写回
    # (PIL 路径会生成新数组, 必须 copyto 回 img, 否则调用方拿不到字)
    pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
    d = ImageDraw.Draw(pil)
    d.text(pos, text, font=font, fill=(color[2], color[1], color[0]))
    np.copyto(img, cv2.cvtColor(np.asarray(pil), cv2.COLOR_RGB2BGR))
    return img


def draw_lines(img, lines, pos=(8, 22), line_h=24, color=(0, 255, 0), size=18):
    """多行文字一次画完。lines: 字符串列表; pos: 首行左上角; line_h: 行距。"""
    x, y = pos
    for i, t in enumerate(lines):
        draw_text(img, t, (x, y + i * line_h), color=color, size=size)
    return img


# ---- 黑底板(cyqm 做法 2026-10-30): 每行先画黑条再写字, 白底/物料区上字也清楚 ----
# 底条每帧重画不叠加(画在显示副本上, 不碰原图)。
def draw_lines_bg(img, lines, pos=(8, 10), line_h=24, color=(0, 255, 255),
                  size=17, pad=3):
    """带黑色底板的多行文字。参数同 draw_lines; pad=底条内边距px。
    【性能 2026-10-30】全部行合并进【一次】PIL往返: 旧版每行做一次
    全图 numpy↔PIL 转换, 7行≈25ms/帧(电脑), Nano ARM 上吃掉上百毫秒
    把 FPS 拖到 2。现在底板+文字都画在一张 PIL 图上, 一帧只转 2 次全图,
    耗时与行数无关。PIL不可用时退回逐行 cv2.putText(无底板, 不崩)。"""
    if not lines:
        return img
    x, y = pos
    if _PIL_OK and _get_font(size) is not None:
        font = _get_font(size)
        pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
        d = ImageDraw.Draw(pil)
        for i, t in enumerate(lines):
            ty = y + i * line_h
            if not t:
                continue
            try:
                # 【2026-10-30】getlength 替代 getbbox: getbbox 在 Nano 上
                # 单次 42ms(Raqm 路径), getlength(BASIC) 1.5ms。左承重小,
                # 只用来量宽度定底条右缘。
                tw = int(font.getlength(t)) + 2
            except Exception:
                tw = len(t) * size
            # 半透明底板: 在 PIL 层画深色圆角条(45% 不透明度的黑),
            # 不再动 numpy ROI——一次往返里全搞定
            x2 = min(img.shape[1], x + tw + pad * 2)
            d.rectangle([x, ty, x2, ty + size + pad * 2],
                        fill=(20, 20, 20))
            d.text((x + pad, ty + pad - 1), t, font=font,
                   fill=(color[2], color[1], color[0]))
        np.copyto(img, cv2.cvtColor(np.asarray(pil), cv2.COLOR_RGB2BGR))
        return img
    # 无 PIL: 退回 cv2(中文变?但不崩), 无底板
    for i, t in enumerate(lines):
        cv2.putText(img, t, (x, y + i * line_h + size),
                    cv2.FONT_HERSHEY_SIMPLEX, max(0.4, size / 40.0), color, 1)
    return img
