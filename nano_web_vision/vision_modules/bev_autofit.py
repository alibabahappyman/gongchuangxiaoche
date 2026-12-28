# -*- coding: utf-8 -*-
""" bev_autofit -- 场地格线自动纠偏
=============================================================================
机器人停在启停区难免有平移/角度偏差, 相机位姿每次不一样, 固定 H 矩阵会带
系统性误差(格子判错)。本模块每帧用格线交点自动修正 H:

    1. 当前 H 把 16 个内部格线交点(mm 已知)投影到画面
    2. 自适应阈值 + 形态学在投影点附近找实际亮线(场地贴的格线)
    3. 每个预测点的小邻域内求交点质心 -> 得到实测像素位置
    4. 匹配对 >= MIN_PTS 时用实测点重新解 mm->px 单应, 替换原 H

失败/匹配不足时保持原 H(纠偏是锦上添花, 不引入新风险)。

对外接口:
    refine_H(frame_bgr, H_px2mm, calib_size) -> (H_new or None, dbg_img or None)
=============================================================================
"""
import cv2
import numpy as np

EDGES = [0, 550, 1000, 1400, 1850, 2400]
SEARCH_R = 28        # 预测点邻域搜索半径(占短边比例的基准, 按720p)
MIN_PTS = 6          # 至少匹配几个交点才重解 H
LINE_MIN_LEN = 10    # 邻域内线段最小长度


def _grid_pts_mm():
    """16 个内部交点的 mm 坐标(4x4, 去掉外边框)。"""
    pts = []
    for xi in range(1, 5):
        for yi in range(1, 5):
            pts.append((EDGES[xi], EDGES[yi]))
    return pts   # 顺序固定


def refine_H(frame, H_px2mm, calib_size, debug=False):
    """frame: 运行帧(BGR); H_px2mm: 当前标定(标定分辨率下)。
    返回 (H_new_px2mm 或 None, debug图 或 None)。H_new 与输入同尺度。"""
    fh, fw = frame.shape[:2]
    calW, calH = calib_size
    # 统一到标定分辨率上做检测, 结果直接可用
    if (fw, fh) != (calW, calH):
        frame = cv2.resize(frame, (calW, calH))
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    scale = calW / 1280.0          # 搜索半径按 1280 宽标定
    search_r = int(SEARCH_R * scale)

    # 预测 16 交点像素位置
    pts_mm = _grid_pts_mm()
    src = np.float32([[[x, y]] for x, y in pts_mm])
    pred = cv2.perspectiveTransform(src, H_px2mm).reshape(-1, 2)

    # 亮线掩膜: 格线是浅色贴条, 比地面亮
    th = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_MEAN_C,
                               cv2.THRESH_BINARY, 31, -12)
    th = cv2.morphologyEx(th, cv2.MORPH_OPEN,
                          cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))

    dbg = frame.copy() if debug else None
    measured, expected = [], []
    for (mmx, mmy), (px, py) in zip(pts_mm, pred):
        x0, y0 = int(px), int(py)
        r = search_r
        if x0 - r < 0 or y0 - r < 0 or x0 + r >= calW or y0 + r >= calH:
            continue
        patch = th[y0 - r:y0 + r, x0 - r:x0 + r]
        # 邻域内 Hough 找线段, 取两族方向线求交点
        lines = cv2.HoughLinesP(patch, 1, np.pi / 90, 20,
                                minLineLength=LINE_MIN_LEN, maxLineGap=4)
        if lines is None or len(lines) < 2:
            continue
        segs = lines.reshape(-1, 4).astype(np.float32)
        dx = segs[:, 2] - segs[:, 0]
        dy = segs[:, 3] - segs[:, 1]
        ang = np.abs(np.arctan2(dy, dx))
        fam_h = (ang < np.pi / 6).sum()
        fam_v = ((ang > np.pi / 3) & (ang < 2 * np.pi / 3)).sum()
        if fam_h < 1 or fam_v < 1:   # 两个方向的线都得有, 才像交点
            continue
        ys, xs = np.nonzero(patch)
        if len(xs) < 12:
            continue
        # 亮线像素质心 ≈ 交点(两族线交叉处像素最密)
        mx, my = xs.mean(), ys.mean()
        if np.hypot(mx - r, my - r) > r * 0.6:   # 质心偏离中心太远, 不采信
            continue
        measured.append((mx + x0 - r, my + y0 - r))
        expected.append((mmx, mmy))
        if dbg is not None:
            cv2.circle(dbg, (x0, y0), 3, (255, 0, 0), -1)      # 蓝=预测
            cv2.circle(dbg, (int(mx + x0 - r), int(my + y0 - r)),
                       3, (0, 0, 255), -1)                     # 红=实测

    if len(measured) < MIN_PTS:
        return None, dbg

    # 实测像素 -> mm 重解单应: H_fit: px->mm
    src_px = np.float32(measured).reshape(-1, 1, 2)
    dst_mm = np.float32(expected).reshape(-1, 1, 2)
    H_fit, _ = cv2.findHomography(src_px, dst_mm, cv2.RANSAC, 4.0)
    if H_fit is None:
        return None, dbg
    return H_fit.astype(np.float32), dbg
