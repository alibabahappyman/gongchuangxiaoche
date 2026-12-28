# -*- coding: utf-8 -*-
"""
工创赛·智能搬运 —— 视觉模块:二维码识别
=============================================================================
从 learn_qrcode.py 抽取【识别核心】,供调度器调用。
原 learn_qrcode.py 保持能单独跑,这里只留"给一帧→返回结果"。

【对应金牌函数】run_erweima
【对应串口指令】"1"(二维码检测)
【相机】C100 朝前

对外接口:
    decode_qrcode(frame) -> str 或 None     本帧读到的二维码内容
    QRTracker            连续N帧一致才确认
=============================================================================
"""
import cv2
import numpy as np
from pyzbar.pyzbar import decode, ZBarSymbol


def decode_qrcode(frame):
    """
    【对外主接口】给一帧图,返回本帧读到的二维码内容(str)或 None。
    金牌做法:在灰度图上 decode,pyzbar 灰度图识别率更高。
    ZBarSymbol.QRCODE 指定只认二维码,不认条形码。
    比赛只看一个码,所以只返回第一个。
    """
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    decoded = decode(gray, symbols=[ZBarSymbol.QRCODE])
    for obj in decoded:
        return obj.data.decode('utf-8').strip()
    return None


def draw_qrcode(frame, data=None):
    """把二维码识别框画到 frame 上。data 非 None 时画框。返回 frame。"""
    if data is None:
        return frame
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    decoded = decode(gray, symbols=[ZBarSymbol.QRCODE])
    for obj in decoded:
        pts = [tuple(p) for p in obj.polygon]
        cv2.polylines(frame, [np.array(pts, np.int32)], True, (0, 255, 0), 3)
        cv2.putText(frame, data, (pts[0][0], pts[0][1] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        break
    return frame


class QRTracker:
    """
    连续多帧读到相同内容才算确认(模仿金牌 run_erweima 的 consistent_count)。
    防止单帧误识别/抖动。
    """
    def __init__(self, confirm_frames=3):
        self.confirm_frames = confirm_frames
        self.last_data = None
        self.consistent_count = 0
        self.confirmed = None

    def update(self, data):
        """
        传入本帧读到的内容(可能None)。
        返回 (是否本帧新确认, 确认的内容)。
        """
        # pyzbar 偶尔丢一帧(返回 None)是正常的, 不能因此重置 last_data/计数,
        # 否则下一帧读到同一条码又从 1 开始, 连续 N 帧几乎永远凑不齐。
        # 正确做法: None 帧【保持】上一帧的状态, 只在"读到不同内容"时才重置。
        if data is None:
            pass
        elif data == self.last_data:
            self.consistent_count += 1
        else:
            self.consistent_count = 1
            self.last_data = data
        if data is not None and self.consistent_count >= self.confirm_frames:
            if self.confirmed != data:
                self.confirmed = data
                return True, data
            self.confirmed = data
        return False, self.confirmed

    def reset(self):
        self.last_data = None
        self.consistent_count = 0
        self.confirmed = None
