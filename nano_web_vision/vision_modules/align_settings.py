"""Disc alignment settings shared by the bench and competition."""
import json
from pathlib import Path

PATH = Path('/home/jetson/pm_vision/config/align.json')
DEFAULT = dict(low=140, high=220, votes=45, partial=40)
LIMITS = dict(low=(80,300), high=(80,300), votes=(20,100), partial=(20,100))


def validate(p):
    if not isinstance(p, dict) or p.keys() != DEFAULT.keys():
        raise ValueError('圆盘参数不完整')
    for key, (lo, hi) in LIMITS.items():
        if type(p[key]) is not int or not lo <= p[key] <= hi:
            raise ValueError('圆盘参数越界 ' + key)
    if p['low'] >= p['high']:
        raise ValueError('最小半径必须小于最大半径')
    if p['partial'] > p['votes']:
        raise ValueError('补检门槛不能高于首次检测门槛')
    return p.copy()


def read(path):
    return validate(json.loads(path.read_text())) if path.exists() else DEFAULT.copy()


try:
    active = read(PATH)
except (ValueError, OSError) as exc:
    print('[align] 使用默认圆盘参数', exc)
    active = DEFAULT.copy()
