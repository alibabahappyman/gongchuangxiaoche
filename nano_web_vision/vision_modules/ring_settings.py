"""Shared between the field tracker and the calibration bench."""
import json
from pathlib import Path

DEFAULT = dict(conf=0.5, nms=0.45, stable=5, tolerance=25)
LIMITS = dict(conf=(0.05, 0.99), nms=(0.05, 0.95), stable=(1, 30), tolerance=(0, 100))


def validate(data):
    if not isinstance(data, dict) or data.keys() != DEFAULT.keys():
        raise ValueError('数字环参数不完整')
    for key, (lo, hi) in LIMITS.items():
        v = data[key]
        if (type(v) not in (int, float) or not lo <= v <= hi or
                (key in ('stable', 'tolerance') and type(v) != int)):
            raise ValueError('数字环参数超出范围 ' + key)
    return data.copy()


def read(path):
    try:
        return validate(json.loads(path.read_text(encoding='utf-8')))
    except FileNotFoundError:
        return DEFAULT.copy()


def field_settings():
    path = Path(__file__).resolve().parents[1] / 'config' / 'ring7.json'
    try:
        return read(path)
    except (ValueError, OSError) as exc:
        print('[ring7] 配置异常，使用默认值', exc)
        return DEFAULT.copy()
