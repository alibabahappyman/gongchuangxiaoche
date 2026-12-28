from pathlib import Path
import json

LIMITS = {'low': (5, 79), 'high': (6, 80), 'votes': (12, 65)}
DEFAULT = {k: dict(low=a, high=b, votes=30) for k,a,b in (
    ('material',18,30), ('turn',26,38), ('stack',20,27),
    ('map',20,27), ('center',18,30), ('find',18,30))}
PATH = Path(__file__).resolve().parents[1]/'config/material_circles.json'
if PATH.parents[1].name == 'nano_web_vision':
    PATH = Path('/home/jetson/pm_vision/config/material_circles.json')


def validate(p):
    if not isinstance(p,dict) or p.keys()!=LIMITS.keys():
        raise ValueError('圆形参数不完整')
    for k,(lo,hi) in LIMITS.items():
        if type(p[k]) is not int or not lo<=p[k]<=hi:
            raise ValueError('圆形参数超出范围')
    if p['low']>=p['high']:
        raise ValueError('最小半径必须小于最大半径')
    return p.copy()


def read(path):
    if not path.exists():
        return {k:v.copy() for k,v in DEFAULT.items()}
    data = json.loads(path.read_text())
    if not isinstance(data,dict) or data.keys()!=DEFAULT.keys():
        raise ValueError('圆形配置任务不完整')
    return {k:validate(p) for k,p in data.items()}


try:
    active = read(PATH)
except (ValueError,OSError) as exc:
    print('[material] 圆形配置异常，使用默认值',exc)
    active = DEFAULT.copy()


def resolve(task, low, high):
    p = active[task]
    default = DEFAULT[task]
    if (low, high)==(default['low'],default['high']) or (low,high)==(None,None):
        return p['low'],p['high'],p['votes']
    return low,high,p['votes']
