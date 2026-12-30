"""Fixed browser commands for one click-navigation session."""
import math
import time

from retry_mailbox import read_json

REQUEST = 'web-request.json'
MANUAL_REQUEST = 'web-manual.json'
MANUAL_LEASE_NS = 250_000_000
TURN_TRIAL_RAD_S = .72
TURN_TRIAL_LIMIT_NS = 1_800_000_000
MANUAL_VELOCITIES = {'forward': (.06, 0.), 'back': (-.06, 0.), 'left': (0., .65), 'right': (0., -.65)}
MAX_AGE = 750_000_000


def manual_stop_path(directory, press):
    return directory/f'web-manual-stop-{press}.json'


# 每种网页命令只接受约定字段；地图坐标须为有限数，按键标识须为 32 位十六进制字符串。
def validate(data):
    if not isinstance(data, dict) or type(data.get('serial')) is not int or data['serial'] < 0:
        return False
    action = data.get('action')
    if action in ('manual', 'manual_stop'):
        keys = {'serial', 'action', 'press'}
        press = data.get('press')
        if not isinstance(press, str) or len(press) != 32 or any(c not in '0123456789abcdef' for c in press):
            return False
        if action == 'manual_stop':
            return set(data) == keys
        return set(data) == keys | {'direction'} and data['direction'] in tuple(MANUAL_VELOCITIES)
    if action == 'cancel':
        return set(data) == {'serial', 'action'}
    if action == 'retry':
        token = data.get('offer')
        return set(data) == {'serial','action','offer'} and isinstance(token, str) and len(token) == 32
    if action not in ('point', 'pose'):
        return False
    coords = ('x', 'y', 'yaw') if action == 'pose' else ('x', 'y')
    return (set(data) == {'serial', 'action', *coords} and all(
        type(data[k]) in (int, float) and -10000 <= data[k] <= 10000 and math.isfinite(data[k]) for k in coords))


# 时间戳必须落在当前时间之前的有效窗口内；未来时间也判为无效。
def fresh(stamp, now=None, limit=MAX_AGE):
    return type(stamp) is int and 0 <= (time.time_ns() if now is None else now)-stamp <= limit


def read_manual_lease(directory, serial, previous):
    """Read first, then age the sample. A failed read cannot extend a lease."""
    data = read_json(directory/MANUAL_REQUEST)
    now = time.time_ns()
    if data is None:
        return previous, now, 'read_miss'
    stamp = data.pop('sent_ns', None)
    if data.get('action') != 'manual' or data.get('serial') != serial or not validate(data):
        return previous, now, 'invalid'
    if not fresh(stamp, now, limit=MANUAL_LEASE_NS):
        return previous, now, 'stale_or_future'
    # 迟到的续租不能覆盖已收到的较新租约。
    if previous is not None and stamp < previous[0]:
        return previous, now, 'out_of_order'
    return (stamp, data), now, 'received'


# 一次性请求先读再尝试移除；未能移除时不执行，避免同一请求重复处理。
def take_request(directory):
    path = directory/REQUEST
    if (directory/'finish').exists() or not path.exists():
        return None
    data = read_json(path)
    try:
        path.unlink()
    except OSError:
        return None
    if data and fresh(data.pop('sent_ns', None)) and validate(data):
        return data
    return None
