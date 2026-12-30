"""꺼낸 블록을 적재대 판의 빈 곳에 두기 (12-28 사용자). 적재대에서 꺼낼 때(paving_task/take_three.py)와 부분 보수(repair_node.py)가 같이 씀.

자리는 정해 두지 않고 적재대 사진 한 장에서 찾는다 (paving_stock.free_spot). 손까지 들어갈 자리가 없으면 None 이고, 부른 쪽이 도로를 쓴다.
"""
import copy
import math
import time

import numpy as np

from paving_stock import triple as TR
from paving_stock.free_spot import find_free
from paving_stock.stock_depth import median_depth, points_in_base

from .repair_lift import tool_rz

K_TOP = 2.77                # 다문 손끝이 윗면에 닿을 때 TCP Z - 윗면 높이 (paving_task block_place_stock.K_TOP, 12-23 실제 접촉)
OVER_STACK = 55.0           # 옆으로 옮길 때 손끝이 더미 윗면보다 이만큼 위 (쥔 블록은 손끝 아래로 약 11)
FOUND_MM = 25.0             # 놓은 자리에서 이 안에 보이면 그 블록


def k4(K):
    return K[0, 0], K[1, 1], K[0, 2], K[1, 2]


def middle(depths):
    return median_depth([np.asarray(q, np.float32) for q in depths])


def color_shot(node, timeout_s=10.0, topic='/camera/color/image_raw'):
    """지금 자리의 색 사진 (BGR). 부른 뒤에 온 두 번째 장을 쓴다. 안 오면 None."""
    import rclpy
    from sensor_msgs.msg import Image
    got, end = [], time.monotonic() + timeout_s
    sub = node.create_subscription(Image, topic, got.append, 2)
    while len(got) < 2 and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(sub)
    if not got:
        return None
    m = got[-1]
    a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
    return (a if m.encoding == 'bgr8' else a[..., ::-1]).copy()


def plate_cfg(cfg, top_z=None):
    """판에 놓을 때의 설정. top_z: 더미 윗면. 그 위로 지나갈 수 있게 옮기는 높이를 올린다."""
    c = copy.deepcopy(cfg)
    if top_z is not None:
        c['move']['travel_z'] = max(cfg['move']['travel_z'], round(top_z + OVER_STACK, 1))
    c['place'].update(below_mm=8.0, touch_tol_mm=8.0, stay=True)      # 윗면과 바닥이 다른 사진이라 넉넉히. 블록 한 장(15)보다는 작게
    return c


def stack_top(bgr, depths, K, T):
    """판 위에서 가장 높은 블록의 윗면. 블록이 없으면 None."""
    tops = [g['top_z'] for g in TR.find_groups(bgr, middle(depths), k4(K), T) if g['ok']]
    return max(tops) if tops else None


def plan_plate(bgr, depths, K, T, plan, near, cfg, placed=()):
    """놓을 자리 (run_lift 의 spot) 또는 None. plan: 집을 계획. near: 가까우면 좋은 곳 (x, y, 각도). bgr, depths, K, T: 적재대 사진.
    placed: 앞서 판에 놓은 (plan, spot) 들. 그 블록을 다시 집을 손가락 자리를 비워 둔다 (12-29: 3.5 mm 옆에 놓아 못 집음)."""
    c, f, p = cfg['place'], cfg['finger'], cfg['pose']
    end, side = cfg['grip']['open_mm'] / 2 + f['thick_mm'] + c['margin_mm'], f['half_u_mm'] + c['margin_mm']
    keep = [(*q['xy'], q['angle'], (-side, side, -end, end)) for _, q in placed if 'angle' in q]
    s = find_free(bgr, middle(depths), k4(K), T, c['size_mm'][plan['kind']], near, cfg['grip']['open_mm'],
                  (f['half_u_mm'], f['thick_mm']), c['body_half_mm'], c['tall_mm'], c['margin_mm'], keep=keep)
    if s is None or not s['on_plate']:                      # 판이 차면 늘 도로 (12-30 사용자 "항상 도로에다가 놓으라고 했는데"). 판 옆 책상은 쓰지 않음
        return None
    down = s['z'] - (plan['touch_expect_z'] - K_TOP)        # 손끝을 댈 블록의 윗면에서 바닥까지
    return {'xy': [round(s['x'], 1), round(s['y'], 1)], 'place': '판', 'road_mm': round(s['z'], 1), 'angle': round(s['angle'], 1),
            'road_from_top_mm': round(down, 2), 'tcp_from_grip_mm': round(down + c['block_mm'] - min(plan['dev_mm'].values()), 2),
            'orient': [*p['orient_xy'], round(tool_rz(p['orient_xy'][0], s['angle'], p['rz_near']), 2)]}


def find_put(bgr, depths, K, T, spot):
    """판에 내려놓은 묶음 (triple.find_groups 의 하나, count = 장수) 또는 None. 더미와 달리 한 층짜리만 본다."""
    x, y = spot['xy']
    near = [(math.hypot(g['x'] - x, g['y'] - y), i, g) for i, g in enumerate(TR.find_groups(bgr, middle(depths), k4(K), T)) if g['ok'] and g['layers'] == 1]
    return min(near)[2] if near and min(near)[0] < FOUND_MM else None


def still_there(depths, K, T, plan, spot, cfg):
    """놓은 자리에 묶음이 그대로 있으면 True. 자리를 이미 아니까 그 네모가 블록 높이로 차 있는지만 본다 (옆 블록과 붙어 보여도 됨. 12-29).
    네 변 안쪽 띠도 차 있어야 해서 약 5 mm 넘게 옮겨졌으면 False."""
    su, sw = cfg['place']['size_mm'][plan['kind']]
    d = middle(depths)
    P, t = points_in_base(d, k4(K), T), math.radians(spot['angle'])
    dx, dy = P[..., 0] - spot['xy'][0], P[..., 1] - spot['xy'][1]
    u, w = dx * math.cos(t) + dy * math.sin(t), -dx * math.sin(t) + dy * math.cos(t)
    ok, top = d > 0, abs(P[..., 2] - spot['road_mm'] - cfg['place']['block_mm']) < 6.0
    a, b = su / 2 - 2.0, sw / 2 - 2.0
    whole = (abs(u) < a) & (abs(w) < b)
    for m in (whole, whole & (u > a - 4), whole & (u < 4 - a), whole & (w > b - 4), whole & (w < 4 - b)):
        if (m & ok).sum() < 0.5 * max(m.sum(), 1) or (m & ok).sum() < 20 or top[m & ok].mean() < 0.75:
            return False
    return True
