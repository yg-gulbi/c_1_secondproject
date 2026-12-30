"""판에 놓은 블록: 붙어 보여도 놓은 자리에서 찾고, 다시 집을 손가락 자리를 비워 둠 (12-29 18:13 실제: 3.5 mm 옆에 놓아 한 덩어리로 보고 0장)."""
import math
import os

import numpy as np
import yaml

from paving_inspect.plate_spot import plan_plate, plate_cfg, still_there
from paving_inspect.repair_lift import quick

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
with open(os.path.join(HERE, 'config', 'repair_lift.yaml'), encoding='utf-8') as f:
    C = plate_cfg(quick(yaml.safe_load(f)))
K = np.array([[900.0, 0, 640], [0, 900.0, 360], [0, 0, 1]])
T = np.eye(4)
T[:3, :3], T[:3, 3] = np.diag([1.0, -1.0, -1.0]), (260.0, 100.0, 480.0)
V = {'kind': 'V', 'cells': [1], 'touch_expect_z': 38.0, 'dev_mm': {1: 0.0}}
H = dict(V, kind='H', cells=[4, 3, 2])


def photo(*boxes):
    """판(11) 위에 (x, y, 폭 x, 폭 y) 블록이 놓인 사진."""
    v, u = np.mgrid[:720, :1280]
    z = np.full(u.shape, 11.0)
    for x, y, a, b in boxes:
        d = 480.0 - 26.0
        m = (abs((u - 640) / 900 * d + 260 - x) < a / 2) & (abs(-(v - 360) / 900 * d + 100 - y) < b / 2)
        z[m] = 26.0
    return np.full((720, 1280, 3), 30, np.uint8), [480.0 - z] * 3, K, T


ONE, THREE = (259.0, 59.0, 24.5, 75.0), (227.0, 137.0, 75.0, 74.0)


def spot(b):
    return {'xy': list(b[:2]), 'angle': 0.0, 'road_mm': 11.0, 'place': '판'}


def test_touching_groups_are_both_found_where_they_were_put():
    p = photo(ONE, THREE)[1:]
    assert still_there(*p, V, spot(ONE), C) and still_there(*p, H, spot(THREE), C)


def test_missing_or_moved_block_is_noticed():
    assert not still_there(*photo(THREE)[1:], V, spot(ONE), C)
    moved = photo((259.0, 69.0, 24.5, 75.0))[1:]
    assert not still_there(*moved, V, spot(ONE), C)
    assert not still_there(*photo((227.0, 124.0, 75.0, 49.0))[1:], H, spot(THREE), C)      # 세 장 중 한 장이 없음


def test_full_plate_never_means_the_desk(monkeypatch):
    """12-30 사용자 "항상 도로에다가 놓으라고 했는데": 판에 자리가 없으면 None → 도로. 책상은 쓰지 않음."""
    from paving_inspect import plate_spot as PS
    near, got = (227.0, 137.0, 0.0), {'x': 203.0, 'y': 267.0, 'angle': 110.0, 'z': 10.8, 'on_plate': False}
    monkeypatch.setattr(PS, 'find_free', lambda *a, **k: got)
    assert plan_plate(*photo(ONE), H, near, C) is None
    got['on_plate'] = True
    assert plan_plate(*photo(ONE), H, near, C)['place'] == '판'


def test_next_group_leaves_room_for_the_fingers():
    near = (227.0, 137.0, 0.0)
    a = plan_plate(*photo(ONE), H, near, C)
    b = plan_plate(*photo(ONE), H, near, C, [(V, spot(ONE))])

    def lane_hit(s):
        """1번을 집을 손가락 자리 (Y 로 양 끝 바깥, X ±10.2) 와 겹치는지. 두 각도 모두 네모의 점으로 확인."""
        q = math.radians(s['angle'])
        g = np.mgrid[-37.5:37.6:1, -37:37.1:1].reshape(2, -1)
        x, y = s['xy'][0] + g[0] * math.cos(q) - g[1] * math.sin(q), s['xy'][1] + g[0] * math.sin(q) + g[1] * math.cos(q)
        return bool(((abs(x - 259) < 10.2) & (abs(y - 59) < 60)).any())
    assert lane_hit(a) and not lane_hit(b)
