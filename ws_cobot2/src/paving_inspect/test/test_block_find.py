"""판에 낱개로 놓인 블록을 사진에서 찾아 집을 자리로 (12-30). 그리고 가운데에서 비스듬히 보면 빈 자리가 좁아 보이는 것."""
import math

import cv2
import numpy as np
import pytest
from test_depth_step import CFG as DEPTH, INSP, cam, render
from test_plate_spot import C, H, K, T, V

from paving_inspect import repair_scrap as RS
from paving_inspect.block_find import find_singles, pick_places
from paving_inspect.depth_step import measure_steps
from paving_inspect.depth_step_node import scene


class Log:
    def info(self, m):
        pass


def photo(*blocks, tops=None, red=()):
    """검은 판(11) 위 블록 (x, y, 두께 방향 각도). tops: 윗면 높이들."""
    z, bgr = np.full((720, 1280), 11.0), np.full((720, 1280, 3), 30, np.uint8)
    for i, (x, y, deg) in enumerate(blocks):
        top, t = (tops or {}).get(i, 26.0), math.radians(deg)
        q = [(x + u * math.cos(t) - w * math.sin(t), y + u * math.sin(t) + w * math.cos(t)) for u, w in ((-12.2, -37.5), (12.2, -37.5), (12.2, 37.5), (-12.2, 37.5))]
        poly = np.array([((a - 260) * 900 / (480 - top) + 640, -(b - 100) * 900 / (480 - top) + 360) for a, b in q]).round().astype(np.int32)
        m = np.zeros(z.shape, np.uint8)
        cv2.fillPoly(m, [poly], 1)
        z[m > 0], bgr[m > 0] = top, (60, 60, 210) if i in red else (150, 180, 200)
    return bgr, [480.0 - z] * 3, K, T


def spot(x, y):
    return {'xy': [x, y], 'angle': 0.0, 'road_mm': 11.0, 'place': '판', 'orient': [131.15, 179.97, -138.85]}


def lifted(x, y):
    return {'place_xy': [x, y], 'place_z': 8.5, 'grip_z': 18.7}


def test_each_block_is_found_with_its_angle():
    got = sorted((g['x'], g['y'], g['angle']) for g in find_singles(*photo((225, 60, 0), (264, 59, 176), (295, 60, 0)), 11.0, C))
    assert len(got) == 3
    for g, want in zip(got, ((225, 60, 0), (264, 59, 176), (295, 60, 0))):
        assert abs(g[0] - want[0]) < 1 and abs(g[1] - want[1]) < 1 and abs((g[2] - want[2] + 90) % 180 - 90) < 1.5


def test_bad_blocks_are_not_used():
    assert find_singles(*photo((225, 60, 0), tops={0: 41.0}), 11.0, C) == []        # 두 층
    assert find_singles(*photo((225, 60, 0), red=(0,)), 11.0, C) == []              # 불량 표시
    got = find_singles(*photo((225, 60, 0), (225, 108, 90)), 11.0, C)               # 길이 끝에 다른 블록이 있어 손가락이 못 들어감
    assert all(abs(g['y'] - 60) > 5 for g in got)


def test_moved_block_is_taken_where_it_is_and_any_block_will_do():
    plans, spots, lifts = [V, dict(V, cells=[2])], [spot(259, 59), spot(225, 59)], [lifted(259, 59), lifted(225, 59)]
    a, b = pick_places(photo((264.5, 59, 176), (225, 150, 0)), plans, spots, lifts, C, Log())
    assert a[0]['xy'] == pytest.approx([264.5, 59], abs=1) and a[1]['place_xy'] == a[0]['xy'] and a[1]['place_z'] == 8.5
    assert a[0]['orient'][2] == pytest.approx(-134.85, abs=1.5)                      # 블록이 돌아간 만큼 손도 돌림
    assert b[0]['xy'] == pytest.approx([225, 150], abs=1)                            # 2번 블록은 옮겨졌지만 다른 데 있는 것을 씀
    a, b = pick_places(photo((259, 59, 0)), plans, spots, lifts, C, Log())
    assert a is not None and b is None                                               # 한 장뿐이면 하나는 못 정함


def test_three_together_and_road_blocks():
    three = photo(*[(227, 137 + 24.5 * i, 90) for i in (-1, 0, 1)])
    s = [dict(spot(227, 137)), {'xy': [500.0, 10.0]}]
    a, b = pick_places(three, [dict(H, kind='H'), V], s, [lifted(227, 137), lifted(500, 10)], C, Log())
    assert a is not None and b[0] is s[1]


def test_block_beside_the_plate_is_found_by_height():
    """12-30 15:33 실제: 판이 꽉 차 책상에 놓은 3번을 판에서만 찾다가 '판에서 못 찾음' 으로 멈춤. 밝은 책상이라 색으로는 안 나뉨."""
    bgr, d, *rest = photo((259, 59, 0), (225, 150, 20))
    bgr[:] = 170
    out = dict(spot(223, 147), place='판 옆', angle=17.0)
    a = pick_places((bgr, d, *rest), [V], [out], [lifted(223, 147)], C, Log())[0]
    assert a[0]['xy'] == pytest.approx([225, 150], abs=1.5) and abs(a[0]['angle'] - 20) < 3 and a[1]['place_xy'] == a[0]['xy']
    assert pick_places((bgr, d, *rest), [V], [dict(out, xy=[330, 200])], [lifted(330, 200)], C, Log()) == [None]      # 없으면 다른 블록으로 착각하지 않음


@pytest.mark.parametrize('cx, close', [(621.0, False), (504.0, True)])
def test_hole_looks_narrow_from_the_side_and_right_from_above(cx, close):
    """12-30 12:11 실제: 카메라가 117 mm 옆이라 약 74 mm 를 70 으로 잼. 바로 위에서는 제 크기."""
    cells, frame, block = scene(INSP, 'upper', [], '1', DEPTH['layout'])
    gone, t = [7, 8, 9], cam(cx, 154.0)
    at = {c.cell_id: frame.to_base(*c.center_uv) for c in cells}
    k = np.array(__import__('test_depth_step').K)
    d = render(t, gone=gone, cells=cells)
    v, u = np.mgrid[:d.shape[0], :d.shape[1]]
    ray = t[:3, :3] @ np.stack([(u.ravel() - k[0, 2]) / k[0, 0], (v.ravel() - k[1, 2]) / k[1, 1], np.ones(u.size)])
    from test_depth_step import TOP
    x0, x1 = min(at[c][0] for c in gone) - 12.25, max(at[c][0] for c in gone) + 12.25
    s = (TOP - 5 - t[2, 3]) / ray[2]                            # 경계석
    y, (y0, y1) = t[1, 3] + s * ray[1], DEPTH['layout']['beds']['upper'][2:]
    d = np.where((y < y0) | (y > y1), s, d.ravel())
    for wall in (x0, x1):                                       # 옆 블록의 옆면이 바닥을 가림
        q = (wall - t[0, 3]) / np.where(abs(ray[0]) < 1e-9, 1e-9, ray[0])
        h, yy = t[2, 3] + q * ray[2], t[1, 3] + q * ray[1]
        hit = (q > 0) & (h < TOP) & (h > TOP - 14) & (yy > y0) & (yy < y1)
        d[hit] = np.minimum(d[hit], q[hit])
    d = [d.reshape(v.shape)] * 3
    cfg = __import__('yaml').safe_load(open(__file__.replace('test/test_block_find.py', 'config/repair_scrap.yaml'), encoding='utf-8'))
    res = measure_steps(d, k, t, cells, frame, block, DEPTH['surface'], DEPTH['joint'], DEPTH['level'], cells)
    size = RS.see_bed(d, k, t, cells, res, frame, block, gone, cfg, RS.merge(cfg), DEPTH['level'])['gap_size_mm'][0]
    assert (size >= x1 - x0 - 1.0) == close, (size, x1 - x0)
