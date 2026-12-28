"""합성 바닥과 합성 깊이 영상으로 날 각도와 경로 계산 확인. 실제 자갈, 카메라, 로봇이 아니다."""
import copy
import math
import os
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from paving_inspect.depth_step_node import scene
from paving_inspect.gravel import CELL, relax, sweep
from paving_inspect.repair_scrap import (EXCESS, FLAT, HOLD, SCRAPE, SUPPLY, Gap, _room, bed_map, check_config, find_gap, learn_dig,
                                         plan_from_depth, plan_scrape, rate, yaw_limits)
from test_depth_step import CFG as DEPTH, INSP, K, TOP, cam, render

with open(os.path.join(os.path.dirname(__file__), '..', 'config', 'repair_scrap.yaml'), encoding='utf-8') as f:
    CFG = yaml.safe_load(f)['calc']          # 각도·경로 계산 값
FRAME = SimpleNamespace(yaw_deg=0.0, origin_xy=(0.0, 0.0), to_base=lambda u, v: (u, v))
GAP = Gap(100.0, 175.0, 0.0, 80.0)
SHAPE = (37, 40)


def bed(low=None, by=2.5, off=0.0):
    """평균이 목표 높이 + off 인 바닥. low 자리만 by 만큼 꺼짐."""
    z = np.zeros(SHAPE)
    if low is not None:
        z[low] -= by
        z = relax(z, CFG['gravel']['repose_deg'], 200)
    return z - z.mean() - CFG['bed']['seat_mm'] + CFG['bed']['settle_mm'] + off


def cfg(**plan):
    c = copy.deepcopy(CFG)
    c['plan'].update(plan)
    return c


# ---- 자갈 계산
def test_sweep_and_relax_keep_volume():
    rng = np.random.default_rng(0)
    z = rng.normal(-15, 1, SHAPE)
    s = np.c_[rng.uniform(33, 41, (60, 1)), rng.uniform(20, 60, (60, 1)), rng.uniform(33, 41, (60, 1)), rng.uniform(20, 60, (60, 1)),
              rng.uniform(-60, 60, 60), rng.uniform(-16, -13, 60)]
    out, ml = sweep(z, s, CFG['blade'], CFG['gravel'])
    assert np.allclose(out.sum((1, 2)), z.sum()) and (ml >= 0).all()
    assert np.allclose(relax(out, 32.0).sum((1, 2)), z.sum())


def test_sweep_moves_gravel_forward():
    z = np.zeros(SHAPE)
    z[10:14] = 3.0
    g = dict(CFG['gravel'], dig_mm=0.0)
    out, ml = sweep(z, [10, 40, 60, 40, 0, 0.0], CFG['blade'], g)
    mid = slice(3, 37)                                       # 날(75)이 덮는 폭
    assert np.allclose(out[0, 6:29, mid], 0.0)               # 지나간 자리는 날 높이로 평평
    assert out[0, 30:33, mid].mean() > 1.0                   # 더미는 멈춘 날 앞에
    assert ml[0] == pytest.approx(4 * CELL * 3.0 * 74 / 1000, rel=0.05)
    back, _ = sweep(z, [60, 40, 10, 40, 0, 0.0], CFG['blade'], g)
    assert back[0, :5, mid].sum() > 0 and np.allclose(back[0, 6:29, mid], 0.0)


def test_sweep_fills_low_place():
    z = np.zeros(SHAPE)
    z[8:12], z[18:20] = 1.0, -1.0
    out, _ = sweep(z, [6, 40, 60, 40, 0, 0.0], CFG['blade'], dict(CFG['gravel'], dig_mm=0.0))
    assert np.allclose(out[0, 18:20, 3:37], 0.0)


def test_relax_limits_slope():
    z = np.zeros(SHAPE)
    z[:, 20:] = 10.0
    out = relax(z, 32.0, 3000)
    assert np.abs(np.diff(out, axis=1)).max() <= math.tan(math.radians(32)) * CELL + 0.1


# ---- 각도
def test_yaw_limits_from_gap_size():
    lo, hi = yaw_limits((75, 80), CFG['blade'])
    assert lo == 0 and 55 <= hi <= 65
    assert yaw_limits((85, 80), CFG['blade'])[1] > hi        # 틈이 길면 더 돌릴 수 있다
    assert yaw_limits((75, 76), CFG['blade'])[0] > 0         # 폭이 좁으면 0° 로는 안 들어간다
    assert yaw_limits((24.7, 80), CFG['blade'])[1] < 15      # 세로 한 장만 뺀 자리는 거의 못 돌린다
    assert yaw_limits((10, 80), CFG['blade']) is None and yaw_limits((75, 40), CFG['blade']) is None
    assert yaw_limits((50, 80), CFG['blade'])[1] < 40


@pytest.mark.parametrize('size', [(75, 80), (75, 77), (60, 80), (80, 76)])
def test_blade_fits_at_every_allowed_yaw(size):
    lo, hi = yaw_limits(size, CFG['blade'])
    for d in range(lo, hi + 1):
        assert min(_room(size, d, CFG['blade'])) >= -1e-9


# ---- 밀기 순서
def corners(s, blade):
    """밀기의 시작과 끝에서 날 네 모서리."""
    a = math.radians(s['yaw_deg'])
    t, n = np.array([math.sin(a), math.cos(a)]), np.array([math.cos(a), -math.sin(a)])
    return np.array([np.array(p) + i * t * blade['length_mm'] / 2 + j * n * blade['thick_mm'] / 2
                     for p in (s['start_uv'], s['end_uv']) for i in (-1, 1) for j in (-1, 1)])


CASES = {'가로 가운데': np.s_[:, 13:27], '가로 바깥': np.s_[:, :13], '세로 가운데': np.s_[12:25, :], '세로 끝': np.s_[:12, :]}


@pytest.fixture(scope='module')
def plans():
    return {k: plan_scrape(bed(v), GAP, FRAME, cfg(tries=1)) for k, v in CASES.items()}


@pytest.mark.parametrize('name', CASES)
def test_plan_improves_and_stays_inside(plans, name):
    r = plans[name]
    assert r['status'] == SCRAPE and r['strokes']
    c = CFG['blade']
    for s in r['strokes']:
        p = corners(s, c)
        assert p[:, 0].min() >= GAP.u0 + c['clear_u_mm'] - 0.1 and p[:, 0].max() <= GAP.u1 - c['clear_u_mm'] + 0.1
        assert p[:, 1].min() >= GAP.v0 + c['clear_v_mm'] - 0.1 and p[:, 1].max() <= GAP.v1 - c['clear_v_mm'] + 0.1
        assert r['yaw_limits_deg'][0] - 0.1 <= abs(s['yaw_deg']) <= r['yaw_limits_deg'][1] + 0.1
        assert s['tip_mm'] - CFG['gravel']['dig_mm'] >= -CFG['bed']['seat_mm'] - CFG['plan']['max_cut_mm'] - 0.01 and s['push_ml'] <= CFG['plan']['push_max_ml']
    assert r['expected']['flat_mm'] < r['before']['flat_mm']


def test_cross_block_needs_no_turn_but_lengthwise_block_does(plans):
    assert all(abs(s['yaw_deg']) < 30 for s in plans['세로 가운데']['strokes']) and plans['세로 가운데']['expected_ok']
    assert max(abs(s['yaw_deg']) for s in plans['가로 가운데']['strokes']) > 40


def test_plan_is_repeatable():
    a, b = (plan_scrape(bed(CASES['세로 끝']), GAP, FRAME, CFG) for _ in range(2))
    assert a == b


@pytest.mark.parametrize('real', [0.3, 1.5, 2.8])
def test_learn_dig_from_before_and_after(real):
    s, z = {'start_uv': [106.0, 40.0], 'end_uv': [168.0, 40.0], 'yaw_deg': 0.0, 'tip_mm': -15.3}, bed(CASES['세로 끝'])
    a = [6.0, 40.0, 68.0, 40.0, 0.0, -15.3]
    after = relax(sweep(z, a, CFG['blade'], dict(CFG['gravel'], dig_mm=real))[0], CFG['gravel']['repose_deg'])[0]
    noise = np.random.default_rng(0)
    seen = [q + noise.normal(0, 0.3, q.shape) for q in (z, after)]
    assert learn_dig([(*seen, s)], GAP, CFG) == pytest.approx(real, abs=0.3)
    assert learn_dig([], GAP, CFG) == CFG['gravel']['dig_mm']


def test_learn_dig_when_blade_passed_above():
    s, z = {'start_uv': [106.0, 40.0], 'end_uv': [168.0, 40.0], 'yaw_deg': 0.0, 'tip_mm': -14.0}, bed(CASES['세로 끝'])
    d = learn_dig([(z, z, s)], GAP, CFG)
    assert -14.0 - z.max() - 0.3 <= d <= -14.0 - z.max() + 0.6      # 겨우 안 닿는 깊이까지만 안다


def test_flat_bed_needs_nothing():
    r = plan_scrape(bed(), GAP, FRAME, CFG)
    assert r['status'] == FLAT and r['strokes'] == [] and r['expected_ok']


def test_volume_first():
    r = plan_scrape(bed(CASES['세로 끝'], off=-2.5), GAP, FRAME, CFG)
    assert r['status'] == SUPPLY and r['volume_ml'] == pytest.approx(-15.0, abs=0.1) and not r['strokes']
    assert plan_scrape(bed(off=2.0), GAP, FRAME, CFG)['status'] == EXCESS


def test_settle_raises_target():
    c = copy.deepcopy(CFG)
    c['bed']['settle_mm'] = 1.5
    assert plan_scrape(bed(), GAP, FRAME, c)['status'] == SUPPLY


def test_blade_too_long_is_hold():
    g = Gap(100.0, 110.0, 0.0, 80.0)
    z = np.full((5, 40), -CFG['bed']['seat_mm'])
    z[:, :13] -= 1.5
    z[:, 13:] += 0.72
    r = plan_scrape(z, g, FRAME, CFG)
    assert (r['status'], r['reason'], r['strokes']) == (HOLD, 'blade_does_not_fit', [])


def test_one_noisy_cell_is_not_a_peak():
    z = bed()
    z[10, 10] += 5.0
    assert rate(z)[1] < 1.0


def test_blade_direction_in_base():
    f = SimpleNamespace(yaw_deg=10.0, origin_xy=(0.0, 0.0), to_base=lambda u, v: (u, v))
    s = plan_scrape(bed(CASES['세로 끝']), GAP, f, cfg(tries=1))['strokes'][0]
    assert s['blade_base_deg'] == pytest.approx((100.0 - s['yaw_deg']) % 180, abs=0.11)


@pytest.mark.parametrize('sec,key,val', [('blade', 'length_mm', None), ('plan', 'seed', True), ('accept', 'flat_mm', -1), ('bed', 'seat_mm', float('nan'))])
def test_bad_config(sec, key, val):
    c = copy.deepcopy(CFG)
    c[sec][key] = val
    with pytest.raises(ValueError):
        check_config(c)


# ---- 빈 자리 찾기
def wide(size=(75, 80), pad=14, wall=-5.0):
    """1 mm 지도: 양옆(u)은 이웃 블록 0, 앞뒤(v)는 낮은 경계석."""
    z = np.zeros((size[0] + 2 * pad, size[1] + 2 * pad))
    z[:, :pad] = z[:, -pad:] = wall
    z[pad:-pad, pad:-pad] = -15.8
    return z


def test_find_gap_size():
    gap, why = find_gap(wide(), (10.0, 20.0), CFG['gap'])
    assert why is None and gap == Gap(24.0, 99.0, 34.0, 114.0) and gap.size == (75.0, 80.0)


@pytest.mark.parametrize('wall', [-5.0, -8.0])
def test_blurred_edges(wall):
    """12-24 20:13 실물: 경계 높이가 4~6 mm 에 걸쳐 번져, 낮은 경계석(-8) 쪽은 4 mm 넓게 재고 가장자리에 없는 턱이 생겼다."""
    import cv2
    z = wide(wall=wall)
    z = cv2.blur(z, (9, 9), borderType=cv2.BORDER_REPLICATE)
    gap, why = find_gap(z, (0, 0), CFG['gap'])
    assert why is None and 73 <= gap.size[0] <= 75 and 78 <= gap.size[1] <= 80      # 실제보다 넓게 잡지 않는다. 좁게는 한쪽 1 mm 까지
    q, why = bed_map(z, (0, 0), gap, CFG['gap'])
    assert why is None and np.abs(q + 15.8).max() < 0.3


def test_open_end_is_limited_to_removed_blocks():
    """줄 끝: 이웃 블록 없이 자갈이 비탈로 올라가 -8 에서 끝난다. 뺀 블록 자리보다 정한 만큼만 넓게 본다."""
    z = wide()
    z[-26:, 14:-14] = np.minimum(-15.8 + np.arange(26) * 0.4, -8.0)[:, None]
    free, _ = find_gap(z, (0, 0), CFG['gap'])
    gap, why = find_gap(z, (0, 0), CFG['gap'], (10.0, 85.5, 10.0, 98.0))
    assert why is None and free.u1 > 86 and gap == Gap(14.0, 85.0, 14.0, 94.0)
    assert find_gap(z, (0, 0), CFG['gap'], (40.0, 55.0, 10.0, 98.0))[1] == 'no_gap'


def test_find_gap_refuses():
    assert find_gap(np.zeros((103, 108)), (0, 0), CFG['gap'])[1] == 'no_gap'
    z = wide()
    z[14:, 14:-14] = -15.8                                    # 옆 블록도 없어 끝이 안 보임
    assert find_gap(z, (0, 0), CFG['gap'])[1] == 'no_edge'


def test_bed_map_obstacle_and_missing_depth():
    z = wide()
    gap, _ = find_gap(z, (0, 0), CFG['gap'])
    q, why = bed_map(z, (0, 0), gap, CFG['gap'])
    assert why is None and q.shape == SHAPE and np.allclose(q, -15.8)
    few = z.copy()
    few[40:43, 40:44] = np.nan
    q, why = bed_map(few, (0, 0), gap, CFG['gap'])
    assert why is None and np.allclose(q, -15.8)
    few[20:60, 20:60] = np.nan
    assert bed_map(few, (0, 0), gap, CFG['gap'])[1] == 'no_depth'
    z[40:60, 40:60] = -2.0
    assert bed_map(z, (0, 0), gap, CFG['gap'])[1] == 'obstacle'


# ---- 합성 깊이 영상부터 끝까지
def depth_case(gone, pattern='1', noise=0.4, bump=0.0):
    cells, frame, block = scene(INSP, 'upper', [], pattern, DEPTH['layout'])
    T = cam(504.0, 154.0)
    d = render(T, gone=gone, cells=cells)                     # 바닥은 윗면보다 14 낮다
    d = d + bump
    rng = np.random.default_rng(3)
    c = copy.deepcopy(CFG)
    c['bed']['seat_mm'] = 14.0
    ref = np.array([0.0, 0.0, TOP - bump])
    return ([d + rng.normal(0, noise, d.shape) for _ in range(8)], K, T, [q for q in cells if q.cell_id in gone], frame, block, ref, c)


def test_from_depth_finds_three_cross_blocks():
    """패턴 1 의 가운데 세로 3장(7~9). 합성 장면에는 경계석이 없어 폭 방향은 끝이 안 보인다."""
    a = depth_case({7, 8, 9})
    assert plan_from_depth(*a)['reason'] == 'no_edge'


def test_from_depth_with_curb():
    depths, k, T, cells, frame, block, ref, c = depth_case({7, 8, 9})
    x = [frame.to_base(*q.center_uv)[0] for q in cells]
    y0, y1 = DEPTH['layout']['beds']['upper'][2:]
    v, u = np.mgrid[:480, :848]
    ray = T[:3, :3] @ np.stack([(u.ravel() - k[0, 2]) / k[0, 0], (v.ravel() - k[1, 2]) / k[1, 1], np.ones(u.size)])
    s = (TOP - 5 - T[2, 3]) / ray[2]                          # 윗면보다 5 낮은 경계석
    y = (T[1, 3] + s * ray[1]).reshape(480, 848)
    depths = [np.where((y < y0) | (y > y1), s.reshape(480, 848), d) for d in depths]
    r = plan_from_depth(depths, k, T, cells, frame, block, ref, c)
    assert r['status'] == FLAT, r
    assert r['gap_size_mm'][0] == pytest.approx(max(x) - min(x) + 24 + 1.4, abs=2.5) and r['gap_size_mm'][1] == pytest.approx(y1 - y0, abs=2.5)
    assert abs(r['mean_off_mm']) < 0.3
    assert plan_from_depth(depths, k, T, cells, frame, block, ref + [0, 0, 3.0], c)['status'] == SUPPLY      # 이웃 윗면보다 3 더 낮은 바닥


def test_from_depth_refuses():
    a = depth_case({7, 8, 9})
    with pytest.raises(ValueError):
        plan_from_depth(*a[:3], [], *a[4:])
    far = [copy.copy(a[3][0])]
    far[0].center_uv = (900.0, 40.0)
    assert plan_from_depth(*a[:3], far, *a[4:])['reason'] == 'out_of_view'
    b = depth_case(set())
    cells = scene(INSP, 'upper', [7, 8, 9], '1', DEPTH['layout'])[0]
    assert plan_from_depth(*b[:3], cells, *b[4:])['reason'] == 'no_gap'      # 블록이 아직 있음
