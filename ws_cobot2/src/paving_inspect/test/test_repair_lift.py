"""합성 깊이 영상과 가짜 로봇·그리퍼로 회수 시험의 계산과 순서 확인. 실제 로봇이 아니다."""
import copy
import math
import os

import numpy as np
import pytest
import yaml

from paving_common.fake_robot import FakeRobotIO
from paving_common.geometry import Workspace
from paving_common.robot_io import ProbeResult
from paving_inspect.depth_step import measure_aligned
from paving_inspect.depth_step_node import scene
from paving_inspect.repair_lift import (LiftAbort, compare, finger_room, lift_level, lift_units, plan_lift, run_lift, run_put_back, run_reinstall,
                                        tool_rz, unit_cells, unit_span)
from paving_inspect.rg2 import tip_rise, width_from_joint
from test_depth_step import CFG as DEPTH, INSP, K, SHAPE, TOP, cam, render

with open(os.path.join(os.path.dirname(__file__), '..', 'config', 'repair_lift.yaml'), encoding='utf-8') as f:
    CFG = yaml.safe_load(f)
CELLS, FRAME, BLOCK = scene(INSP, 'upper', [], '1', DEPTH['layout'])
TOUCH_Z = 41.0


class Log:
    def __init__(self):
        self.lines = []

    def info(self, m):
        self.lines.append(m)

    warn = error = info


# ---- 그리퍼 식
def test_tip_rise_matches_real_picks():
    """jhk 가 실제로 집은 깊이(가로 TCP 20.3, 세로 6.0)에서 손끝은 모두 윗면 아래 4~6 mm."""
    assert 4.0 < 20.3 - tip_rise(73.5) < 6.0 and 4.0 < 6.0 - tip_rise(24.5) < 6.0
    assert tip_rise(0.0) == 0.0 and tip_rise(95.0) > tip_rise(75.0) > tip_rise(24.0) > 0
    with pytest.raises(ValueError):
        tip_rise(110.0)


def test_width_from_joint_closed_to_open():
    w = [width_from_joint(j) for j in np.linspace(0.7854, -0.4, 20)]
    assert all(b > a for a, b in zip(w, w[1:])) and w[0] < 5 and w[-1] > 90


# ---- 함께 뺄 칸, 방향
def test_unit_cells():
    kinds = {c.cell_id: unit_cells(CELLS, c.cell_id, BLOCK) for c in CELLS}
    assert [kinds[i][0] for i in range(1, 13)] == list('VVVHHHVVVHHH')
    assert [c.cell_id for c in kinds[2][1]] == [2]
    assert sorted(c.cell_id for c in kinds[5][1]) == [4, 5, 6] and kinds[5][1][1].cell_id == 5      # 가운데가 5번
    with pytest.raises(ValueError):
        unit_cells(CELLS, 13, BLOCK)


@pytest.mark.parametrize('pattern, cell, want', [
    ('1', 2, [[1], [2], [3]]), ('1', 8, [[7], [8], [9]]), ('1', 5, [[4, 5, 6]]), ('1', 12, [[10, 11, 12]]),
    ('2', 7, [[7, 8, 9]]), ('3', 4, [[4], [5], [6]]), ('3', 6, [[5], [6], [7]]), ('3', 9, [[7], [8], [9]]), ('3', 2, [[1, 2, 3]]),
    ('HHHVHHHVVHHH', 8, [[5, 6, 7], [8]]), ('HHHVHHHVVHHH', 9, [[9], [10, 11, 12]])])
def test_vertical_cell_takes_neighbours_until_the_tools_fit(pattern, cell, want):
    """12-28 사용자 "세로 칸도 스크래퍼랑 다짐판이 들어갈 수 있게": 세로 한 장 자리(24)에는 다짐판(70+2)이 안 들어가서
    이어진 세로 3장(73.4)을, 세로가 모자라면 옆 가로 묶음까지 뺀다. 가로 묶음은 그것만."""
    cells, _, block = scene(INSP, 'upper', [], pattern, DEPTH['layout'])
    got = lift_units(cells, cell, block, 72.0)
    assert [sorted(c.cell_id for c in g) for _, g in got] == want
    a, b = unit_span(got, block)
    assert 72.0 <= b - a <= 100.0 and all(k == ('V' if len(g) == 1 else 'H') for k, g in got)
    assert [g for _, g in got] == sorted((g for _, g in got), key=lambda g: g[0].center_uv[0])         # 로봇 쪽부터


def test_lift_units_limits():
    assert [sorted(c.cell_id for c in g) for _, g in lift_units(CELLS, 2, BLOCK, 0.0)] == [[2]]
    with pytest.raises(ValueError, match='안 됨'):
        lift_units(CELLS, 2, BLOCK, 400.0)
    with pytest.raises(ValueError):
        lift_units(CELLS, 13, BLOCK, 72.0)


def test_each_vertical_block_of_the_three_is_planned_from_one_picture():
    """세로 3장은 한 장씩 잡는다 (손가락은 인도 폭 방향 양 끝, 가로 3장과 같은 방향)."""
    d, T = shot()
    res, placed = measure_aligned(d, K, T, CELLS, FRAME, BLOCK, DEPTH['surface'], DEPTH['joint'], lift_level(DEPTH['level'], CFG), DEPTH['align'])
    plans = [plan_lift(d, K, T, placed, res, FRAME, BLOCK, g[0].cell_id, CFG, True) for _, g in lift_units(placed, 8, BLOCK, 72.0)]
    assert [(p['kind'], p['cells']) for p in plans] == [('V', [7]), ('V', [8]), ('V', [9])]
    xs = [p['xy'][0] for p in plans]
    assert xs[1] - xs[0] == pytest.approx(24.7, abs=0.6) and xs[2] - xs[1] == pytest.approx(24.7, abs=0.6)
    assert len({tuple(p['orient']) for p in plans}) == 1 and len({round(p['xy'][1], 1) for p in plans}) == 1


@pytest.mark.parametrize('near', [-138.34, 41.0])
def test_tool_opens_across_the_walk(near):
    rz = tool_rz(131.15, 0.2, near)
    assert abs(rz - near) < 5
    assert (131.15 - rz) % 180 == pytest.approx(90.2)       # 손가락이 벌어지는 방향 = RX - RZ


# ---- 손가락 자리
def flat_map(curb=-6.0):
    z = np.zeros((30, 130))
    z[:, :27] = z[:, 103:] = curb                            # 블록 묶음은 27~103 (76 mm)
    return z


def test_finger_room():
    f, a = CFG['finger'], (15.0, 102.3, 1, 74.5, 95.0)
    assert finger_room(flat_map(), (0, 0), *a, f)[0] == pytest.approx(-5.0)      # 경계석 -6 + 간격 1
    z = flat_map()
    z[:, 122:] = 3.0                                         # 벌린 손가락이 지나는 바깥쪽 물건: 그때는 손끝이 높아 괜찮다
    assert finger_room(z, (0, 0), *a, f)[0] < -2.5
    z[:, 122:] = 30.0
    assert finger_room(z, (0, 0), *a, f)[0] > 10
    z[:, 105:] = np.nan
    assert finger_room(z, (0, 0), *a, f)[1] > 0.9
    assert finger_room(flat_map()[:, :110], (0, 0), *a, f) == (math.inf, 1.0)


# ---- 합성 깊이 영상으로 계획
def shot(curb=-6.0, dz=None, gone=(), wall=None):
    """블록 묶음 앞뒤(Y)에 경계석을 놓은 깊이 영상. wall: 바깥쪽(+Y)만 다른 높이."""
    T = cam(504.0, 154.0)
    d = render(T, dz=dz, gone=gone, cells=CELLS)
    v, u = np.mgrid[:SHAPE[0], :SHAPE[1]]
    ray = T[:3, :3] @ np.stack([(u.ravel() - K[0, 2]) / K[0, 0], (v.ravel() - K[1, 2]) / K[1, 1], np.ones(u.size)])
    y0, y1 = DEPTH['layout']['beds']['upper'][2:]
    for lo, hi, h in ((-1e9, y0, curb), (y1, 1e9, curb if wall is None else wall)):
        s = (TOP + h - T[2, 3]) / ray[2]
        y = (T[1, 3] + s * ray[1]).reshape(SHAPE)
        d = np.where((y > lo) & (y < hi), s.reshape(SHAPE), d)
    rng = np.random.default_rng(0)
    return [d + rng.normal(0, 0.3, d.shape) for _ in range(6)], T


def outside(T):
    v, u = np.mgrid[:SHAPE[0], :SHAPE[1]]
    ray = T[:3, :3] @ np.stack([(u.ravel() - K[0, 2]) / K[0, 0], (v.ravel() - K[1, 2]) / K[1, 1], np.ones(u.size)])
    return (T[1, 3] + (TOP - 6 - T[2, 3]) / ray[2] * ray[1]).reshape(SHAPE) > DEPTH['layout']['beds']['upper'][3]


def plan(cell, cfg=CFG, unseen_ok=False, blind=False, **kw):
    depths, T = shot(**kw)
    if blind:                                                # 바깥 경계석(+Y)의 깊이가 안 찍힘
        depths = [np.where(outside(T), 0, d) for d in depths]
    res, placed = measure_aligned(depths, K, T, CELLS, FRAME, BLOCK, DEPTH['surface'], DEPTH['joint'], lift_level(DEPTH['level'], CFG), DEPTH['align'])
    return plan_lift(depths, K, T, placed, res, FRAME, BLOCK, cell, cfg, unseen_ok)


def test_unseen_finger_spot_is_filled_by_a_second_look_from_above_it():
    depths, T = shot()
    blind = [np.where(outside(T), 0, d) for d in depths]
    res, placed = measure_aligned(blind, K, T, CELLS, FRAME, BLOCK, DEPTH['surface'], DEPTH['joint'], lift_level(DEPTH['level'], CFG), DEPTH['align'])
    with pytest.raises(LiftAbort, match='unseen_ok') as e:
        plan_lift(blind, K, T, placed, res, FRAME, BLOCK, 4, CFG)
    x, y = e.value.look
    assert y > DEPTH['layout']['beds']['upper'][3] + 5                    # 바깥 경계석 쪽, 손가락이 지나갈 자리
    T2 = cam(x - 50.0, y)                                                 # 카메라를 그 위로 옮김
    d2 = render(T2, cells=CELLS)
    v, u = np.mgrid[:SHAPE[0], :SHAPE[1]]
    ray = T2[:3, :3] @ np.stack([(u.ravel() - K[0, 2]) / K[0, 0], (v.ravel() - K[1, 2]) / K[1, 1], np.ones(u.size)])
    y0, y1 = DEPTH['layout']['beds']['upper'][2:]
    for lo, hi in ((-1e9, y0), (y1, 1e9)):
        sd = (TOP - 6.0 - T2[2, 3]) / ray[2]
        yy = (T2[1, 3] + sd * ray[1]).reshape(SHAPE)
        d2 = np.where((yy > lo) & (yy < hi), sd.reshape(SHAPE), d2)
    p = plan_lift(blind, K, T, placed, res, FRAME, BLOCK, 4, CFG, extra=[([d2] * 3, K, T2)])
    assert 'assumed' not in p['sides']['바깥쪽'] and p['sides']['바깥쪽']['tip_above_mm'] == pytest.approx(-5.0, abs=0.6)


def test_plan_lengthwise_and_cross():
    h, v = plan(5), plan(2)
    assert (h['kind'], sorted(h['cells']), h['touch_cell']) == ('H', [4, 5, 6], 5) and (v['kind'], v['cells']) == ('V', [2])
    for p in (h, v):
        assert p['bite_mm'] == pytest.approx(4.0, abs=0.3) and p['tip_mm'] == pytest.approx(-4.0, abs=0.3)
        assert p['tcp_from_touch_mm'] == pytest.approx(-4.0 - tip_rise(74.5), abs=0.5)
    want = {c.cell_id: FRAME.to_base(*c.center_uv) for c in CELLS}
    assert h['xy'] == pytest.approx(want[5], abs=2.0) and v['xy'] == pytest.approx(want[2], abs=2.0)


def test_plan_bites_deeper_for_sunken_block_and_less_for_high_curb():
    ids = plan(4)['cells']
    p = plan(4, dz={ids[0]: -2.0}, curb=-9.0)
    assert p['tip_mm'] == pytest.approx(-6.0, abs=0.4) and p['bite_mm'] == pytest.approx(4.0, abs=0.3)
    q = plan(4, curb=-4.5)
    assert 2.5 <= q['bite_mm'] < 3.7 and q['tip_mm'] > -3.7


def test_uneven_rows_still_find_the_level():
    """12-24 19:38 실물: 일부러 기울인 블록 때문에 면이 폭 방향으로 기울어 보여 원래 한계로는 기준면을 못 찾았다."""
    y = np.mean([FRAME.to_base(*c.center_uv)[1] for c in CELLS])
    dz = {c.cell_id: 0.044 * (FRAME.to_base(*c.center_uv)[1] - y) for c in CELLS}      # 실물에서 평소 기울기와의 차 (0.025 - -0.019)
    depths, T = shot(dz=dz)

    def status(level):
        return measure_aligned(depths, K, T, CELLS, FRAME, BLOCK, DEPTH['surface'], DEPTH['joint'], level, DEPTH['align'])[0]['level']['reason']
    assert status(DEPTH['level']) == 'no_level' and status(lift_level(DEPTH['level'], CFG)) is None
    assert plan(5, dz=dz)['bite_mm'] >= CFG['grip']['min_bite_mm'] and DEPTH['level']['slope_tol'][1] == 0.04
    with pytest.raises(LiftAbort):
        plan(5, gone=set(range(1, 13)))                      # 블록이 없으면 넓힌 한계로도 거부


def test_plan_refuses():
    with pytest.raises(LiftAbort, match='높아'):
        plan(4, curb=-3.0)
    with pytest.raises(LiftAbort, match='높아'):
        plan(4, wall=10.0)                                   # 12-23 처럼 바깥 경계석이 한 단 높을 때
    with pytest.raises(LiftAbort, match='볼 수 없거나 비어'):
        plan(4, gone={5})


def test_unseen_curb_needs_a_look_and_bites_shallower():
    with pytest.raises(LiftAbort, match='unseen_ok'):
        plan(4, blind=True)
    p = plan(4, blind=True, unseen_ok=True)
    assert p['tip_mm'] == pytest.approx(CFG['finger']['unseen_tip_mm'], abs=0.01) and p['sides']['바깥쪽']['assumed']
    assert 'assumed' not in p['sides']['안쪽(도로)'] and 'assumed' not in plan(4, unseen_ok=True)['sides']['바깥쪽']
    with pytest.raises(LiftAbort, match='높아'):
        plan(4, wall=10.0, unseen_ok=True)                   # 보이는 물건은 그대로 거부


def test_offset_is_added():
    c = copy.deepcopy(CFG)
    c['pose']['offset_xy'] = [1.5, -2.0]
    a, b = plan(2), plan(2, c)
    assert np.subtract(b['xy'], a['xy']) == pytest.approx([1.5, -2.0]) and np.subtract(b['touch_xy'], a['touch_xy']) == pytest.approx([1.5, -2.0])


# ---- 동작 순서
class Hand:
    def __init__(self, robot, hold=74.6, drop=None):
        self.robot, self.hold, self.drop, self.w, self.log = robot, hold, drop, 30.0, []

    def _do(self, what, w):
        self.w = w
        self.robot.log.append((what, round(w, 1), round(self.robot.pos[2], 1)))
        return w

    def open(self, w):
        return self._do('open', w)

    def close(self):
        return self._do('close', 2.0 if self.w < 50 else self.hold)

    def width(self):
        return self.w if self.drop is None else self.drop


class Robot(FakeRobotIO):
    """touch: 윗면 높이. stop: 벌린 채(또는 든 채) 살피며 내려갈 때 막히는 높이."""

    def __init__(self, touch=TOUCH_Z, stop=(None, None)):
        ws = Workspace(**{k: tuple(v) if isinstance(v, list) else v for k, v in INSP['workspace'].items()})
        super().__init__(ws, lambda x, y: touch)
        self.stop, self.checks = list(stop), 0

    def probe_z(self, x, y, z0, z1, orient, p):
        if p is not CFG['check']:
            return super().probe_z(x, y, z0, z1, orient, p)
        s, self.checks = self.stop[self.checks], self.checks + 1
        self.log.append(('check', round(z0, 1), round(z1, 1)))
        self.pos = [x, y, z0, *orient]
        return ProbeResult(False, reason='below_limit') if s is None else ProbeResult(True, s, 'contact')


PLAN = {'kind': 'H', 'cells': [6, 5, 4], 'xy': [467.4, 153.0], 'touch_cell': 5, 'touch_xy': [467.4, 153.0], 'dev_mm': {4: 0, 5: 0, 6: 0},
        'tip_mm': -4.0, 'bite_mm': 4.0, 'sides': {}, 'tcp_from_touch_mm': -19.6, 'orient': [131.15, 179.97, -139.05]}
GRIP_Z = TOUCH_Z - 19.6


def go(robot, hand=None, **kw):
    hand = hand or Hand(robot)
    return run_lift(robot, hand, PLAN, CFG, INSP['probe'], Log(), sleep=lambda s: None, **kw)


def test_lift_and_put_back_in_order():
    r = Robot()
    out = go(r)
    assert out['done'] and out['touch_z'] == TOUCH_Z and out['grip_z'] == pytest.approx(GRIP_Z)
    kinds = [q for q in r.log if q[0] != 'movel']
    assert [q[0] for q in kinds] == ['close', 'probe', 'open', 'check', 'close', 'check', 'open']
    assert kinds[4][2] == pytest.approx(GRIP_Z, abs=0.1) and kinds[6][2] == pytest.approx(GRIP_Z, abs=0.1)      # 무는 높이에서 잡고 놓음
    z = [q[1][2] for q in r.log if q[0] == 'movel']
    assert min(z) == pytest.approx(GRIP_Z, abs=0.01) and z[-1] == CFG['move']['travel_z']
    side = [(a[1], b[1]) for a, b in zip(r.log, r.log[1:]) if a[0] == b[0] == 'movel' and a[1][:2] != b[1][:2]]
    assert all(min(a[2], b[2]) >= CFG['move']['travel_z'] - 0.01 for a, b in side)                               # 옆으로는 높은 곳에서만


def test_dry_run_only_hovers():
    r = Robot()
    assert go(r, dry_run=True) == {'dry_run': True}
    assert [q[0] for q in r.log if q[0] != 'movel'] == ['close']
    assert min(q[1][2] for q in r.log if q[0] == 'movel') >= CFG['touch']['expect_z'] + CFG['move']['hover_mm'] - 0.01


def test_wrong_touch_height_stops_before_opening():
    r = Robot(touch=TOUCH_Z - 8.0)
    with pytest.raises(LiftAbort, match='닿은 높이') as e:
        go(r)
    assert not e.value.holding and 'open' not in [q[0] for q in r.log] and r.pos[2] == CFG['move']['travel_z']


def test_blocked_way_down_does_not_close():
    r = Robot(stop=(GRIP_Z + 6.0, None))
    with pytest.raises(LiftAbort, match='길이 막힘') as e:
        go(r)
    assert not e.value.holding and [q[0] for q in r.log].count('close') == 1 and r.pos[2] == CFG['move']['travel_z']


@pytest.mark.parametrize('w', [40.0, 85.0])
def test_missed_grip_opens_and_leaves(w):
    r = Robot()
    with pytest.raises(LiftAbort, match='잡지 못함') as e:
        go(r, Hand(r, hold=w))
    assert not e.value.holding and [q for q in r.log if q[0] == 'open'][-1][1] == 95.0 and r.pos[2] == CFG['move']['travel_z']


def test_lost_block_keeps_holding_high():
    r = Robot()
    with pytest.raises(LiftAbort, match='폭이') as e:
        go(r, Hand(r, drop=50.0))
    assert e.value.holding and r.pos[2] == pytest.approx(GRIP_Z + CFG['move']['lift_mm'], abs=0.01) and r.log[-1][0] == 'movel'


def test_jam_on_the_way_back_keeps_holding_high():
    r = Robot(stop=(None, GRIP_Z + 9.0))
    with pytest.raises(LiftAbort, match='제자리') as e:
        go(r)
    assert e.value.holding and [q[0] for q in r.log].count('open') == 1 and r.pos[2] >= GRIP_Z + 19


def test_touching_the_bed_at_its_old_height_is_seated():
    """12-24 19:46 실물: 원래 높이에서 바닥에 닿은 것을 걸림으로 보고 쥔 채 멈췄다."""
    for up in (-0.1, 1.5):                                   # 먼저 닿으면 더 누르지 않고 그 높이에서 놓는다
        r = Robot(stop=(None, GRIP_Z + up))
        out = go(r)
        assert out['done'] and [q for q in r.log if q[0] == 'open'][-1][2] == pytest.approx(GRIP_Z + max(up, 0), abs=0.1)


def held(stop=None, dx=0.0, w=73.0):
    r = Robot(stop=(stop, None))
    r.pos = [PLAN['xy'][0] + dx, PLAN['xy'][1], GRIP_Z + CFG['move']['lift_mm'], *PLAN['orient']]
    h = Hand(r)
    h.w = w
    return r, h


def test_put_back_goes_straight_down_and_opens():
    r, h = held(stop=GRIP_Z)
    out = run_put_back(r, h, PLAN, CFG, Log())
    assert out['done'] and [q[0] for q in r.log] == ['check', 'movel', 'open', 'movel', 'movel']
    assert r.log[2][2] == pytest.approx(GRIP_Z, abs=0.1) and all(q[1][:2] == tuple(PLAN['xy']) for q in r.log if q[0] == 'movel')


@pytest.mark.parametrize('kw', [{'dx': 5.0}, {'w': 95.0}, {'stop': GRIP_Z + 9.0}])
def test_put_back_does_not_release_when_unsure(kw):
    r, h = held(**kw)
    with pytest.raises(LiftAbort):
        run_put_back(r, h, PLAN, CFG, Log())
    assert not [q for q in r.log if q[0] in ('open', 'movel')]


def test_values_are_kept_when_aborted():
    out, r = {}, Robot(stop=(None, GRIP_Z + 9.0))
    with pytest.raises(LiftAbort):
        go(r, out=out)
    assert out['grip_z'] == pytest.approx(GRIP_Z) and out['grip_width'] == 74.6


def test_last_held_record(tmp_path):
    from paving_inspect.repair_lift_node import last_held
    with pytest.raises(ValueError):
        last_held(str(tmp_path))
    (tmp_path / 'lift_1.json').write_text('{"holding": true, "plan": {}}')
    (tmp_path / 'lift_1_put_back.json').write_text('{}')
    assert last_held(str(tmp_path))[1] == str(tmp_path / 'lift_1')
    (tmp_path / 'lift_2.json').write_text('{"holding": false}')
    with pytest.raises(ValueError):
        last_held(str(tmp_path))


def test_gripper_already_holding_something():
    r = Robot()
    h = Hand(r)
    h.w = 74.0
    with pytest.raises(LiftAbort, match='다 안 닫힘'):
        go(r, h)


def test_compare():
    def res(**k):
        return {'cells': [{'cell_id': int(i[1:]), 'status': 'OK' if v is not None else 'UNCERTAIN', 'dev_mm': v} for i, v in k.items()]}
    rows = compare(res(c1=0.0, c2=0.1, c3=0.0), res(c1=0.4, c2=2.0, c3=None), 1.0)
    assert [q['moved'] for q in rows] == [False, True, True] and rows[1]['diff'] == 1.9 and rows[2]['diff'] is None
    rows = compare(res(c1=0.0, c2=0.1, c3=0.0), res(c1=0.0, c2=0.1, c3=None), 1.0, taken=[2, 3])
    assert [q['moved'] for q in rows] == [False, True, False]                       # 빼낸 2번이 그대로 보임


# ---- 다진 뒤 도로의 블록을 다시 집어 빈 자리에 놓기 (repair)
LIFTED = {'grip_z': GRIP_Z, 'place_xy': [540.0, 10.0], 'place_z': 21.0}
SPOT = {'xy': [540.0, 10.0], 'tcp_from_grip_mm': -1.5}
EXPECT = GRIP_Z - 1.0                      # 다진 바닥이 '지금 깔면 -1.0' 이고 뺄 때 블록은 모두 0


def again(robot, hand=None):
    return run_reinstall(robot, hand or Hand(robot), PLAN, LIFTED, SPOT, -1.0, CFG, Log())


def test_reinstall_takes_from_the_road_and_seats_where_it_touches():
    r = Robot(stop=(None, EXPECT - 0.4))                  # 잡으러 내려가는 길은 비어 있고, 빈 자리에서 0.4 아래 닿음
    out = again(r)
    assert out['where'] == 'gap' and out['seat_z'] == pytest.approx(EXPECT - 0.4) and out['expect_z'] == pytest.approx(EXPECT)
    kinds = [q for q in r.log if q[0] != 'movel']
    assert [q[0] for q in kinds] == ['open', 'check', 'close', 'check', 'open']
    assert kinds[2][2] == pytest.approx(21.0, abs=0.1)          # 도로에 놓았던 높이에서 다시 잡음
    assert kinds[4][2] == pytest.approx(EXPECT - 0.4, abs=0.1)  # 닿은 높이에서 놓음
    assert r.log[-1][1][2] == CFG['move']['travel_z']
    side = [(a[1], b[1]) for a, b in zip(r.log, r.log[1:]) if a[0] == b[0] == 'movel' and a[1][:2] != b[1][:2]]
    assert all(a[2] == b[2] == CFG['move']['travel_z'] for a, b in side)     # 옆으로는 높은 곳에서만


def test_reinstall_puts_it_back_on_the_road_when_it_sits_on_a_neighbour():
    r = Robot(stop=(None, *[EXPECT + 9.0] * 5, 21.0))     # 옆 블록 위에 얹힘 → 도로에 되돌림
    with pytest.raises(LiftAbort, match='도로에 되돌려') as e:
        again(r)
    assert not e.value.holding
    kinds = [q[0] for q in r.log if q[0] != 'movel']
    assert kinds == ['open', 'check', 'close', *['check'] * 6, 'open']        # 옮겨 다시 네 번, 빈 자리에서는 벌리지 않음
    assert [q for q in r.log if q[0] == 'open'][-1][2] == pytest.approx(21.0, abs=0.1)


def test_reinstall_moves_a_little_and_tries_again_when_caught():
    r = Robot(stop=(None, EXPECT + 5.0, EXPECT + 0.2))
    out = again(r)
    at = [q for q in r.log if q[0] == 'open'][-1]
    assert out['where'] == 'gap' and out['tries'] == 2 and not out.get('forced') and at[2] == pytest.approx(EXPECT + 0.2, abs=.1)


def test_reinstall_just_places_it_when_every_try_is_a_bit_high():
    """12-30 15:08 사용자 "블록을 놨는데 다시 돌려놓고 왜 멈춰 그냥 놔야지"."""
    out = again(Robot(stop=(None, EXPECT + 5.0, EXPECT + 4.0, EXPECT + 6.0, EXPECT + 5.0, EXPECT + 5.0, EXPECT + 4.0)))
    assert out['where'] == 'gap' and out['forced'] and out['seat_z'] == pytest.approx(EXPECT + 4.0)


def test_block_held_low_is_expected_that_much_higher():
    """12-30 15:08 실제: 도로에 3.26 높게 닿은 블록이 빈 자리에서도 3.42 높게 닿았는데 걸린 것으로 봄."""
    r = Robot(stop=(None, EXPECT + 3.42))
    out = run_reinstall(r, Hand(r), PLAN, dict(LIFTED, place_over_mm=3.26), SPOT, -1.0, CFG, Log())
    assert out['where'] == 'gap' and out['seat_over_mm'] == pytest.approx(0.16, abs=.01) and out['tries'] == 1
    from paving_inspect.repair_lift import held_low
    c = CFG['reinstall']
    assert held_low({'place_over_mm': -1.5}, {'place': '판'}, c) == 0.0 and held_low({'place_over_mm': 2.0}, {'place': '판'}, c) == 2.0
    assert held_low({'place_over_mm': 12.0}, {}, c) == c['held_max_mm'] and held_low({}, {}, c) == 0.0


def test_reinstall_does_not_drop_it_when_the_bed_is_far_lower():
    r = Robot(stop=(None, None, 21.0))                    # 예상보다 4 mm 아래까지 안 닿음 → 놓지 않음
    with pytest.raises(LiftAbort, match='안 닿음'):
        again(r)


def test_reinstall_keeps_holding_when_the_road_is_blocked_too():
    r = Robot(stop=(None, *[EXPECT + 9.0] * 5, None))
    with pytest.raises(LiftAbort, match='도로에도') as e:
        again(r)
    assert e.value.holding


def test_reinstall_does_not_close_when_the_road_blocks_are_gone_or_moved():
    r = Robot(stop=(21.0 + 8.0,))                         # 손가락이 내려가다 무언가에 닿음
    with pytest.raises(LiftAbort, match='옮겨졌는지') as e:
        again(r)
    assert not e.value.holding and 'close' not in [q[0] for q in r.log]


def test_reinstall_stops_without_holding_when_the_grip_misses():
    r = Robot(stop=(None,))
    with pytest.raises(LiftAbort, match='도로에서 잡지 못함') as e:
        again(r, Hand(r, hold=40.0))
    assert not e.value.holding and r.log[-1][0] == 'movel'


# ---- 촬영 자세로 갈 때 홈을 거칠지 (12-28 사용자: 단계 사이마다 홈은 필요 없음)
class Mover:
    def __init__(self, pos):
        self.pos, self.log = list(pos), []

    def current_pos(self):
        return self.pos

    def movel(self, p, *a):
        self.log.append(('movel', list(p)))
        self.pos = list(p)

    def movej(self, j, *a):
        self.log.append(('movej', list(j)))
        self.pos = [367.2, 3.2, 195.4, 0.0, 180.0, 0.0]


VIEW = [537.6, 72.5, 170.1, 0.0, 180.0, 0.0]
R = {'home_j': [0, 0, 90, 0, 90, 0], 'home_vel': 30, 'home_acc': 30}
V = {'raise_z': 150.0, 'vel': 60, 'acc': 60, 'settle_s': 0.0}


@pytest.mark.parametrize('pos, home', [
    ([624.1, 152.6, 200.0, 131.2, 180.0, -139.1], False),       # 블록을 놓고 높이 올라온 뒤: 옆으로 → 내려감
    ([565.5, -64.2, 170.1, 0.0, 180.0, 0.0], False),            # 도로 촬영 자세에서
    ([624.1, 152.6, 40.0, 131.2, 180.0, -139.1], True),         # 낮은 곳에서는 위로 → 홈
    ([500.0, 0.0, 200.0, 0.0, 120.0, 0.0], True),               # 공구가 아래를 안 보면 홈
])
def test_go_look_skips_home_when_already_high_and_pointing_down(monkeypatch, pos, home):
    import paving_inspect.repair_lift_node as n
    monkeypatch.setattr(n, 'check_tcp', lambda robot, r: None)
    monkeypatch.setattr('paving_inspect.depth_step_node.check_tcp', lambda robot, r: None)
    monkeypatch.setattr('paving_inspect.depth_step_node.time.sleep', lambda s: None)
    rb = Mover(pos)
    n.go_look(rb, R, V, VIEW)
    assert any(k == 'movej' for k, _ in rb.log) == home and rb.pos == VIEW
    if not home:
        assert all(p[2] >= min(pos[2], VIEW[2]) - 1e-6 for _, p in rb.log)          # 가는 동안 지금 높이·촬영 높이 아래로 안 내려감


def test_go_look_comes_straight_down_first_from_the_both_sidewalks_view(monkeypatch):
    """12-30 13:56 실제: 양쪽 검사가 끝난 높이 336 에서 그대로 옆으로 가라고 해 컨트롤러가 거절 (Pose is NOT REACHABLE)."""
    import paving_inspect.repair_lift_node as n
    monkeypatch.setattr(n, 'check_tcp', lambda robot, r: None)
    rb, view = Mover([538.1, -67.3, 335.8, 171.7, -179.9, 171.7]), [542.75, -202.71, 170.16, 0.0, 180.0, 0.0]
    n.go_look(rb, R, V, view)
    p = [q for _, q in rb.log]
    assert p[0][:3] == [538.1, -67.3, 233.0] and p[1][:3] == [542.75, -202.71, 233.0] and rb.pos == view


@pytest.mark.parametrize('pos', [[319.9, 15.0, 232.9, 0.0, 180.0, 0.0], [600.0, -100.0, 200.0, 0.0, 180.0, 0.0]])
def test_go_look_comes_down_before_the_last_row(monkeypatch, pos):
    """12-30 18:38 실제: 끝 줄 촬영 자리를 233 높이로 가려다 거절됨. 적재대 위는 높게, 먼 쪽은 촬영 높이로."""
    import paving_inspect.repair_lift_node as n
    monkeypatch.setattr(n, 'check_tcp', lambda robot, r: None)
    rb, view = Mover(pos), [618.42, -200.13, 170.16, 0.0, 180.0, 0.0]
    n.go_look(rb, R, V, view)
    p = [q for _, q in rb.log]
    assert rb.pos == view and all(k == 'movel' for k, _ in rb.log)
    assert all(q[2] <= 170.17 for q in p if q[0] > 600.0) and all(q[2] >= 170.0 for q in p)
    if pos[0] < 540.0:
        assert p[0][0] == p[1][0] == 540.0 and p[0][2] == 232.9 and p[1][2] == 170.16


# ---- 12-28 사용자: 빼낸 블록을 적재대 판의 빈 곳에 (plate_spot)
def test_reinstall_picks_up_turned_and_lays_straight_and_lets_go_at_once():
    turned = [131.15, 179.97, -49.0]
    cfg = copy.deepcopy(CFG)
    cfg['place']['stay'] = True

    class Stay(Robot):
        def probe_z(self, x, y, z0, z1, orient, p):
            if not p.get('stay'):
                return super().probe_z(x, y, z0, z1, orient, CFG['check'] if p == cfg['check'] else p)
            self.pos = [x, y, EXPECT - 0.4, *orient]         # 닿은 자리에 그대로
            return ProbeResult(True, EXPECT - 0.4, 'contact')
    r = Stay(stop=(None,))
    out = run_reinstall(r, Hand(r), PLAN, LIFTED, dict(SPOT, orient=turned, place='판'), -1.0, cfg, Log())
    assert out['where'] == 'gap'
    moves = [q[1] for q in r.log if q[0] == 'movel']
    assert all(p[5] == turned[2] for p in moves if p[:2] == LIFTED['place_xy'])
    assert all(p[5] == PLAN['orient'][2] for p in moves if p[:2] == PLAN['xy'])
    assert [q for q in r.log if q[0] == 'open'][-1][2] == pytest.approx(EXPECT - 0.4, abs=0.1)
    assert not [p for p in moves if p[:2] == PLAN['xy'] and abs(p[2] - EXPECT + 0.4) < 0.01]      # 다시 내려오지 않음


def test_carry_height_clears_the_stack():
    from paving_inspect.plate_spot import plate_cfg
    assert plate_cfg(CFG)['move']['travel_z'] == CFG['move']['travel_z']
    assert plate_cfg(CFG, 190.0)['move']['travel_z'] == 245.0 and CFG['move']['travel_z'] == 200.0


# ---- 12-29 사용자: 부분 보수에서는 윗면을 누르지 않고 카메라 높이로 잡고, 빠르게
class Quick(Robot):
    def __init__(self, cfg, **kw):
        super().__init__(**kw)
        self.cfg, self.speeds = cfg, []

    def probe_z(self, x, y, z0, z1, orient, p):
        if p != self.cfg['check']:
            return super().probe_z(x, y, z0, z1, orient, p)
        q = super().probe_z(x, y, z0, z1, orient, CFG['check'])
        if p.get('stay_free') and not q.ok:
            self.pos = [x, y, z1, *orient]                   # 안 막혔으면 내려간 자리에 그대로
        return q

    def movel(self, pose, vel, acc):
        self.speeds.append((round(self.pos[2]), round(pose[2]), vel))
        return super().movel(pose, vel, acc)


def lift_quick(stop=(None, None), touch=TOUCH_Z):
    from paving_inspect.repair_lift import quick
    cfg = quick(CFG)
    cfg['soft'] = dict(cfg['soft'], use=False)    # 무르게 물고 드는 것은 test_soft_lift.py 에서 봄 (이 가짜 로봇에는 순응이 없음)
    r = Quick(cfg, stop=stop, touch=touch)
    return r, run_lift(r, Hand(r), dict(PLAN, touch_expect_z=TOUCH_Z), cfg, INSP['probe'], Log(), sleep=lambda s: None)


def test_repair_grips_at_the_camera_height_without_pressing():
    r, out = lift_quick()
    kinds = [q for q in r.log if q[0] != 'movel']
    assert [q[0] for q in kinds] == ['close', 'open', 'check', 'close', 'check', 'open'] and out['done']           # 'probe' (윗면 누르기) 없음
    assert kinds[3][2] == pytest.approx(GRIP_Z, abs=0.1) and out['grip_z'] == pytest.approx(GRIP_Z) and 'touch_z' not in out
    i = next(k for k, q in enumerate(r.log) if q[0] == 'check')
    assert r.log[i + 1][0] == 'movel' and r.log[i + 1][1][2] == pytest.approx(GRIP_Z)                              # 다시 올라가지 않고 잡음


def test_repair_presses_only_when_the_fingers_were_blocked():
    r, out = lift_quick(stop=(GRIP_Z + 3.0, None, None), touch=TOUCH_Z + 2.0)
    assert [q[0] for q in r.log if q[0] != 'movel'] == ['close', 'open', 'check', 'close', 'probe', 'open', 'check', 'close', 'check', 'open']
    assert out['done'] and out['touch_z'] == TOUCH_Z + 2.0 and out['grip_z'] == pytest.approx(GRIP_Z + 2.0)
    side = [(a[1], b[1]) for a, b in zip(r.log, r.log[1:]) if a[0] == b[0] == 'movel' and a[1][:2] != b[1][:2]]
    assert all(min(a[2], b[2]) >= CFG['move']['travel_z'] - 0.01 for a, b in side)


def test_quick_leaves_other_programs_alone():
    from paving_inspect.repair_lift import quick, rise
    q = quick(CFG)
    assert q['touch']['skip'] and q['touch']['cam_offset_mm'] == CFG['touch']['cam_offset_mm'] and rise(q['move']) == (60, 60)
    assert 'skip' not in CFG['touch'] and 'stay_free' not in CFG['check'] and rise(CFG['move']) == (CFG['move']['slow_vel'], CFG['move']['slow_acc'])
    assert q['check']['probe_vel'] == CFG['check']['probe_vel']                                                      # 닿는 순간의 속도는 그대로
