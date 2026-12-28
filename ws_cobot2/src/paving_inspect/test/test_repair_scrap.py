"""가짜 로봇·그리퍼·힘으로 스크래퍼 시험의 계산과 순서 확인. 실제 로봇이 아니다."""
import copy
import math
import os
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from paving_common.fake_robot import FakeRobotIO
from paving_common.geometry import Workspace
from paving_inspect.depth_step_node import scene
from paving_inspect.repair_scrap import (ForceWatch, PushAbort, compare_push, level_plane, merge, run_push, straight_strokes, stroke_all, tool_pose,
                                         touch_cell, travel_z, under_blade, zero_from_camera)
from paving_inspect.repair_scrap import _room, badness, check_config, rate
from test_depth_step import CFG as DEPTH, INSP
from test_repair_lift import Log


def load(name):
    with open(os.path.join(os.path.dirname(__file__), '..', 'config', name), encoding='utf-8') as f:
        return yaml.safe_load(f)


CFG = load('repair_scrap.yaml')
SCFG = merge(CFG)
CELLS, FRAME, BLOCK = scene(INSP, 'upper', [], '1', DEPTH['layout'])
TOP = CFG['touch']['finger_z'] + CFG['blade']['tip_below_finger_mm']
TRAVEL = CFG['move']['travel_z']
ZERO = CFG['zero']['tcp_z']
PLAN = {'strokes': [{'tip_mm': -12.0, 'gravel_mm': -8.0, 'start_xy': [595.0, 152.0], 'end_xy': [642.0, 152.0]},
                    {'tip_mm': -13.0, 'gravel_mm': -11.0, 'start_xy': [654.0, 152.0], 'end_xy': [607.0, 152.0]}],
        'orient': [131.15, 179.97, 41.15], 'top_off_mm': CFG['zero']['camera_off_mm'],
        'touch_cell': 8, 'touch_dev_mm': 0.3, 'touch_xy': [575.0, 152.0], 'touch_orient': [131.15, 179.97, 41.0]}


# ---- 계산
def test_merge_keeps_the_scrape_config():
    cfg = load('repair_scrap.yaml')
    base, old = cfg['calc'], copy.deepcopy(cfg)
    out = merge(cfg)
    assert cfg == old
    assert out['gravel']['dig_mm'] == 3.6 and out['gap']['floor_below_mm'] == base['gap']['floor_below_mm'] and out['blade']['thick_mm'] == base['blade']['thick_mm']
    check_config(out)


@pytest.mark.parametrize('yaw', [-60.0, -20.0, 0.0, 20.0, 70.0])
def test_tool_pose_puts_the_blade_on_the_line(yaw):
    """TCP 자세를 행렬로 풀어 날끝을 다시 구하면 계획한 자리와 방향이다."""
    from scipy.spatial.transform import Rotation
    c = copy.deepcopy(CFG)
    c['blade']['side_mm'], c['pose']['orient_xy'] = [1.0, -2.5], [131.15, 180.0]
    (x, y), o = tool_pose((250.0, 40.0), yaw, FRAME, c)
    with np.testing.suppress_warnings() as w:
        w.filter(UserWarning)
        R = Rotation.from_euler('ZYZ', o, degrees=True).as_matrix()
    tip = np.array([x, y]) + (R @ [1.0, -2.5, 0.0])[:2] - c['pose']['offset_xy']
    assert np.allclose(tip, FRAME.to_base(250.0, 40.0), atol=0.02)
    along = np.subtract(FRAME.to_base(math.sin(math.radians(yaw)), math.cos(math.radians(yaw))), FRAME.to_base(0, 0))
    assert abs(np.dot(R[:2, 0], along)) == pytest.approx(1.0, abs=1e-3) and R[2, 2] == pytest.approx(-1.0)


def test_level_plane_keeps_the_height_at_the_block():
    T = np.eye(4)
    ref = level_plane([0.03, 0.05, 20.0], (570.0, 150.0), T, DEPTH['level'])
    assert ref[0] * 570 + ref[1] * 150 + ref[2] == pytest.approx(0.03 * 570 + 0.05 * 150 + 20)
    assert list(ref[:2]) == list(DEPTH['level']['seen_slope'])


def test_touch_cell_is_near_and_even():
    dev = {i: 0.5 for i in range(1, 13)} | {7: 3.0, 8: -0.1, 9: 0.6}
    res = {'cells': [{'cell_id': i, 'status': 'OK' if i < 10 else 'MISSING', 'dev_mm': dev[i]} for i in range(1, 13)]}
    c, h, yaw = touch_cell(CELLS, res, [10, 11, 12], BLOCK, CFG)
    assert (c.cell_id, h, yaw) == (8, -0.1, 0.0)
    for q in res['cells']:
        q['dev_mm'] = 5.0
    with pytest.raises(PushAbort):
        touch_cell(CELLS, res, [10, 11, 12], BLOCK, CFG)


def test_under_blade():
    bed = np.full((38, 40), -15.0)
    bed[30:, :5] = -10.0
    assert under_blade(bed, (68.0, 40.0), 0.0, SCFG['blade']) == -10.0
    assert under_blade(bed, (30.0, 40.0), 0.0, SCFG['blade']) == -15.0


def mound():
    """12-24 20:34 실물처럼 이웃 블록 쪽에 둔덕이 있고 그 앞이 파인 바닥."""
    z = np.full((36, 40), -16.0)
    z[2:10, :24] += 6.0
    z[12:24, 8:] -= 2.0
    return z


def test_strokes_are_straight_and_stay_inside():
    bed, size = mound(), (72.0, 80.0)
    got, v, seen = straight_strokes(bed, size, SCFG, CFG['straight'])
    ru, rv = _room(size, 0.0, SCFG['blade'])
    assert 1 <= len(got) <= CFG['straight']['strokes_max'] and v == 40.0 and rv >= 0
    for a, b, tip in got:
        assert max(abs(a - 36), abs(b - 36)) <= ru + 1e-6 and abs(a - b) >= CFG['straight']['min_move_mm']
        assert CFG['straight']['tips_mm'][1] <= tip <= CFG['straight']['tips_mm'][0]
    assert len(seen) == len(got) + 1 and seen[-1].sum() == pytest.approx(bed.sum(), abs=1.0)
    assert badness(rate(seen[-1]), SCFG['accept']) < 0.6 * badness(rate(bed), SCFG['accept'])


def test_flat_bed_needs_no_stroke_and_narrow_gap_stops():
    assert straight_strokes(np.full((36, 40), -15.8), (72.0, 80.0), SCFG, CFG['straight'])[0] == []
    with pytest.raises(PushAbort, match='세워서'):
        straight_strokes(np.full((36, 38), -15.8), (72.0, 76.0), SCFG, CFG['straight'])


def test_compare():
    bed = mound()
    flat = np.full_like(bed, bed.mean())
    c = compare_push(bed, flat, flat + 0.5, SCFG)
    assert c['accepted'] and c['error_expected_mm'] == 0.5 and c['error_unchanged_mm'] > 1 and abs(c['volume_change_ml']) < 0.1


def test_zero_follows_the_block_tops():
    assert zero_from_camera(PLAN, CFG) == pytest.approx(ZERO)
    assert zero_from_camera(dict(PLAN, top_off_mm=PLAN['top_off_mm'] - 1.0), CFG) == pytest.approx(ZERO - 1.0)
    with pytest.raises(PushAbort, match='touch'):
        zero_from_camera(dict(PLAN, top_off_mm=PLAN['top_off_mm'] - 3.0), CFG)


# ---- 동작
class Hand:
    def __init__(self, log, held=19.6):
        self.log, self.held = log, held

    def open(self, w):
        self.log.append(('open', w))
        return w

    def close(self):
        self.log.append(('close',))
        return self.held


class Watch:
    """fail: {동작 이름의 앞부분: 힘}"""

    def __init__(self, robot, fail=None):
        self.robot, self.fail, self.peak = robot, fail or {}, 0.0

    def rest(self):
        return np.zeros(3)

    def move(self, pose, vel, rest, limit, what):
        assert self.robot.ws.check(pose) is None
        self.robot.log.append(('watch', what, tuple(round(q, 2) for q in pose), limit))
        self.peak = next((f for k, f in self.fail.items() if what.startswith(k)), 3.0)
        if self.peak > limit:
            here = self.robot.pos
            self.robot.pos = [(a + b) / 2 for a, b in zip(here[:3], pose[:3])] + list(pose[3:])
            raise PushAbort(f'{what}: 힘이 {self.peak} N 변함', holding=True)
        self.robot.pos = list(pose)
        return self.peak


def go(dry=False, fail=None, held=19.6, top=TOP + 1.0, touch=False, plan=PLAN):
    ws = Workspace(**{k: tuple(v) if isinstance(v, list) else v for k, v in INSP['workspace'].items()})
    robot = FakeRobotIO(ws, lambda x, y: top)
    robot.pos = [540.0, 72.0, 170.0, 0.0, 180.0, 0.0]
    out = {}
    try:
        run_push(robot, Hand(robot.log, held), Watch(robot, fail), plan, CFG, Log(), dry, touch, sleep=lambda s: None, out=out)
    except PushAbort as e:
        return robot, out, e
    return robot, out, None


def sideways_low(log):
    """날끝이 블록 윗면보다 낮거나 스크래퍼가 받침 높이일 때 옆으로 움직인 이동들."""
    pos, bad = None, []
    for q in log:
        p = q[1] if q[0] == 'movel' else q[2] if q[0] == 'watch' else None
        if p is None:
            continue
        if pos and math.dist(pos[:2], p[:2]) > 0.5 and min(pos[2], p[2]) < TRAVEL - 60:
            bad.append(q)
        pos = p
    return bad


def reach(p):
    return math.sqrt(p[0] ** 2 + p[1] ** 2 + (p[2] + 228 + 121 - 134.5) ** 2)


def test_travel_height_stays_within_reach():
    m = CFG['move']
    assert travel_z(573.4, -222.3, m) == m['travel_z'] and travel_z(595.0, 152.7, m) == m['travel_z']
    z = travel_z(654.2, 152.7, m)                             # 12-24 20:44 에 거부된 자리
    assert reach((654.2, 152.7, 182.0)) > 779 and reach((654.2, 152.7, z)) == pytest.approx(m['reach_mm']) and z > ZERO + 45
    with pytest.raises(PushAbort, match='멂'):
        travel_z(760.0, 100.0, m)
    robot, _, e = go(plan=dict(PLAN, strokes=[dict(PLAN['strokes'][0], end_xy=[760.0, 100.0])]))
    assert '멂' in str(e) and not robot.log                    # 집기 전에 멈춤


@pytest.mark.parametrize('dry,fail', [(True, None), (False, None), (False, {'2번째 자갈 위까지': 9.0}), (False, {'2번째 자갈 속으로': 31.0})])
def test_every_move_is_within_reach(dry, fail):
    robot, _, _ = go(dry=dry, fail=fail, plan=dict(PLAN, strokes=PLAN['strokes'][::-1] if dry or not fail else PLAN['strokes']))
    assert max(reach(q[1] if q[0] == 'movel' else q[2]) for q in robot.log if q[0] in ('movel', 'watch')) <= CFG['move']['reach_mm'] + 0.1


def names(log):
    got = [q[0] if q[0] in ('open', 'close', 'probe') else q[1] if q[0] == 'watch' else '' for q in log]
    return [n for n in got if n]


@pytest.mark.parametrize('touch,zero', [(False, ZERO), (True, TOP + 1.0 - 0.3)])
def test_dry_run_never_goes_below_the_block_tops(touch, zero):
    robot, out, e = go(dry=True, touch=touch)
    assert e is None and not out['pushed'] and out['zero_z'] == pytest.approx(zero, abs=0.01)
    low = [q[1] for q in robot.log if q[0] == 'movel' and q[1][1] > 0 and q[1][2] < TRAVEL - 60]
    assert [q[0] for q in low] == [654.0, 595.0]              # 양 끝을 모두 보여 준다
    assert all(q[2] == pytest.approx(zero + CFG['move']['hover_mm']) for q in low)
    assert not [n for n in names(robot.log) if '밀기' in n] and ('probe' in names(robot.log)) == touch
    assert len(sideways_low(robot.log)) == 1                 # 떠서 지나가는 한 번뿐


def test_push_order_and_heights():
    robot, out, e = go()
    assert e is None and out['pushed'] == 2
    moves = {q[1]: q for q in robot.log if q[0] == 'watch'}
    assert moves['1번째 자갈 위까지 내리기'][2][2] == pytest.approx(ZERO - 6.0) and moves['1번째 자갈 위까지 내리기'][3] == 8.0
    assert moves['2번째 밀기'][2][:3] == pytest.approx((607.0, 152.0, ZERO - 13.0), abs=0.02)
    low = sideways_low(robot.log)                             # 밀기 두 번과, 그 사이 블록보다 10 mm 위로 옮기는 한 번
    assert [q[1] if q[0] == 'watch' else round(q[1][2] - ZERO) for q in low] == ['1번째 밀기', 10, '2번째 밀기']
    steps = [f'{k}번째 {n}' for k in (1, 2) for n in ('자갈 위까지 내리기', '자갈 속으로 내리기', '밀기')]
    assert names(robot.log) == ['open', '스크래퍼 받침으로', 'close', *steps, '스크래퍼 꽂기', 'open']
    assert robot.pos[2] == TRAVEL and [len(q) for q in out['force_n']] == [3, 3]


@pytest.mark.parametrize('k', [1, 2])
@pytest.mark.parametrize('stage,force', [('자갈 위까지', 9.0), ('자갈 속으로', 31.0), ('밀기', 31.0)])
def test_blocked_push_goes_straight_up_and_returns_the_scraper(k, stage, force):
    robot, out, e = go(fail={f'{k}번째 {stage}': force})
    assert e is not None and not e.holding and out['pushed'] == k - 1 and max(out['force_n'][-1].values()) == force
    i = max(n for n, q in enumerate(robot.log) if q[0] == 'watch' and q[1].startswith(f'{k}번째 {stage}'))
    up, s = robot.log[i + 1], PLAN['strokes'][k - 1]
    assert up[0] == 'movel' and up[1][2] > ZERO               # 바로 위로
    assert robot.log[-3][0] == 'open' and robot.pos[2] == TRAVEL
    stopped = (s['start_xy'][0] + s['end_xy'][0]) / 2 if stage == '밀기' else s['start_xy'][0]
    assert up[1][:2] == pytest.approx((stopped, 152.0))        # 멈춘 자리에서 옆으로 가지 않음


def test_wrong_grip_or_wrong_height_does_not_push():
    robot, out, e = go(held=5.0)
    assert '잡지 못함' in str(e) and not e.holding and not out['pushed']
    robot, out, e = go(top=TOP + 7.0, touch=True)
    assert '높이가 이상함' in str(e) and not e.holding and not out['pushed'] and robot.log[-3][0] == 'open'
    robot, out, e = go(plan=dict(PLAN, top_off_mm=5.0))        # 기억한 높이를 못 믿으면 스크래퍼도 집지 않음
    assert e is not None and not robot.log


def test_failed_return_keeps_holding():
    robot, _, e = go(fail={'스크래퍼 꽂기': 31.0})
    assert e.holding and robot.log[-1][0] == 'watch'          # 그 뒤로 움직이거나 그리퍼를 열지 않음


# ---- 힘을 보며 움직이기
class Dr:
    """amovel 뒤 부를 때마다 10 % 씩 가는 로봇. 끝에서 힘 f."""
    DR_BASE, DR_MV_MOD_ABS = 0, 0

    def __init__(self, force, ret=0, stuck=False):
        self.f, self.ret, self.stuck, self.k, self.goal, self.at, self.stopped = force, ret, stuck, 0, None, [0.0, 0.0, 100.0, 0, 180, 0], False

    def get_tool_force(self, ref):
        return [0.0, 0.0, self.f if self.k > 5 else 1.0, 0, 0, 0]

    def amovel(self, pose, **kw):
        self.start, self.goal = list(self.at), list(pose)
        return self.ret

    def check_motion(self):
        if self.stuck:
            return 0
        self.k = min(self.k + 1, 10)
        self.at = [a + (b - a) * self.k / 10 for a, b in zip(self.start, self.goal)]
        return 0 if self.k == 10 else 2


def watch(dr, monkeypatch):
    monkeypatch.setattr('paving_inspect.repair_scrap.time.sleep', lambda s: None)
    r = SimpleNamespace(dr=dr, ws=SimpleNamespace(check=lambda p: None), log=Log(), posx=lambda *p: p, current_pos=lambda: list(dr.at))
    r._move_stop = lambda: setattr(dr, 'stopped', True)
    return ForceWatch(r)


GOAL = [0.0, 0.0, 80.0, 0, 180, 0]


def test_watch_reaches_the_goal(monkeypatch):
    dr = Dr(6.0)
    assert watch(dr, monkeypatch).move(GOAL, 10, np.array([0, 0, 1.0]), 8.0, '시험') == pytest.approx(5.0)
    assert dr.at[2] == 80.0 and not dr.stopped


def test_watch_stops(monkeypatch):
    dr = Dr(20.0)
    with pytest.raises(PushAbort, match='힘이 19.0 N'):
        watch(dr, monkeypatch).move(GOAL, 10, np.array([0, 0, 1.0]), 8.0, '시험')
    assert dr.stopped and 80 < dr.at[2] < 100
    for bad in (Dr(1.0, ret=-1), Dr(1.0, stuck=True)):
        with pytest.raises(PushAbort):
            watch(bad, monkeypatch).move(GOAL, 10, np.array([0, 0, 1.0]), 8.0, '시험')


def test_peak_force_is_recorded_when_blocked():
    ws = Workspace(**{k: tuple(v) if isinstance(v, list) else v for k, v in INSP['workspace'].items()})
    robot, out = FakeRobotIO(ws, lambda x, y: TOP), {'pushed': 0}
    with pytest.raises(PushAbort):
        stroke_all(robot, Watch(robot, {'1번째 밀기': 42.0}), PLAN, TOP, CFG, Log(), out)
    assert out['force_n'][0]['밀기'] == 42.0 and out['pushed'] == 0
