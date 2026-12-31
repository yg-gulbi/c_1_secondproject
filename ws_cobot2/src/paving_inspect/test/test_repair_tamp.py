"""가짜 로봇·그리퍼·힘으로 다짐판 시험의 계산과 순서 확인. 실제 로봇이 아니다."""
import math

import numpy as np
import pytest

from paving_common.fake_robot import FakeRobotIO
from paving_common.geometry import Workspace
from paving_inspect.repair_scrap import Gap, PushAbort
from paving_inspect.repair_tamp import plan_line, plan_tamp, result_lines, run_tamp, tamp_result, why_not, x_range
from paving_inspect.repair_tamp import setup as plate_setup
from test_depth_step import INSP
from test_repair_lift import Log
from test_repair_scrap import CFG as PUSH
from test_repair_scrap import FRAME, Hand, Watch, load

CFG, FLAT = load('repair_tamp.yaml'), load('tamp_flat.yaml')
ZERO, RACK, UP = CFG['zero']['tcp_z'], FLAT['tamper']['rack_pose'], CFG['plate']['grip_up_mm']


def view(**more):
    bed = np.full((37, 40), -15.8)
    bed[4:9, 4:9] = -13.0
    return {'bed': bed, 'gap': Gap(224.0, 299.0, 0.0, 80.0), 'short': False, 'short_mm': 0.0, 'mean_off_mm': -0.3, 'top_off_mm': CFG['zero']['camera_off_mm'],
            'before': {'flat_mm': 1.5, 'high_mm': 3.3, 'low_mm': 1.8}, **more}


Y = FLAT['areas']['upper']['y']
PLAN = plan_tamp(view(), FRAME, CFG, [0.0, 0.0], Y)


LONG = plan_tamp(view(gap=Gap(200.0, 300.0, 0.0, 80.0)), FRAME, CFG, [0.0, 0.0], Y)          # 세로 칸 옆 가로 묶음까지 뺀 자리 (약 100)


def go(heights=(-14.0, -15.0), dry=False, held=19.6, fail=None, force=20.0, plan=PLAN):
    """heights: 판이 닿는 높이 (전, 후). None 이면 안 닿음."""
    ws = Workspace(**{k: tuple(v) if isinstance(v, list) else v for k, v in INSP['workspace'].items()})
    seq = list(heights)

    def surface(x, y):
        h = seq.pop(0)
        return None if h is None else ZERO + h
    robot = FakeRobotIO(ws, surface, tap_force=force)
    robot.pos = [540.0, 72.0, 170.0, 0.0, 180.0, 0.0]
    out = {}
    try:
        run_tamp(robot, Hand(robot.log, held), Watch(robot, fail), plan, CFG, PUSH, FLAT, Log(), dry, sleep=lambda s: None, out=out)
    except PushAbort as e:
        return robot, out, e
    return robot, out, None


def names(robot):
    return [q[0] for q in robot.log if q[0] in ('open', 'close', 'probe', 'tap')]


def test_config_matches_the_flat_tamper():
    """tamp_flat 이 1차 실물에서 바닥에 닿은 TCP 높이(bed_z + plate_offset_mm)와 같은 곳을 바닥으로 본다.
    12-28 실물: plate_offset_mm 를 TCP 에서 판 바닥까지로 잘못 써서 판이 38 mm 떠 있었다."""
    seat = load('repair_scrap.yaml')['calc']['bed']['seat_mm']
    assert ZERO - seat == pytest.approx(FLAT['bed_z'] + FLAT['tamper']['plate_offset_mm'], abs=2.0)
    assert CFG['travel_z'] == pytest.approx(FLAT['travel_z'] + FLAT['tamper']['return_extra_mm'] + FLAT['tamper']['plate_offset_mm'], abs=0.5)
    assert CFG['plate']['near_mm'] == FLAT['tamper']['approach_dz_mm'] and CFG['plate']['release_up_mm'] == FLAT['tamper']['place_clear_mm']


def test_only_the_rack_part_uses_the_plate_speed():
    m = plate_setup(CFG, PUSH, FLAT)['move']
    assert m['slow_vel'] == FLAT['tamper']['grip_vel'] and m['vel'] == PUSH['move']['vel'] <= FLAT['tamper']['carry_vel']
    assert m['dig_vel'] == PUSH['move']['dig_vel'] and PUSH['move']['slow_vel'] == 10


def test_plate_goes_to_the_middle_of_the_gap():
    x = FRAME.to_base(261.5, 40.0)[0]
    assert PLAN['xy'] == [pytest.approx(x, abs=0.01), Y]
    assert plan_tamp(view(), FRAME, CFG, [0.0, 0.0], Y, [-1.0, 0.5])['xy'] == [pytest.approx(x - 1, abs=0.01), Y + 0.5]
    assert PLAN['room_mm'] == [2.5, 2.0] and PLAN['bed_top_mm'] == -13.0
    with pytest.raises(PushAbort, match='좁음'):
        plan_tamp(view(gap=Gap(224.0, 295.0, 0.0, 80.0)), FRAME, CFG, [0.0, 0.0], Y)


def test_row_end_is_pulled_away_from_the_wall():
    """12-28 10:36 실물: 카메라로 본 가운데 X 626.1 에 대서 판 끝(661.1)이 줄 끝 경계석에 얹혀 -11 에서 닿았다.
    1차에서 로봇으로 잰 벽은 659.4, 실제는 약 2 mm 안쪽이라 1차는 판 가운데를 621.4 까지만 보냈다."""
    lo, hi = x_range(FLAT)
    assert (lo, hi) == (392.6, pytest.approx(621.4))
    u = 626.1 - FRAME.origin_xy[0]
    p = plan_tamp(view(gap=Gap(u - 37.5, u + 37.5, 0.0, 80.0)), FRAME, CFG, [0.0, 0.0], Y, (0.0, 0.0), (lo, hi))
    assert p['xy'][0] == pytest.approx(621.4) and p['pulled_mm'] == pytest.approx(-4.7, abs=0.01) and p['xy'][0] + 35 <= 659.4 - 3
    assert p['side_x_mm'] == [pytest.approx(-2.2, abs=0.01), pytest.approx(7.2, abs=0.01)] and '당김' in plan_line(p)
    assert plan_tamp(view(gap=Gap(u - 37.5, u + 37.5, 0.0, 80.0)), FRAME, CFG, [0.0, 0.0], Y, (-1.0, 0.0), (lo, hi))['xy'][0] == pytest.approx(620.4)
    assert 'pulled_mm' in PLAN and PLAN['pulled_mm'] == 0.0


def test_camera_width_does_not_move_the_plate_sideways():
    """12-28 실물: 같은 자리의 폭이 80 과 78 로 보였다."""
    p = plan_tamp(view(gap=Gap(224.0, 299.0, 0.0, 78.0)), FRAME, CFG, [0.0, 0.0], Y)
    assert p['xy'][1] == Y and p['room_mm'][1] == 2.0 and p['seen_y'] == pytest.approx(PLAN['seen_y'] - 1.0)
    with pytest.raises(PushAbort, match='옮겨졌는지'):
        plan_tamp(view(), FRAME, CFG, [0.0, 4.0], Y)


def test_long_gap_gets_the_plate_at_two_spots():
    """12-28: 세로 칸 옆 가로 묶음까지 뺀 자리는 약 100 mm. 가운데 한 번이면 양 끝 15 mm 를 못 다짐.
    세로 3장(73.4)과 가로 3장(75)은 지금처럼 가운데 한 번."""
    xs = [FRAME.to_base(u, 40.0)[0] for u in (236.0, 264.0)]
    assert [s[0] for s in LONG['spots']] == [pytest.approx(x, abs=0.01) for x in xs] and LONG['xy'] == LONG['spots'][0]
    assert all(s[1] == Y for s in LONG['spots']) and '2자리' in plan_line(LONG) and LONG['side_x_mm'] == [1.0, 1.0]
    three = plan_tamp(view(gap=Gap(224.0, 297.4, 0.0, 80.0)), FRAME, CFG, [0.0, 0.0], Y)
    assert len(three['spots']) == 1 and three['room_mm'][0] == 1.7 and len(PLAN['spots']) == 1
    assert len(plan_tamp(view(gap=Gap(150.0, 300.0, 0.0, 80.0)), FRAME, CFG, [0.0, 0.0], Y)['spots']) == 3


def test_two_spots_order_and_result():
    robot, out, e = go(heights=(-14.0, -15.0, -14.5, -16.5), plan=LONG)
    assert e is None and names(robot) == ['open', 'close', 'probe', 'tap', 'probe', 'probe', 'tap', 'probe', 'open']
    assert [s['plate_settle_mm'] for s in out['spots']] == [1.0, 2.0] and out['plate_settle_mm'] == 1.5
    assert out['taps'] == 2 * FLAT['tap']['count'] and out['plate_before_mm'] == pytest.approx(-14.25)
    probes = [q for q in robot.log if q[0] == 'probe']
    assert [round(q[1], 1) for q in probes] == [round(s[0], 1) for s in LONG['spots'] for _ in (0, 1)]
    robot, out, e = go(dry=True, plan=LONG)
    assert e is None and names(robot) == ['open', 'close', 'open']


def test_when_not_to_tamp():
    j = PUSH['judge']
    assert why_not(view(), j) is None
    assert '짧음' in why_not(view(short=True, short_mm=11.0), j) and '자갈' in why_not(view(mean_off_mm=-3.0), j)
    assert 'high_mm' in why_not(view(before={'flat_mm': 1.5, 'high_mm': 5.0, 'low_mm': 1.0}), j)


def test_order_and_result():
    robot, out, e = go()
    assert e is None and names(robot) == ['open', 'close', 'probe', 'tap', 'probe', 'open']
    assert out['plate_before_mm'] == -14.0 and out['plate_settle_mm'] == 1.0 and out['taps'] == FLAT['tap']['count']
    docked = [q for q in robot.log if q[0] == 'watch']
    assert len(docked) == 2 and docked[0][2][:2] == tuple(RACK[:2]) and docked[1][2][:2] == tuple(FLAT['tamper']['put_pose'][:2])
    assert docked[0][2][2] == pytest.approx(RACK[2] + UP) and docked[1][2][2] == pytest.approx(FLAT['tamper']['put_pose'][2])
    assert 1.0 <= UP <= 2.0


def test_never_moves_sideways_low():
    for kw in ({}, {'dry': True}, {'heights': (-4.0,)}, {'force': 90.0}, {'held': 3.0}, {'plan': LONG, 'heights': (-14.0, -15.0, -14.5, -15.5)}, {'plan': LONG, 'dry': True}):
        robot, _, _ = go(**kw)
        pos = None
        for q in robot.log:
            p = q[1] if q[0] == 'movel' else q[2] if q[0] == 'watch' else None
            if p is None:
                continue
            if pos and math.dist(pos[:2], p[:2]) > 0.5:
                assert min(pos[2], p[2]) >= 169.0                         # 처음 자리 170 도 포함
            pos = p


def test_dry_run_only_hovers():
    robot, out, e = go(dry=True)
    assert e is None and names(robot) == ['open', 'close', 'open'] and 'taps' not in out
    assert min(q[1][2] for q in robot.log if q[0] == 'movel' and math.dist(q[1][:2], PLAN['xy']) < 1) == pytest.approx(ZERO + CFG['hover_mm'])


@pytest.mark.parametrize('h, word', [(0.0, '걸린'), (-5.0, '걸린'), (-8.0, '걸린'), (None, '닿지 않음'), (-30.0, '닿지 않음')])
def test_no_tapping_when_the_plate_is_stuck_or_misses(h, word):
    robot, out, e = go(heights=(h,))
    assert word in str(e) and not e.holding and 'tap' not in names(robot) and names(robot)[-1] == 'open'


def test_end_wall_is_caught_even_next_to_high_gravel():
    p = dict(PLAN, bed_top_mm=-11.0)
    assert p['bed_top_mm'] + CFG['snag_mm'] > -8.5 > CFG['wall_mm']
    robot, _, e = go(heights=(-8.5,), plan=p)
    assert '걸린' in str(e) and 'tap' not in names(robot)


def test_too_much_force_returns_the_plate():
    robot, out, e = go(force=90.0)
    assert 'abort_force' in str(e) and not e.holding and names(robot)[-1] == 'open'


def test_missing_plate_and_blocked_rack():
    robot, _, e = go(held=3.0)
    assert '다짐판: 잡지 못함' in str(e) and not e.holding and 'probe' not in names(robot)
    robot, _, e = go(fail={'다짐판 꽂기': 50.0})
    assert e.holding and names(robot)[-1] != 'open'


def test_robot_stop_keeps_the_plate(monkeypatch):
    import paving_inspect.repair_tamp as M
    from paving_common.robot_io import TapResult
    monkeypatch.setattr(M, 'tap_plate', lambda *a: TapResult(False, 2, 50.0, 'move_fail(tap 2)'))
    robot, _, e = go()
    assert e.holding and names(robot)[-1] == 'probe'


def test_changed_block_height_stops_before_picking():
    robot = FakeRobotIO(None, None)
    with pytest.raises(PushAbort, match='달라짐'):
        run_tamp(robot, Hand(robot.log), None, dict(PLAN, top_off_mm=4.0), CFG, PUSH, FLAT, Log())
    assert not robot.log


def test_result():
    b = view()
    a = view(same=b['bed'] - 1.0, mean_off_mm=-1.3)
    r = tamp_result(b, a, {'flat_mm': 0.8, 'high_mm': 1.0, 'low_mm': 1.0}, 1.1)
    assert r['camera_settle_mm'] == 1.0 and '-1.3' in result_lines(r)[-1]


def test_repair_tap_raises_only_the_limit_and_keeps_the_first_project_values():
    from paving_inspect.repair_tamp import tap_cfg
    t, f = tap_cfg(CFG, FLAT), FLAT['tap']
    assert t['max_force_n'] == 60.0 and f['max_force_n'] == 45.0
    assert {k: v for k, v in t.items() if k != 'max_force_n'} == {k: v for k, v in f.items() if k != 'max_force_n'}


def test_last_row_is_tapped_softly():
    """12-30 18:52 실제: X 620 에서 깊이 3 mm, 40 N 에 안전 정지. ② 전체 다짐은 1.5 mm 로 같은 자리를 다짐."""
    from paving_inspect.repair_tamp import tap_cfg
    near, far = tap_cfg(CFG, FLAT, 543.0), tap_cfg(CFG, FLAT, 619.58)
    assert near == tap_cfg(CFG, FLAT) and near['depth_mm'] == 3.0
    assert far['depth_mm'] == 1.5 and far['abort_force_n'] == 30.0 and far['count'] == near['count'] and far['stiffness'] == near['stiffness']


def test_bed_middle_is_measured_from_the_curbs():
    """12-28 16:38 실제: 블록이 +Y 경계석에 붙어 있어 짐작한 가운데가 치우침 -> 멀쩡한 인도를 옮겨졌다고 보고 멈춤. 경계석을 직접 재면 통과, 정말 옮겨졌으면 그대로 멈춤."""
    from paving_inspect.repair_tamp import curb_mid
    gap = PLAN and view()['gap']
    x, y = FRAME.to_base((gap.u0 + gap.u1) / 2, (gap.v0 + gap.v1) / 2)
    K, T = np.array([[900., 0, 320], [0, 900., 240], [0, 0, 1]]), np.eye(4)
    T[:3, :3], T[:3, 3] = np.diag([1., -1., -1.]), (x, y, 375.0)      # 바로 위에서 아래를 봄
    v, _ = np.mgrid[0:480, 0:640]

    def shot(off, wide=80.0):
        by = -(v - 240) / 900 * 350                                 # 인도 가운데에서 폭 방향 거리 (바닥 높이에서)
        z = np.where(abs(by - off) > wide / 2, 344.0, 353.0)
        return [z.astype(np.uint16)] * 3, K, T
    for off in (-3.0, 0.0, 3.0):
        assert curb_mid(*shot(off), FRAME, gap) == pytest.approx(y + off, abs=1.2)
    assert curb_mid(*shot(0.0, 60.0), FRAME, gap) is None           # 폭이 이상하면 안 씀 -> 전처럼 계산한 가운데로 확인
    with pytest.raises(PushAbort, match='옮겨졌는지'):
        plan_tamp(view(), FRAME, CFG, [0.0, 3.0], Y)
    assert plan_tamp(view(), FRAME, CFG, [0.0, 3.0], Y, mid_y=Y - 3.0)['xy'][1] == Y
    with pytest.raises(PushAbort, match='옮겨졌는지'):
        plan_tamp(view(), FRAME, CFG, [0.0, 0.0], Y, mid_y=Y + 4.0)
