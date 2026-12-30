"""기운 블록 알아보기와, 깊이 박힌 블록을 기울인 손가락으로 밀기 (12-29)."""
import math

import numpy as np
import pytest

from paving_inspect.repair_lean import lean, section
from paving_inspect.repair_lift import LiftAbort, quick, run_lift, run_reinstall
from paving_inspect.repair_pry import lean_tool, plan_pry, run_pry
from paving_inspect.repair_scrap import PushAbort
from paving_inspect.rg2 import tip_rise
from test_repair_lift import CFG, INSP, Hand, Log, Robot

Q = quick(CFG)
Q['soft'] = dict(Q['soft'], use=False)    # 무르게 물고 드는 것은 test_soft_lift.py 에서 봄 (이 가짜 로봇에는 순응이 없음)


def ground(deg, mid=0.0, u=12.0, bump=None):
    us = np.arange(-24, 49) + 0.5
    h = section(us - u, deg, 24.5, 15.0) + mid
    z = np.tile(np.where(np.isfinite(h), h, -8.0)[:, None], (1, 63)) + np.random.default_rng(0).normal(0, 0.3, (73, 63))
    if bump:
        z[:, :30] += bump
    return z


@pytest.mark.parametrize('deg', [-38, -20, 12, 30])
def test_leaning_block_is_recognised(deg):
    r = lean(ground(deg), -24, 24.5, 15.0)
    assert abs(r['deg'] - deg) <= 3 and abs(r['u'] - 12) <= 1.5 and abs(r['mid']) <= 1.0


def test_other_things_are_not_a_leaning_block():
    assert lean(ground(30, bump=6.0), -24, 24.5, 15.0) is None                  # 폭 방향으로 높이가 다름 (다른 쪽으로 누움, 손)
    wide = np.zeros((73, 63))
    wide[10:60] = 12.0                                                          # 블록보다 넓은 평평한 물건
    assert lean(wide, -24, 24.5, 15.0) is None
    # 한계: 크기가 블록 한 장과 같은 둥근 물건은 구별하지 못한다 (실제 블록도 0.7~0.9 mm 어긋나게 찍힘)
    assert lean(np.full((73, 63), np.nan), -24, 24.5, 15.0) is None


def rot(o):
    a, b, c = (math.radians(q) for q in o)
    z = lambda q: np.array([[math.cos(q), -math.sin(q), 0], [math.sin(q), math.cos(q), 0], [0, 0, 1]])
    return z(a) @ np.array([[math.cos(b), 0, math.sin(b)], [0, 1, 0], [-math.sin(b), 0, math.cos(b)]]) @ z(c)


O = [131.15, 179.97, -138.65]
SHALLOW = {'kind': 'V', 'cells': [1], 'xy': [370.0, -124.0], 'touch_cell': 1, 'touch_xy': [370.0, -124.0], 'dev_mm': {1: -4.0}, 'touch_expect_z': 35.0,
           'tip_mm': -5.5, 'bite_mm': 1.5, 'tcp_from_touch_mm': -1.5 - tip_rise(74.5), 'orient': O, 'shallow': True,
           'sides': {'안쪽(도로)': {'tip_above_mm': -5.5}, '바깥쪽': {'tip_above_mm': -5.6}}}


@pytest.mark.parametrize('name,s', [('안쪽(도로)', -1), ('바깥쪽', 1)])
def test_pry_finger_stands_on_the_curb_side_and_clears_it(name, s):
    p = plan_pry(SHALLOW, name, Q)
    turn = rot(p['orient']) @ rot(O).T
    r = tip_rise(85.0)
    tcp = np.array([*p['xy'], p['z']])
    inner, outer, other = (tcp + turn @ np.array([0, s * a, r]) for a in (42.5, 55.0, -42.5))
    top = 35.0 + 4.0                                          # 이웃 블록 윗면의 TCP Z (dev -4)
    assert inner[1] == pytest.approx(-124.0 + s * (37.25 + 1.5), abs=0.1)
    curb = SHALLOW['sides'][name]['tip_above_mm'] - 1.0
    assert outer[2] == pytest.approx(top + curb + 0.5, abs=0.05) and inner[2] < 35.0      # 경계석 위, 블록 윗면보다 아래
    assert other[2] > inner[2] + 4 and p['push_y'] * s < 0
    assert abs(p['orient'][2] - O[2]) <= 180


def test_pry_is_refused_when_the_block_is_as_low_as_the_curb():
    low = dict(SHALLOW, dev_mm={1: -6.5})
    assert plan_pry(low, '바깥쪽', Q) is None and plan_pry(dict(SHALLOW, kind='H'), '바깥쪽', Q) is None


def test_lean_tool_zero_is_the_same_pose():
    assert np.allclose(rot(lean_tool(O, 0.0)), rot(O))


class Force:
    """push_n, raise_n 한계에 닿으면 멈춘다."""

    def __init__(self, robot, hits):
        self.robot, self.hits, self.peak, self.moves = robot, list(hits), 0.0, []

    def rest(self):
        return 0

    def move(self, pose, vel, rest, limit, what):
        self.moves.append(pose)
        hit = self.hits.pop(0)
        self.peak = limit + 1 if hit else 1.0
        self.robot.pos = [*pose[:1], pose[1] - (1.0 if hit else 0.0), *pose[2:]]
        if hit:
            raise PushAbort(what)


class Pry(Robot):
    def probe_z(self, x, y, z0, z1, orient, p):
        return super().probe_z(x, y, z0, z1, orient, CFG['check'])


@pytest.mark.parametrize('hits,want', [((True, False), (True, False)), ((True, True), (True, True)), ((False,), (False, None))])
def test_run_pry_pushes_then_raises_and_leaves(hits, want):
    r = Pry()
    p = plan_pry(SHALLOW, '바깥쪽', Q)
    f = Force(r, hits)
    out = run_pry(r, Hand(r), f, p, Q, Log())
    assert (out['touched'], out.get('stuck')) == want and len(f.moves) == len(hits)
    assert r.pos[2] == Q['move']['travel_z'] and r.pos[1] == pytest.approx(p['xy'][1])      # 블록에서 떨어진 뒤 위로
    if len(hits) == 2:
        assert f.moves[1][2] == pytest.approx(p['z'] + 8.0)


def test_run_pry_blocked_way_down():
    r = Pry(stop=(30.0, None))
    f = Force(r, ())
    with pytest.raises(LiftAbort, match='막힘'):
        run_pry(r, Hand(r), f, plan_pry(SHALLOW, '바깥쪽', Q), Q, Log())
    assert not f.moves


class Free(Robot):
    def probe_z(self, x, y, z0, z1, orient, p):
        return super().probe_z(x, y, z0, z1, orient, CFG['check'])


def test_shallow_grip_that_slips_lets_go_and_says_so():
    r = Free()
    h = Hand(r, drop=60.0)
    with pytest.raises(LiftAbort) as e:
        run_lift(r, h, SHALLOW, Q, INSP['probe'], Log(), sleep=lambda s: None)
    assert e.value.missed and not e.value.holding
    assert [q[0] for q in r.log if q[0] in ('open', 'close')][-1] == 'open' and r.pos[2] == Q['move']['travel_z']


def test_leaning_block_goes_back_to_the_cell_not_where_it_leaned():
    r = Free()
    p = dict(SHALLOW, cell_xy=[372.5, -124.0])
    lifted = {'place_xy': [600.0, 10.0], 'place_z': 10.0, 'grip_z': 20.0}
    try:
        run_reinstall(r, Hand(r), p, lifted, {'xy': [600.0, 10.0], 'orient': O}, 0.0, Q, Log())
    except (LiftAbort, IndexError):
        pass
    assert 372.5 in [q[1][0] for q in r.log if q[0] == 'movel'] and 370.0 not in [q[1][0] for q in r.log if q[0] == 'movel']


# ---- repair_node 의 빼기 순서: main 안의 코드를 그대로 꺼내 가짜 로봇으로 돌린다
def lift_loop(results, seen, sides=('안쪽(도로)', '바깥쪽'), place='판'):
    """results: run_lift 가 차례로 낼 것 (None = 성공). seen: 다시 찍은 사진마다 그 칸의 상태. 반환 (한 일, plans, 오류)."""
    import inspect
    import textwrap
    from paving_inspect import repair_node as N
    src = inspect.getsource(N.main)
    src = src[src.rindex('\n', 0, src.index('def dig_out(')) + 1:src.index("            if out.get('where') != 'road':")]
    did, results, seen = [], list(results), list(seen)

    class Any:
        def __getattr__(self, k):
            return lambda *a, **q: None

    def fake_lift(robot, hand, plan, *a, out, spot, **k):
        did.append('집기')
        e = results.pop(0)
        if e == 'back':
            out.update(where='back', road_error='안 닿음')
            return
        if e:
            out['half'] = 1
            raise e
        out['where'] = 'road'
    env = dict(vars(N), plans=[dict(SHALLOW)], shoot=lambda n, road=False: did.append(n) or (1, 2, 3), lift=Q, measure=lambda s: ({'cells': [{'cell_id': 1, 'status': seen.pop(0)}]}, []),
               look_again=lambda f, ex: f(ex), frame=None, block=None, unseen_ok=False, plan_lift=lambda *a: dict(SHALLOW), plan_pry=lambda now, s, c: {'side': s, 'reach_mm': 1.0} if s in sides else None,
               run_pry=lambda r, h, f, p, c, l: did.append('밀기 ' + p['side']) or {}, robot=None, hand=None, ForceWatch=lambda r: None, log=Any(), st=Any(), record={}, lift_line=str,
               plan_plate=lambda *a: {'xy': [1.0, 2.0], 'road_from_top_mm': 0.0, 'place': place}, plan_place=lambda *a: {'xy': [9.0, 9.0], 'road_from_top_mm': 0.0}, plate=(1,), carry=Q, res0={'level': {'coef': None}}, shot=(1, 2, 3), dcfg={'level': None}, many=False, lift_rec={}, spots=[], lifts=[], insp={'probe': {}}, run_lift=fake_lift)
    body = 'def go(road=None):\n' + textwrap.indent(textwrap.dedent(src), '    ')
    exec(body, env)
    try:
        env['go']()
    except Exception as e:  # noqa: BLE001
        return did, env, e
    return did, env, None


def test_slipped_block_is_looked_at_pushed_and_taken_again():
    miss = LiftAbort('빠짐', missed=True)
    did, env, e = lift_loop([miss, None], ['OK', 'OK'])
    assert e is None and did == ['road', '집기', 'lift_missed1', '밀기 안쪽(도로)', 'lift_pried1', '집기']
    assert env['lifts'] == [{'where': 'road'}] and len(env['spots']) == 1
    did, _, e = lift_loop([miss] * 3, ['OK'] * 5)                               # 양쪽을 한 번씩만 밀고 사람에게
    assert [d for d in did if d.startswith('밀기')] == ['밀기 안쪽(도로)', '밀기 바깥쪽'] and did.count('집기') == 3 and '손으로' in str(e)


def test_no_push_when_it_is_gone_or_out_of_reach_or_held():
    miss = LiftAbort('빠짐', missed=True)
    did, _, e = lift_loop([miss], ['MISSING'])
    assert '안 보임' in str(e) and did == ['road', '집기', 'lift_missed1']
    did, _, e = lift_loop([miss], ['OK'], sides=())
    assert '손으로' in str(e) and did == ['road', '집기', 'lift_missed1']
    did, _, e = lift_loop([LiftAbort('쥔 채', holding=True)], [])
    assert e.holding and did == ['road', '집기']


def test_block_goes_to_the_road_when_the_plate_does_not_take_it():
    """12-30 12:09 실제: 판에 못 놓으면 제자리에 되돌리고 멈췄음 → 다시 찍어 집고 도로에 놓는다. 도로에도 못 놓으면 전처럼 멈춤."""
    did, env, e = lift_loop(['back', None], ['OK'])
    assert e is None and did == ['road', '집기', 'lift_again1', '집기']
    assert env['lifts'] == [{'where': 'road'}] and env['spots'] == [{'xy': [9.0, 9.0], 'road_from_top_mm': 0.0}] and env['record']['to_road'][0]['cells'] == [1]
    did, env, e = lift_loop(['back', 'back'], ['OK'])
    assert did.count('집기') == 2 and env['lifts'][0]['where'] == 'back'         # 뒤의 코드가 RunStop
