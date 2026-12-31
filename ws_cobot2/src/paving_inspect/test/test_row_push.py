"""남은 줄 밀기: 빈 자리 안에서 먼 쪽으로 넓히고, 다 깐 뒤 끝에서 로봇 쪽으로 (12-30 사용자)."""
import types

import pytest
from test_repair_tamp import INSP, Log, load

from paving_common.fake_robot import FakeRobotIO
from paving_common.geometry import Workspace
from paving_inspect.depth_step_node import scene
from paving_inspect.repair_lift import quick
from paving_inspect.row_push import RowError, moved, plan_close, plan_widen, run_row

L = quick(load('repair_lift.yaml'))
C, COEF, O = L['row'], [0.0, 0.0, 38.0], [131.15, 179.97, -139.05]


def layout(area='lower', pattern='VVVHHHVVVHHH'):
    return scene(INSP, area, [], pattern, load('depth_step.yaml')['layout'])


class Row(FakeRobotIO):
    """sign 쪽으로 face_x 에 블록 면이 있고 slack 만큼 밀린 뒤 벽. 밀리는 동안 drag N, 벽에서는 강성만큼."""

    def __init__(self, sign, face_x, slack, drag=5.0, block_at=None):
        ws = Workspace(**{k: tuple(v) if isinstance(v, list) else v for k, v in INSP['workspace'].items()})
        super().__init__(ws, lambda x, y: block_at)
        self.sign, self.face, self.slack, self.drag, self.moved = sign, face_x, slack, drag, 0.0
        self.pos, self.t, self.goal, self.f, self.most, self.soft, self.path = [400.0, -120.0, 200.0, *O], 0.0, None, 0.0, 0.0, False, []

        def amovel(p, vel, **k):
            assert self.soft
            self.goal, self.want, self.v = p[0], self.pos[0], vel
            return 0
        self.dr = types.SimpleNamespace(DR_BASE=0, DR_MV_MOD_ABS=0, set_ref_coord=lambda r: None, amovel=amovel, check_motion=lambda: int(self.goal is not None),
                                        task_compliance_ctrl=lambda s: setattr(self, 'soft', True), release_compliance_ctrl=self.off,
                                        get_tool_force=lambda r: [self.f, 0.0, 0.0, 0, 0, 0])

    def off(self):
        self.soft, self.f, self.goal = False, 0.0, None

    def _move_stop(self):
        self.goal = None

    def posx(self, *p):
        return list(p)

    def movel(self, pos, vel, acc):
        self.path.append(list(pos))
        super().movel(pos, vel, acc)

    def probe_z(self, x, y, z0, z1, o, p):
        if self.surface(x, y) is not None:
            return types.SimpleNamespace(ok=True, z=z0 - 1, reason='contact')
        self.pos = [x, y, z1, *o]
        return types.SimpleNamespace(ok=False, z=None, reason='below_limit')

    def sleep(self, s):
        self.t += s
        if self.goal is None:
            return
        d = self.goal - self.want
        self.want += max(-self.v * s, min(self.v * s, d))
        into = self.sign * (self.want - self.face)
        if into <= 0:
            self.pos[0], self.f = self.want, 0.0
        else:
            lag = self.drag / 3.0                               # 3000 N/m: 끄는 힘만큼 뒤처짐
            self.moved = max(self.moved, min(self.slack, into - lag))
            self.pos[0] = self.face + self.sign * max(0.0, self.moved)
            self.f = -self.sign * min(abs(self.want - self.pos[0]) * 3.0, 99.0)
        self.most = max(self.most, abs(self.f))
        if abs(d) < 1e-6:
            self.goal = None


HAND = types.SimpleNamespace(close=lambda: 0.0)


def go(r, plans, sign, part, outside=False, hand=HAND):
    return run_row(r, hand, plans, O, sign, C[part]['max_mm'], C, L['move'], L['check'], Log(), part, outside, sleep=r.sleep, clock=lambda: r.t)


def test_widen_pushes_the_next_row_middle_first_from_inside_the_hole():
    cells, frame, block = layout()
    p = plan_widen(cells, [1, 2, 3], frame, block, COEF, C)
    assert sorted(q['cell'] for q in p) == [4, 5, 6] and p[0]['cell'] == 5
    hole = [frame.to_base(c.center_uv[0], 0)[0] for c in cells if c.cell_id in (1, 2, 3)]
    assert all(min(hole) < q['xy'][0] < max(hole) and q['face'] > C['clear_mm'] and q['top'] - q['z'] == pytest.approx(7.0) for q in p)
    assert plan_widen(cells, [10, 11, 12], frame, block, COEF, C) == []          # 먼 쪽에 블록이 없음
    assert plan_widen(cells, [1], frame, block, COEF, C) == []                   # 손끝이 못 들어가는 틈


@pytest.mark.parametrize('slack, want', [(2.0, 2.0), (0.0, 0.0), (30.0, 15.0)])
def test_widen_stops_at_the_wall_or_at_the_limit(slack, want):
    cells, frame, block = layout()
    p = plan_widen(cells, [1, 2, 3], frame, block, COEF, C)[:1]
    r = Row(1, p[0]['xy'][0] + p[0]['face'], slack)
    out = go(r, p, 1, 'widen')
    assert moved(out) == pytest.approx(want, abs=.5) and r.most < C['push_n'] + 2 and not r.soft
    assert r.pos[2] == L['move']['travel_z']


def test_widen_reaches_a_row_farther_than_expected():
    """12-31 12:46 실제: 블록이 계산보다 멀리 있어 4 mm 더 가고 '블록에 안 닿음' 으로 끝남."""
    cells, frame, block = layout()
    p = plan_widen(cells, [1, 2, 3], frame, block, COEF, C)[:1]
    r = Row(1, p[0]['xy'][0] + p[0]['face'] + 9.0, 1.5)
    out = go(r, p, 1, 'widen')
    assert out[0]['why'] == '끝까지 붙음' and r.moved == pytest.approx(1.5, abs=.5) and r.most < C['push_n'] + 2


@pytest.mark.parametrize('area', ['lower', 'upper'])
def test_close_pushes_from_over_the_end_curb_and_stays_low_outside(area):
    cells, frame, block = layout(area)
    p = plan_close(cells, frame, block, COEF, C)
    assert sorted(q['cell'] for q in p) == [10, 11, 12] and all(q['top'] - q['z'] == pytest.approx(2.5) for q in p)
    end = p[0]['xy'][0] - p[0]['face']
    r = Row(-1, end, 3.0)
    r.pos[1] = p[0]['xy'][1]
    out = go(r, p[:1], -1, 'close', True)
    assert moved(out) == pytest.approx(3.0, abs=.5) and r.most < C['push_n'] + 2
    assert all(q[2] <= p[0]['top'] + C['low_mm'] + .01 for q in r.path if q[0] > C['in_x'] + 1)      # 끝 바깥에서는 높이 안 듦
    assert r.pos[0] <= C['in_x'] and r.pos[2] == L['move']['travel_z']


def test_blocked_descent_is_skipped_and_open_hand_never_pushes():
    cells, frame, block = layout()
    p = plan_widen(cells, [1, 2, 3], frame, block, COEF, C)
    r = Row(1, 500.0, 2.0, block_at=30.0)
    assert [q['skipped'] for q in go(r, p, 1, 'widen')] == ['contact'] * 3 and r.most == 0
    with pytest.raises(RowError):
        go(Row(1, 500.0, 2.0), p, 1, 'widen', hand=types.SimpleNamespace(close=lambda: 60.0))


def test_wider_hole_is_searched_wider():
    from paving_inspect.repair_node import wide_cfg
    s = {'gap': {'over_mm': 4.0, 'margin_mm': 14.0}, 'bed': 1}
    assert wide_cfg(s, 2.5)['gap'] == {'over_mm': 6.5, 'margin_mm': 14.0} and s['gap']['over_mm'] == 4.0 and wide_cfg(s, 0.0) is s


def test_small_force_before_the_face_is_not_a_block():
    """12-30 15:05 실제: 허공에서 2 N 이 느껴져 블록에 닿기 9~17 mm 전에 '4 mm 밀었음' 으로 끝남."""
    cells, frame, block = layout()
    p = plan_widen(cells, [1, 2, 3], frame, block, COEF, C)[:1]
    r = Row(1, p[0]['xy'][0] + p[0]['face'], 2.0)
    true = r.dr.get_tool_force
    r.dr.get_tool_force = lambda ref: [true(ref)[0] - (3.5 if r.goal is not None and r.f == 0.0 and r.t % 1 > .5 else 0.0), 0, 0, 0, 0, 0]
    out = go(r, p, 1, 'widen')
    assert r.moved == pytest.approx(2.0, abs=.5) and moved(out) > 1.0


def close_row(contact):
    """끝 줄 세 칸. contact: 칸 순서대로 밀 높이보다 이만큼 위에서 닿음 (None = 안 닿음)."""
    cells, frame, block = layout()
    p = plan_close(cells, frame, block, COEF, C)
    r, todo = Row(-1, p[0]['xy'][0] - p[0]['face'], 3.0), list(contact)

    def probe(x, y, z0, z1, o, q):
        h = todo.pop(0)
        r.pos = [x, y, z1 if h is None else z0, *o]
        return types.SimpleNamespace(ok=h is not None, z=None if h is None else z1 + h, reason='below_limit' if h is None else 'contact')
    r.probe_z = probe
    return r, p


def test_light_touch_on_the_curb_is_raised_and_pushed():
    """12-31 14:18 실제: 가운데가 0.8 mm 위에서 닿아 건너뜀."""
    r, p = close_row([0.8, None, None])
    out = go(r, p, -1, 'close', True)
    assert len(out) == 3 and not any('skipped' in q for q in out) and out[0]['moved_mm'] > 2.0
    r, p = close_row([5.0, None, None])                          # 많이 높으면 가운데도 옆도 안 밂
    assert [q.get('skipped') for q in go(r, p, -1, 'close', True)] == ['contact'] and r.most == 0


def test_riding_over_the_block_stops_and_lifts_before_backing_off():
    """12-31 14:18 실제: 블록 위로 올라탄 채 밀던 높이로 물러나다 안전 정지."""
    r, p = close_row([None])
    z, sleep = p[0]['z'], r.sleep

    def ride(s):
        sleep(s)
        if r.goal is not None and r.pos[0] < p[0]['xy'][0] - p[0]['face'] - 1.0:
            r.pos[2] = z + 2.5
    r.sleep, r.slack = ride, 30.0
    out = go(r, p[:1], -1, 'close', True)
    i = next(i for i, q in enumerate(r.path) if q[2] == pytest.approx(z + 7.5))
    assert out[0]['why'] == '블록을 타고 넘음' and r.path[i][0] < p[0]['xy'][0] - p[0]['face'] and r.path[i + 1][2] == pytest.approx(z + 7.5) and r.path[i + 1][0] > r.path[i][0]
