"""다짐판을 홈 안에서 살살 대 보고 두드리기 (12-30 사용자)."""
import types

import pytest
from test_repair_tamp import CFG, FLAT, PLAN, PUSH, ZERO, Hand, Log, Watch, INSP, load

import paving_inspect.plate_touch as PT
from paving_common.fake_robot import FakeRobotIO
from paving_common.geometry import Workspace
from paving_inspect.repair_tamp import run_tamp

E = load('plate_edge.yaml')
Y0 = PLAN['xy'][1]


class Groove(FakeRobotIO):
    """판이 lo~hi 안에서만 홈에 들어간다. 밖에서 내려가면 경계석에 얹힘. dr: 옆으로 밀 때 벽에 막히고 강성만큼 힘."""

    def __init__(self, lo, hi):
        ws = Workspace(**{k: tuple(v) if isinstance(v, list) else v for k, v in INSP['workspace'].items()})
        super().__init__(ws, lambda x, y: ZERO + (-14.0 if lo <= y <= hi else -5.0), tap_force=20.0)
        self.lo, self.hi, self.pos, self.t, self.goal, self.most = lo, hi, [540.0, 72.0, 170.0, 0.0, 180.0, 0.0], 0.0, None, 0.0
        self.soft, self.fy, self.low = False, 0.0, []

        def amovel(p, vel, **k):
            assert self.soft and self.pos[2] < ZERO - 5, '순응을 켜고 홈 안에서만 옆으로'
            self.goal, self.want, self.v = p[1], self.pos[1], vel
            return 0
        self.feel_dr = types.SimpleNamespace(DR_BASE=0, DR_MV_MOD_ABS=0, set_ref_coord=lambda r: None, amovel=amovel,
                                             task_compliance_ctrl=lambda s: setattr(self, 'soft', True), release_compliance_ctrl=self._off,
                                             get_tool_force=lambda r: [0.0, self.fy, 0.0, 0, 0, 0], check_motion=lambda: int(self.goal is not None))

    def _off(self):
        self.soft, self.fy, self.goal = False, 0.0, None

    def _move_stop(self):
        self.goal = None

    def posx(self, *p):
        return list(p)

    def sleep(self, s):
        self.t += s
        if self.goal is None:
            return
        d = self.goal - self.want
        self.want += max(-self.v * s, min(self.v * s, d))
        self.pos[1] = min(max(self.want, self.lo), self.hi)
        self.fy = (self.pos[1] - self.want) * 2.0
        self.most = max(self.most, abs(self.fy))
        if abs(d) < 1e-6:
            self.goal = None


def go(monkeypatch, lo, hi, dry=False):
    r, out = Groove(lo, hi), {}
    real = PT.find_ys

    def find(robot, *a):
        robot.dr = robot.feel_dr                                # 두드리기는 가짜 로봇의 것을 쓰게 여기서만
        try:
            return real(robot, *a, sleep=robot.sleep, clock=lambda: robot.t)
        finally:
            del robot.dr
    monkeypatch.setattr('paving_inspect.repair_tamp.find_ys', find)
    err = None
    try:
        run_tamp(r, Hand(r.log, 19.6), Watch(r, None), PLAN, CFG, PUSH, FLAT, Log(), dry, sleep=lambda s: None, out=out, feel=E['touch'])
    except Exception as e:  # noqa: BLE001
        err = e
    return r, out, err


@pytest.mark.parametrize('lo, hi', [(-1.5, 1.5), (-0.5, 2.4), (-2.6, 0.4)])
def test_taps_against_both_curbs_without_sitting_on_them(monkeypatch, lo, hi):
    r, out, err = go(monkeypatch, Y0 + lo, Y0 + hi)
    assert err is None and r.most < 6.0
    assert [s['xy'][1] for s in out['spots']] == [pytest.approx(Y0 + lo + .3, abs=.05), pytest.approx(Y0 + hi - .3, abs=.05)]
    assert out['taps'] == sum(s['taps'] for s in out['spots']) and out['plate_settle_mm'] is not None and not r.soft


def test_tight_groove_is_tapped_once_in_the_middle(monkeypatch):
    _, out, err = go(monkeypatch, Y0 - .3, Y0 + .5)
    assert err is None and [s['xy'][1] for s in out['spots']] == [pytest.approx(Y0 + .1, abs=.05)]


def test_no_curb_felt_falls_back_to_the_known_place(monkeypatch):
    _, out, err = go(monkeypatch, Y0 - 1.5, Y0 + 20.0)
    assert err is None and [s['xy'][1] for s in out['spots']] == [Y0]


def test_sitting_on_the_curb_at_the_known_place_never_pushes(monkeypatch):
    r, out, err = go(monkeypatch, Y0 + 1.0, Y0 + 3.0)
    assert err is not None and '걸린' in str(err) and r.most == 0 and 'spots' not in out or not out.get('spots')


def test_one_method_is_chosen_in_the_file():
    assert E['method'] in ('touch', 'camera', 'fixed') and 'use' not in E
