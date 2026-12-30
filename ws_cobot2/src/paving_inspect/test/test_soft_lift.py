"""물 때와 처음 드는 동안 무르게, 걸리면 놓고 덜 깊이 다시 (12-30 12:33 실제: 문 직후 충돌 감지 7060)."""
import types

import pytest
from test_repair_lift import CFG, PLAN, Hand, Log, Robot

from paving_inspect.repair_lift import LiftAbort, _grab, quick

Q = quick(CFG)
Z = 19.25


class Arm(Robot):
    """무른 손: catch 만큼 오르면 걸려 더 못 올라가고 힘이 강성만큼 는다. sag: 무르게 하면 처지는 양. fail: 드는 명령에서 알람."""

    def __init__(self, catches=(), sag=0.0, fail=False):
        super().__init__()
        self.catches, self.sag, self.fail = list(catches), sag, fail
        self.soft, self.fz, self.stops, self.goal = False, 0.0, 0, None
        self.dr = types.SimpleNamespace(DR_BASE=0, DR_MV_MOD_ABS=0, set_ref_coord=lambda r: None, task_compliance_ctrl=self._on, release_compliance_ctrl=self._off,
                                        get_tool_force=lambda r: [0.0, 0.0, self.fz, 0, 0, 0], amovel=self._amovel, check_motion=self._step)

    def posx(self, *p):
        return list(p)

    def probe_z(self, x, y, z0, z1, orient, p):
        from paving_common.robot_io import ProbeResult
        self.log.append(('check', round(z0, 1), round(z1, 1)))
        self.pos = [x, y, z1, *orient]
        return ProbeResult(False, reason='below_limit')

    def _on(self, stx):
        self.soft = True
        self.log.append(('soft', stx[2]))
        self.pos[2] -= self.sag

    def _off(self):
        self.soft, self.fz = False, 0.0
        self.log.append(('hard',))

    def _move_stop(self):
        self.stops += 1
        self.goal = None

    def _amovel(self, p, **k):
        if self.fail:
            return -1
        self.goal, self.start = p, self.pos[2]
        self.want = self.pos[2]
        self.limit = self.pos[2] + self.catches.pop(0) if self.catches and p[2] > self.pos[2] + 10 else None
        self.log.append(('go', round(p[2], 2)))
        return 0

    def _step(self):
        if self.goal is None:
            return 0
        d = self.goal[2] - self.want
        self.want += max(-0.5, min(0.5, d))
        top = self.want if self.limit is None else min(self.want, self.limit)
        self.pos[2], self.fz = top, -(self.want - top) * 1.0      # 1000 N/m = 1 N/mm
        return 0 if abs(d) < 0.01 else 1


def grab(arm, plan=PLAN, hold=74.4, **kw):
    clock = iter(i * 0.02 for i in range(10 ** 7))
    import paving_inspect.soft_lift as S
    hand, out = Hand(arm, hold=hold), {}
    hand.w = 95.0
    old, S.close_and_lift.__defaults__ = S.close_and_lift.__defaults__, (lambda s: None, lambda: next(clock))
    try:
        r = _grab(arm, hand, dict(plan, **kw), Z, Q, Log(), lambda s: None, out, None)
    finally:
        S.close_and_lift.__defaults__ = old
    return r, out


def names(arm):
    return [q[0] for q in arm.log if q[0] != 'movel']


def test_only_the_partial_repair_uses_it():
    assert Q['soft']['use'] and not CFG['soft']['use'] and Q['soft']['stiffness'] == CFG['soft']['stiffness']


def test_closes_soft_and_lifts_before_going_stiff_again():
    a = Arm()
    r, out = grab(a)
    n = names(a)
    assert n[:5] == ['soft', 'go', 'close', 'go', 'hard'] and out['grip_z'] == pytest.approx(Z) and 'stuck' not in out and r['done']


def test_sagging_hand_goes_down_less():
    a = Arm(sag=2.0)
    grab(a)
    assert [q for q in a.log if q[0] == 'go'][0][1] == pytest.approx(Z + 2.0)


def test_too_much_sag_never_reaches_the_block():
    """예전에 순응을 켜니 약 15 mm 처졌음. 5 mm 위에서 재므로 다 처지기 전 값이라도 허용을 넘으면 닫지 않음."""
    a = Arm(sag=4.5)
    with pytest.raises(LiftAbort) as e:
        grab(a)
    assert '처짐' in str(e.value) and 'close' not in names(a) and a.pos[2] == Q['move']['travel_z'] and not a.soft


def test_caught_block_is_let_go_and_taken_again_less_deep():
    a = Arm(catches=[2.0])
    r, out = grab(a)
    n = names(a)
    assert n[:7] == ['soft', 'go', 'close', 'go', 'go', 'open', 'hard'] and a.stops == 1        # 세우고, 내리고, 벌리고, 굳힘
    assert [q for q in a.log if q[0] == 'open'][0][2] == pytest.approx(Z, abs=0.1)          # 당기던 힘이 남아 있어도 문 자리까지 다 내려서 놓음
    assert len(out['stuck']) == 1 and out['grip_z'] == pytest.approx(Z + 1.0, abs=0.3) and r['done']


def test_short_rise_is_noticed_even_below_the_force_limit():
    """무르면 걸려도 명령은 끝까지 간다: 12 mm 만 올라가고 8 N 이면 힘 한계(15 N)로는 모름."""
    a = Arm(catches=[12.0])
    _, out = grab(a)
    assert '만 올라감' in out['stuck'][0]['why']


def test_never_shallower_than_the_least_bite():
    a = Arm(catches=[2.0])
    _, out = grab(a, bite_mm=2.8)
    assert out['grip_z'] == pytest.approx(Z + 0.3, abs=0.05)


def test_caught_twice_stops_with_an_empty_hand_up_high():
    a = Arm(catches=[2.0, 2.0])
    with pytest.raises(LiftAbort) as e:
        grab(a)
    assert not e.value.holding and not e.value.missed and '두 번' in str(e.value)
    assert not a.soft and a.pos[2] == Q['move']['travel_z'] and names(a).count('open') == 2


def place(arm, bad):
    """판(259, 53)에 놓기. bad: 거기서는 안 닿음. 도로(412, 15)에서는 닿음. 반환 (결과, 내려간 자리들)."""
    from paving_common.robot_io import ProbeResult
    went = []

    def probe(x, y, z0, z1, orient, p):
        arm.pos = [x, y, z1, *orient]
        went.append((x, round(z1, 1)))
        if arm.ws.check([x, y, z1, *orient]):
            return ProbeResult(False, reason='invalid_target')
        return ProbeResult(False, reason='below_limit') if x == 259.0 and bad else ProbeResult(True, spot['z'], 'contact') if x < 300 else ProbeResult(True, 15.0, 'contact')
    arm.probe_z = probe
    spot = {'xy': [259.0, 53.0], 'place': '판', 'tcp_from_grip_mm': 1.9 - Z, 'z': 1.9, 'spare': {'xy': [412.0, 15.0], 'tcp_from_grip_mm': 15.0 - Z}}
    hand, out = Hand(arm, hold=74.4), {}
    hand.w = 95.0
    import paving_inspect.soft_lift as S
    clock = iter(i * 0.02 for i in range(10 ** 7))
    old, S.close_and_lift.__defaults__ = S.close_and_lift.__defaults__, (lambda s: None, lambda: next(clock))
    try:
        return _grab(arm, hand, PLAN, Z, Q, Log(), lambda s: None, out, spot), went
    finally:
        S.close_and_lift.__defaults__ = old


def test_plate_trouble_goes_straight_to_the_road_without_going_back():
    a = Arm()
    out, went = place(a, bad=True)
    assert out['where'] == 'road' and out['place_xy'] == [412.0, 15.0] and 'spare_why' in out and [x for x, _ in went] == [259.0, 412.0]
    assert a.pos[:2] == [412.0, 15.0] and names(a).count('open') == 1      # 제자리로 안 돌아가고 도로에서 한 번만 벌림


def test_low_plate_spot_is_checked_down_to_the_limit_not_refused():
    """12-30 14:02 실제: 살펴볼 끝 -3.1 이 한계 -3 을 0.1 넘어 판에 놓기를 거절."""
    out, went = place(Arm(), bad=False)
    assert out['place_xy'] == [259.0, 53.0] and 'spare_why' not in out and went == [(259.0, -3.0)]


def test_wrong_width_is_not_lifted():
    a = Arm()
    with pytest.raises(LiftAbort) as e:
        grab(a, hold=60.0)
    assert e.value.missed and names(a).count('go') == 1 and not a.soft      # 내려가기만 하고 들지 않음


def test_alarm_stops_and_releases_the_soft_mode():
    a = Arm(fail=True)
    with pytest.raises(RuntimeError):
        grab(a)
    assert a.stops == 1 and not a.soft
