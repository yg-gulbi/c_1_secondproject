"""다짐판 평탄화 (tamp_flat) 로봇 없이 시험."""
import os

import pytest
import yaml

from paving_common.fake_robot import FakeRobotIO
from paving_common.geometry import Workspace
from paving_inspect.tamp_flat import TampAbort, parse_areas, run_tamp_flat, spot_xs, write_csv

CFG_PATH = os.path.join(os.path.dirname(__file__), '..', 'config', 'tamp_flat.yaml')
WS = Workspace((-800, 800), (-800, 800), (-3, 600))


def cfg(**kw):
    with open(CFG_PATH, encoding='utf-8') as f:
        c = yaml.safe_load(f)
    c['probe']['settle_s'] = 0.0
    c.update(kw)
    return c


def bed(level=-24.0, off=83.2, high=None):
    """판 바닥 높이 level 인 바닥 → 접촉 TCP Z. high=(x, 판 바닥 z) 이면 그 자리만 높음."""
    z = {}

    def surface(x, y):
        b = high[1] if high and abs(x - high[0]) < 1e-6 else z.get((round(x, 2), round(y, 2)), level)
        return b + off
    surface.z = z
    return surface


def sink(surface, mm=1.0):
    def on_tap(x, y, n):
        k = (round(x, 2), round(y, 2))
        surface.z[k] = surface.z.get(k, -24.0) - mm
    return on_tap


def test_spot_xs_inside_walls():
    xs = spot_xs([354.6, 659.4], 3.0, 57.0)
    assert xs[0] == 392.6 and xs[-1] == 621.4 and len(xs) == 6
    assert all(b - a <= 57.0 for a, b in zip(xs, xs[1:]))
    with pytest.raises(ValueError):
        spot_xs([354.6, 420.0], 3.0, 57.0)


def test_parse_areas():
    known = {'upper': {}, 'lower': {}}
    assert parse_areas('upper', known) == ['upper']
    assert parse_areas('both', known) == ['upper', 'lower']
    with pytest.raises(ValueError):
        parse_areas('left', known)


def test_full_run_tamps_every_spot_and_records_settle():
    s = bed()
    robot = FakeRobotIO(WS, s, on_tap=sink(s, 1.0))
    rows = run_tamp_flat(robot, cfg(), ['upper'])
    assert len(rows) == 6 and all(r['reason'] == 'done' for r in rows)
    assert all(r['z_before'] == -24.0 and r['z_after'] == -25.0 and r['settle_mm'] == 1.0 for r in rows)
    taps = [e for e in robot.log if e[0] == 'tap']
    assert len(taps) == 6 and all(t[2] == 153.11 for t in taps)
    g = [e[1] for e in robot.log if e[0] == 'gripper']
    assert g == ['open', 'close', 'open', 'close']        # 집기, 반납 뒤 손끝용으로 닫음


def test_both_areas():
    s = bed()
    rows = run_tamp_flat(FakeRobotIO(WS, s, on_tap=sink(s)), cfg(), ['upper', 'lower'])
    assert [r['area'] for r in rows] == ['upper'] * 6 + ['lower'] * 6


def test_dry_run_no_probe_no_tap_but_plate_returned():
    robot = FakeRobotIO(WS, bed())
    rows = run_tamp_flat(robot, cfg(), ['upper'], dry_run=True)
    assert len(rows) == 6 and all(r['reason'] == 'dry_run' for r in rows)
    assert not any(e[0] in ('probe', 'tap') for e in robot.log)
    assert [e[1] for e in robot.log if e[0] == 'gripper'] == ['open', 'close', 'open', 'close']


def test_contact_too_high_aborts_and_returns_plate():
    xs = spot_xs([354.6, 659.4], 3.0, 57.0)
    robot = FakeRobotIO(WS, bed(high=(xs[2], 0.0)))      # 3번 자리에서 판 바닥 0.0 (벽에 걸림 흉내)
    rows = []
    with pytest.raises(TampAbort):
        run_tamp_flat(robot, cfg(), ['upper'], rows=rows)
    assert [r['reason'] for r in rows] == ['done', 'done', 'too_high']
    assert sum(1 for e in robot.log if e[0] == 'tap') == 2
    assert [e[1] for e in robot.log if e[0] == 'gripper'][-2:] == ['open', 'close']


def test_abort_force_stops_and_returns_plate():
    robot = FakeRobotIO(WS, bed(), tap_force=100.0)
    rows = []
    with pytest.raises(TampAbort):
        run_tamp_flat(robot, cfg(), ['upper'], rows=rows)
    assert len(rows) == 1 and rows[0]['reason'] == 'abort_force'
    assert [e[1] for e in robot.log if e[0] == 'gripper'][-2:] == ['open', 'close']


def test_no_contact_skips_spot():
    robot = FakeRobotIO(WS, lambda x, y: None)
    rows = run_tamp_flat(robot, cfg(), ['upper'])
    assert all(r['reason'].startswith('no_contact') for r in rows)
    assert not any(e[0] == 'tap' for e in robot.log)


def test_moves_stay_in_workspace_and_above_tap_limit():
    s = bed()
    robot = FakeRobotIO(WS, s, on_tap=sink(s))
    run_tamp_flat(robot, cfg(), ['upper', 'lower'])
    zs = [e[1][2] for e in robot.log if e[0] == 'movel']
    assert min(zs) >= 41.26 - 0.01                     # 가장 낮은 이동 = 거치대 집는 높이


def test_write_csv(tmp_path):
    p = write_csv([{'area': 'upper', 'spot': 1, 'x': 1.0, 'y': 2.0, 'reason': 'done'}], str(tmp_path), now=0)
    assert open(p, encoding='utf-8').read().splitlines()[0].startswith('area,spot,x,y')


# ---- tamp_flat 전용 두드리기 (tap_plate): 가짜 DSR 로 확인 ----
from types import SimpleNamespace  # noqa: E402

from paving_inspect.tamp_flat import tap_plate  # noqa: E402


class FakeDR:
    """amovel 뒤 check_motion 이 busy 를 몇 번 주고 idle. forces: 호출마다 돌려줄 Fz 목록(끝나면 마지막 값)."""
    DR_BASE, DR_MV_MOD_ABS = 0, 0

    def __init__(self, forces=(0.0,), busy=2, amovel_ret=None, movel_ret=None, motion_fail_at=None):
        self.forces, self.i = list(forces), 0
        self.busy, self.left = busy, 0
        self.amovel_ret = amovel_ret or {}
        self.movel_ret = movel_ret or {}
        self.motion_fail_at = motion_fail_at
        self.n_amovel = self.n_movel = 0
        self.compliance = False
        self.calls = []

    def set_ref_coord(self, r):
        pass

    def task_compliance_ctrl(self, s):
        self.compliance = True

    def release_compliance_ctrl(self):
        self.compliance = False

    def get_tool_force(self, ref):
        f = self.forces[min(self.i, len(self.forces) - 1)]
        self.i += 1
        return [0, 0, f]

    def amovel(self, pos, **kw):
        self.n_amovel += 1
        self.left = self.busy
        return self.amovel_ret.get(self.n_amovel, 0)

    def check_motion(self):
        if self.motion_fail_at == self.n_amovel:
            return -1
        if self.left > 0:
            self.left -= 1
            return 2
        return 0

    def movel(self, pos, **kw):
        self.n_movel += 1
        return self.movel_ret.get(self.n_movel, 0)


def real_like(dr):
    log = []
    r = SimpleNamespace(dr=dr, ws=WS, posx=lambda *p: list(p), log=log)
    r.movel = lambda pos, v, a: log.append(('movel', tuple(pos)))
    r._move_stop = lambda: log.append(('stop',))
    return r


T = {'count': 5, 'lift_mm': 10.0, 'depth_mm': 4.0, 'vel': 500.0, 'acc': 20000.0, 'max_force_n': 60.0,
     'abort_force_n': 85.0, 'settle_s': 0.0, 'poll_s': 0.0}


def test_tap_plate_normal_five_taps():
    dr = FakeDR()
    res = tap_plate(real_like(dr), 400.0, 150.0, 5.0, [0, 180, 0], T, -10.0)
    assert res.ok and res.taps == 5 and res.reason == 'done' and dr.n_amovel == 5 and dr.n_movel == 5
    assert not dr.compliance


def test_tap_plate_over_force_counts_and_continues():
    dr = FakeDR(forces=[0.0, 70.0, 0.0])          # 첫 타격에서 70 N (상한 60, 중단 85)
    r = real_like(dr)
    res = tap_plate(r, 400.0, 150.0, 5.0, [0, 180, 0], T, -10.0)
    assert res.ok and res.taps == 5 and res.over_force == 1 and res.peak_force == 70.0
    assert ('stop',) not in r.log                 # 상한은 기록만, 정지 명령 안 보냄


def test_tap_plate_waits_for_the_whole_descent_when_the_robot_answers_idle_too_early():
    """12-28 실물: amovel 직후 check_motion 이 멈춤(0)을 주어, 판이 자갈을 치기 전에 힘 보기를 끝내고 올리기를 보냈다."""
    import time
    from paving_inspect.tamp_flat import move_time
    t = dict(T, count=1, vel=50.0, acc=1000.0)
    start = []

    class Late(FakeDR):
        def amovel(self, pos, **kw):
            start.append(time.monotonic())
            return super().amovel(pos, **kw)

        def get_tool_force(self, ref):                 # 내리기를 시작하고 0.2 s 뒤에 닿음
            return [0, 0, 40.0 if start and time.monotonic() - start[0] > 0.2 else 0.0]
    dr = Late(busy=0)
    t0 = time.monotonic()
    res = tap_plate(real_like(dr), 400.0, 150.0, 5.0, [0, 180, 0], t, -10.0)
    assert res.ok and res.peak_force == 40.0 and time.monotonic() - t0 >= move_time(14.0, 50.0, 1000.0)
    assert move_time(14.0, 50.0, 1000.0) == pytest.approx(0.33) and move_time(1.0, 50.0, 1000.0) == pytest.approx(2 * (1 / 1000) ** 0.5)


def test_tap_plate_abort_force():
    dr = FakeDR(forces=[0.0, 90.0])
    res = tap_plate(real_like(dr), 400.0, 150.0, 5.0, [0, 180, 0], T, -10.0)
    assert not res.ok and res.reason == 'abort_force' and res.taps == 1


def test_tap_plate_stop_request_skips_rest():
    dr = FakeDR()
    r = real_like(dr)
    r.stop_requested = lambda: dr.n_amovel >= 2
    res = tap_plate(r, 400.0, 150.0, 5.0, [0, 180, 0], T, -10.0)
    assert dr.n_amovel == 2 and res.taps == 2 and not dr.compliance


def test_yaml_uses_tamp_tap_values():
    c = cfg()
    assert c['method'] == 'tap' and c['tap']['depth_mm'] == 3.0 and c['tap']['count'] == 5
    assert c['tap']['max_force_n'] == 45.0 and c['tap']['abort_force_n'] == 80.0


def test_tap_plate_stops_when_robot_stops_mid_tap():
    dr = FakeDR(movel_ret={3: -1})                # 3번째 타격 올리기에서 로봇 정지 (heartbeat 끊김 흉내)
    r = real_like(dr)
    res = tap_plate(r, 400.0, 150.0, 5.0, [0, 180, 0], T, -10.0)
    assert not res.ok and res.reason.startswith('move_fail(tap 3') and res.taps == 3
    assert dr.n_amovel == 3                       # 남은 타격 안 함
    assert r.log[-1][0] == 'movel' and r.log[-1][1][2] == 15.0 and len([e for e in r.log if e[0] == 'movel']) == 1
    assert not dr.compliance


def test_tap_plate_reports_robot_state_alarm_and_height_when_the_robot_stops():
    dr = FakeDR(movel_ret={1: -1})
    dr.get_robot_state = lambda: 5
    dr.get_last_alarm = lambda: SimpleNamespace(level=2, group=5, index=1234, param=['J2', '', ''])
    r = real_like(dr)
    r.current_pos = lambda: [400.0, 150.0, 7.25, 0, 180, 0]
    res = tap_plate(r, 400.0, 150.0, 5.0, [0, 180, 0], T, -10.0)
    assert res.reason.startswith('move_fail(tap 1 올리기 ret=-1)')
    assert '상태 안전 정지' in res.reason and '[5.1234] 단계 2 (J2)' in res.reason and 'z 7.25' in res.reason


def test_tap_plate_report_survives_a_robot_that_cannot_answer():
    res = tap_plate(real_like(FakeDR(movel_ret={1: -1})), 400.0, 150.0, 5.0, [0, 180, 0], T, -10.0)
    assert res.reason.startswith('move_fail(tap 1 올리기') and '상태 못 읽음' in res.reason and '높이 못 읽음' in res.reason


def test_stop_report_gives_up_when_the_controller_does_not_answer():
    """12-28 11:06 실물: 멈춘 뒤 상태를 묻다 답이 없어 프로그램이 멈춤 → 2 s 만에 넘어가야 한다."""
    import time
    import rclpy
    from paving_inspect.tamp_flat import stop_report
    rclpy.init()
    try:
        node = rclpy.create_node('stop_report_test')
        r = SimpleNamespace(dr=FakeDR(), node=node)
        t0 = time.monotonic()
        rep = stop_report(r)
        assert rep == '상태 답 없음, 알람 답 없음, 높이 답 없음' and time.monotonic() - t0 < 8.0
        node.destroy_node()
    finally:
        rclpy.shutdown()


def test_tap_plate_motion_check_failure():
    dr = FakeDR(motion_fail_at=2)
    res = tap_plate(real_like(dr), 400.0, 150.0, 5.0, [0, 180, 0], T, -10.0)
    assert not res.ok and res.reason.startswith('move_fail(tap 2') and res.taps == 1


def test_run_stops_without_moving_when_robot_stopped():
    s = bed()
    robot = FakeRobotIO(WS, s, on_tap=sink(s))
    from paving_common.robot_io import TapResult
    calls = {'n': 0}

    def tap_down(x, y, z_top, orient, t, z_min=None):
        calls['n'] += 1
        return TapResult(True, 5) if calls['n'] < 2 else TapResult(False, 2, 30.0, 'move_fail(tap 2 올리기 ret=-1)')
    robot.tap_down = tap_down
    rows = []
    with pytest.raises(TampAbort, match='로봇 정지'):
        run_tamp_flat(robot, cfg(), ['upper'], rows=rows)
    assert [r['reason'] for r in rows][-1].startswith('move_fail')
    assert [e[1] for e in robot.log if e[0] == 'gripper'] == ['open', 'close']   # 반납 시도 안 함


# ---- 힘 제어 누르기 (press_plate) ----
from paving_inspect.tamp_flat import press_plate  # noqa: E402


class FakeForceDR(FakeDR):
    DR_FC_MOD_REL = 1

    def __init__(self, sink_per_sample=0.0, on_force=None, **kw):
        super().__init__(**kw)
        self.on_force = on_force
        self.force_on = False
        self.n_force = 0
        self.z, self.sink = None, sink_per_sample

    def get_tool_force(self, ref):
        if self.on_force is not None:              # 힘 제어 중에만 on_force N (누를 때마다 같게)
            return [0, 0, self.on_force if self.force_on else 0.0]
        return super().get_tool_force(ref)

    def set_desired_force(self, fd, d, time=0, mod=0):
        self.force_on = True
        self.n_force += 1
        return 0

    def release_force(self, time=0):
        self.force_on = False


def press_robot(dr, z0=5.0):
    r = real_like(dr)
    dr.z = z0

    def cur():
        if dr.force_on:
            dr.z -= dr.sink
        return [0, 0, dr.z, 0, 180, 0]
    r.current_pos = cur

    def movel(pos, v, a):                           # 위치제어 이동이면 그 높이로 (누르기 시작점 = 닿은 높이 + 1)
        r.log.append(('movel', tuple(pos)))
        dr.z = pos[2]
    r.movel = movel
    return r


P = {'count': 2, 'force_n': 40.0, 'ramp_s': 0.0, 'hold_s': 0.0, 'reach_ratio': 0.8, 'contact_timeout_s': 0.05,
     'start_gap_mm': 1.0, 'max_push_mm': 6.0, 'lift_mm': 10.0, 'abort_force_n': 70.0, 'sample_dt_s': 0.0,
     'settle_s': 0.0}


def test_press_plate_holds_and_releases():
    dr = FakeForceDR(on_force=40.0, sink_per_sample=1.5)
    res = press_plate(press_robot(dr), 400.0, 150.0, 5.0, [0, 180, 0], P, -10.0)
    assert res.ok and res.taps == 2 and res.reason == 'hold_done' and dr.n_force == 2
    assert not dr.force_on and not dr.compliance
    assert res.push_mm > 0


def test_press_plate_no_force_finishes():
    dr = FakeForceDR(forces=[0.0])                 # 힘이 안 섬
    res = press_plate(press_robot(dr), 400.0, 150.0, 5.0, [0, 180, 0], P, -10.0)
    assert res.ok and res.reason == 'no_force' and not dr.force_on


def test_press_plate_max_push_stops():
    dr = FakeForceDR(forces=[0.0, 10.0], sink_per_sample=4.0)   # 힘은 안 서고 계속 내려감
    res = press_plate(press_robot(dr), 400.0, 150.0, 5.0, [0, 180, 0], dict(P, contact_timeout_s=5.0), -10.0)
    assert res.ok and res.reason == 'max_push' and res.push_mm >= 6.0


def test_press_plate_abort_force():
    dr = FakeForceDR(forces=[0.0, 80.0])
    res = press_plate(press_robot(dr), 400.0, 150.0, 5.0, [0, 180, 0], P, -10.0)
    assert not res.ok and res.reason == 'abort_force' and res.taps == 1 and not dr.force_on


def test_press_plate_robot_stop_on_lift():
    dr = FakeForceDR(on_force=40.0, movel_ret={1: -1})
    r = press_robot(dr)
    res = press_plate(r, 400.0, 150.0, 5.0, [0, 180, 0], P, -10.0)
    assert not res.ok and res.reason.startswith('move_fail(press 1') and res.taps == 1
    assert not dr.compliance and not dr.force_on


def test_run_press_method_records():
    s = bed()
    rows = run_tamp_flat(FakeRobotIO(WS, s, on_tap=sink(s)), cfg(method='press'), ['upper'])
    assert len(rows) == 6 and all(r['method'] == 'press' and r['settle_mm'] == 1.0 for r in rows)


def test_bad_method():
    with pytest.raises(ValueError):
        run_tamp_flat(FakeRobotIO(WS, bed()), cfg(method='kick'), ['upper'])
