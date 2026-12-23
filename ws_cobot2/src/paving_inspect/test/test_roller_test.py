"""롤러 블록 3줄 시험 (roller_test) 로봇 없이: 좌표 변환, 굴리기, 어디서 멈춰도 Z 먼저·힘 제어 해제·반납."""
import os

import pytest
import yaml

from paving_common.fake_robot import FakeRobotIO
from paving_common.geometry import Workspace
from paving_inspect import roller_test as rt

CFG = os.path.join(os.path.dirname(__file__), '..', 'config', 'roller_test.yaml')


def cfg():
    with open(CFG, encoding='utf-8') as f:
        return yaml.safe_load(f)


class Log:
    def info(self, m):
        pass

    warn = error = info


class Sim:
    """가짜 시계 + 가짜 DR + 바퀴 바닥이 닿는 윗면 top(x). tick(): 로봇 호출마다 불림 (중단 주입)."""
    DR_BASE, DR_FC_MOD_REL, DR_MV_MOD_ABS = 0, 1, 0

    def __init__(self, monkeypatch, top=lambda x: 28.0, tick=None):
        self.c, self.top, self.tick_fn = cfg(), top, tick
        self.o, self.d = self.c['roller']['orient'], self.c['roller']['wheel_from_tcp']
        self.t, self.n = 0.0, 0
        self.force = self.comp = False
        self.goal = None
        self.moves, self.speeds = [], []
        ws = Workspace(**{k: (tuple(v) if isinstance(v, list) else v) for k, v in self.c['workspace'].items()})
        self.robot = r = FakeRobotIO(ws, self.contact_tcp)
        r.pos = [367.0, 0.0, 145.0, 0.0, 180.0, 0.0]
        r.dr, r.posx = self, lambda *a: list(a)
        r._move_stop = self.stop
        movel, probe = r.movel, r.probe_z

        def mv(pos, v, a):
            self.tick()
            assert not (self.force or self.comp), '힘 제어를 켠 채 위치 이동'
            before = list(r.pos)
            movel(pos, v, a)
            self.moves.append((before, list(pos)))
            self.speeds.append(v)

        def pr(x, y, z0, zl, o, p):
            self.tick()
            res = probe(x, y, z0, zl, o, p)
            r.pos = [x, y, z0, *o]          # 실제 probe_z 는 시작 높이로 돌아온다
            return res
        r.movel, r.probe_z = mv, pr
        r.current_pos = self.cur
        monkeypatch.setattr(rt.time, 'sleep', self.sleep)
        monkeypatch.setattr(rt.time, 'monotonic', lambda: self.t)

    def contact_tcp(self, x, y):
        self.probe_y = y
        return rt.wheel_to_tcp([x, y, self.top(x)], self.o, self.d)[2]

    def tick(self):
        self.n += 1
        if self.tick_fn:
            self.tick_fn(self)

    def sleep(self, s):
        self.t += s
        r = self.robot
        if self.goal:
            dx = self.goal[0] - r.pos[0]
            step = min(abs(dx), 5.0 * s)
            r.pos[0] += step if dx > 0 else -step
            if abs(self.goal[0] - r.pos[0]) < 1e-6:
                self.goal = None
        if self.force:
            w = rt.tcp_to_wheel(r.pos, self.d)
            r.pos[2] += self.top(w[0]) - w[2]

    def cur(self):
        return list(self.robot.pos)

    # DR
    def set_ref_coord(self, *a):
        pass

    def task_compliance_ctrl(self, *a):
        self.comp = True
        self.tick()

    def release_compliance_ctrl(self):
        self.comp = False

    def set_desired_force(self, fd, d, time=0, mod=0):
        assert fd[2] < 0 and d == [0, 0, 1, 0, 0, 0]
        self.force = True
        self.tick()
        return 0

    def release_force(self, time=0):
        self.force = False

    def get_tool_force(self, ref):
        self.tick()
        return [0, 0, 5.0 if self.force else 0.4, 0, 0, 0]

    def amovel(self, pos, vel, acc, ref, mod):
        self.goal = list(pos)
        self.tick()
        return 0

    def check_motion(self):
        return 2 if self.goal else 0

    def stop(self):
        self.goal = None


def check_safe(s):
    """옆으로 가는 이동은 벽 위(hover)에서만, 멀리 갈 땐 travel 높이, 먼 쪽(x>590)에서 높이 올리지 않음."""
    for a, b in s.moves:
        wa, wb = rt.tcp_to_wheel(a, s.d), rt.tcp_to_wheel(b, s.d)
        if a[3:] != b[3:]:
            assert max(abs(a[i] - b[i]) for i in range(3)) < 0.01      # 회전은 제자리
            continue
        if max(abs(wa[0] - wb[0]), abs(wa[1] - wb[1])) > 0.05:
            assert min(wa[2], wb[2]) >= 44.5, (wa, wb)
            inside = min(wa[1], wb[1]) > 120 and max(wa[1], wb[1]) < 180      # 인도 안에서 줄 바꿈
            if abs(wa[1] - wb[1]) > 0.05 and not inside:
                assert min(wa[2], wb[2]) >= 129.0, (wa, wb)
        if max(wa[0], wb[0]) > 591:
            assert max(wa[2], wb[2]) < 46, (wa, wb)
    assert not s.force and not s.comp and s.goal is None


def grips(s):
    return [e[1] for e in s.robot.log if e[0] == 'gripper']


def test_tcp_wheel_round_trip():
    c = cfg()['roller']
    tcp = rt.wheel_to_tcp(c['pick'], c['orient'], c['wheel_from_tcp'])
    assert tcp[2] == pytest.approx(43.3 + 52.0, abs=0.05) and abs(tcp[0] - 508.2) < 1.6    # 파트1 tool_frame 값 + 52 (공구가 약 1° 기울어 X 도 1.5 어긋남)
    assert rt.tcp_to_wheel(tcp, c['wheel_from_tcp']) == pytest.approx(c['pick'])


def test_three_rows_measure_twelve_blocks(monkeypatch):
    c = cfg()['lane']

    def top(x):                                                   # 3번째 블록만 1.2 mm 높음
        return 29.2 if c['block_x0'] + 150 <= x < c['block_x0'] + 225 else 28.0
    s = Sim(monkeypatch, top)
    rows = []
    passes = rt.RollerRun(s.robot, s.c, Log(), rows).run(c['order'])
    r = rt.summarize(passes, s.c['lane'])
    assert r['count'] == 12 and r['mean'] == pytest.approx(28.3, abs=0.02) and r['diff'] == {}
    for k in (1, 2, 3):
        assert r['heights'][k] == pytest.approx([28.0, 28.0, 29.2, 28.0], abs=0.02)
        assert passes[k][0][0][0] > 620 and passes[k][0][-1][0] < 393
        assert abs(next(q['y'] for q in rows if q['row'] == k) - c['row_y'][k]) < 0.1
    assert [e for e in s.robot.log if e[0] == 'probe'].__len__() == 3     # 줄마다 한 번
    assert grips(s) == ['open', 'close', 'open', 'close']
    assert len(rt.result_lines(r, s.c['judge'])) == 4
    check_safe(s)


def test_row_without_blocks_is_skipped(monkeypatch):
    s = Sim(monkeypatch)
    flat = s.top
    real = s.contact_tcp
    s.robot.surface = lambda x, y: None if y > 170 else real(x, y)        # 3번 줄에 블록 없음
    r = rt.summarize(rt.RollerRun(s.robot, s.c, Log()).run([2, 3, 1]), s.c['lane'])
    assert flat and r['count'] == 8 and r['heights'][3] == [None] * 4
    check_safe(s)


def test_side_force_stops(monkeypatch):
    s = Sim(monkeypatch)
    z = s.get_tool_force
    s.get_tool_force = lambda ref: [0, 20.0 if s.goal else 0.0, z(ref)[2]]   # 굴리는 중 옆으로 20 N
    with pytest.raises(rt.RollAbort, match='side'):
        rt.RollerRun(s.robot, s.c, Log()).run([1])
    assert grips(s) == ['open', 'close', 'open', 'close']
    check_safe(s)


def test_lane_fits_between_walls():
    ys = cfg()['lane']['row_y'].values()
    assert min(ys) - 12.0 > 113.2 and max(ys) + 12.0 < 193.0              # 바퀴 폭 24, 홈 안쪽 113.1~193.1


def test_dry_run_never_touches(monkeypatch):
    s = Sim(monkeypatch)
    rt.RollerRun(s.robot, s.c, Log()).run([2, 3, 1], dry_run=True)
    assert not any(e[0] == 'probe' for e in s.robot.log) and grips(s)[-1] == 'close'
    over = [b for _, b in s.moves if b[1] > 100]
    assert min(rt.tcp_to_wheel(b, s.d)[2] for b in over) > 44.9
    check_safe(s)


def test_empty_cell_stops_and_returns(monkeypatch):
    s = Sim(monkeypatch, lambda x: 14.0 if x < 512 else 28.0)
    with pytest.raises(rt.RollAbort, match='sink'):
        rt.RollerRun(s.robot, s.c, Log()).run([2])
    assert grips(s) == ['open', 'close', 'open', 'close']
    check_safe(s)


def test_too_high_at_start_aborts(monkeypatch):
    s = Sim(monkeypatch, lambda x: 40.0)
    with pytest.raises(rt.RollAbort):
        rt.RollerRun(s.robot, s.c, Log()).run([2])
    assert grips(s)[-2:] == ['open', 'close']
    check_safe(s)


def test_ctrl_c_anywhere_releases_lifts_and_returns(monkeypatch):
    s = Sim(monkeypatch)
    rt.RollerRun(s.robot, s.c, Log()).run([2])
    total, tried = s.n, 0
    for k in list(range(1, 60)) + list(range(60, total - 40, 97)) + list(range(total - 40, total + 1)):
        def tick(sim, k=k):
            if sim.n == k:
                raise KeyboardInterrupt
        s = Sim(monkeypatch, tick=tick)
        run = rt.RollerRun(s.robot, s.c, Log())
        try:
            run.run([2])
        except KeyboardInterrupt:
            tried += 1
            assert not run.held, k
            assert grips(s) in ([], ['open'], ['open', 'close', 'open'], ['open', 'close', 'open', 'close']), (k, grips(s))
        check_safe(s)
    assert tried > 100


def test_second_ctrl_c_while_returning_stops_in_place(monkeypatch):
    def tick(sim):
        if sim.n == 400:
            raise KeyboardInterrupt
        if sim.n > 400 and len(sim.moves) and rt.tcp_to_wheel(sim.robot.pos, sim.d)[2] > 100:
            sim.n_after = getattr(sim, 'n_after', 0) + 1
            raise KeyboardInterrupt
    s = Sim(monkeypatch, tick=tick)
    stops = []
    s.robot._move_stop = lambda: (stops.append(1), s.stop())
    run = rt.RollerRun(s.robot, s.c, Log())
    with pytest.raises(KeyboardInterrupt):
        run.run([2])
    assert run.held and s.n_after == 1 and len(stops) >= 2


def test_motion_stopped_by_someone_else(monkeypatch):
    def tick(sim):
        if sim.n == 400:
            sim.goal = None                  # 밖에서 정지 명령
    s = Sim(monkeypatch, tick=tick)
    with pytest.raises(rt.RollAbort, match='중간에 멈춤'):
        rt.RollerRun(s.robot, s.c, Log()).run([2])
    check_safe(s)


def test_lift_failure_stays_put(monkeypatch):
    s = Sim(monkeypatch, lambda x: 14.0 if x < 512 else 28.0)
    real = s.robot.movel

    def movel(pos, v, a):
        if rt.tcp_to_wheel(s.robot.pos, s.d)[2] < 30 and s.robot.pos[1] > 100:
            s.robot.log.append(('tried', tuple(pos)))
            raise RuntimeError('movel 실패 (가짜)')
        return real(pos, v, a)
    s.robot.movel = movel
    run = rt.RollerRun(s.robot, s.c, Log())
    with pytest.raises(RuntimeError):
        run.run([2])
    assert run.held and len([e for e in s.robot.log if e[0] == 'tried']) == 1
