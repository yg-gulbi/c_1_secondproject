"""다짐판 요청 대기 (tamp_serve, 12-16 chan) 로봇·ROS 없이 시험: 상태가 스크래퍼처럼 나오는지, 정지면 판을 반납하는지."""
import json

from paving_common.fake_robot import FakeRobotIO
from paving_inspect import tamp_serve
from paving_inspect.tamp_serve import TampServer

from test_tamp_flat import WS, bed, cfg, sink


class Pub:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(json.loads(m.data))


class Node:
    def __init__(self):
        self.pub = Pub()

    def create_publisher(self, *a):
        return self.pub

    def create_subscription(self, *a):
        return None


class Log:
    def info(self, m):
        pass

    warn = error = info


def server(robot=None):
    s = bed()
    robot = robot or FakeRobotIO(WS, s, on_tap=sink(s, 1.0))
    robot.ensure_tcp = lambda name: None
    node = Node()
    return TampServer(node, robot, cfg(), Log(), ([0, 0, 90, 0, 90, 0], 30, 30)), node.pub.msgs, robot


def test_run_reports_spots_tool_and_done():
    srv, msgs, robot = server()
    srv.run(7, ['upper'])
    last = msgs[-1]
    assert last['state'] == 'done' and last['id'] == 7 and last['progress'] == 1.0
    assert last['tool'] == '보관' and not last['holding']
    assert [d['spot'] for d in last['done']] == [1, 2, 3, 4, 5, 6]
    assert all(d['settle_mm'] == 1.0 for d in last['done'])
    assert any(m['holding'] and m['tool'] == '사용 중' for m in msgs)            # 쥔 동안 사용 중
    assert any(m.get('spot') == 3 and m['state'] == 'running' for m in msgs)
    assert [m['seq'] for m in msgs] == sorted(m['seq'] for m in msgs)            # seq 는 늘기만


def test_cancel_returns_plate_and_stops():
    srv, msgs, robot = server()
    orig = robot.movel
    n = {'k': 0}

    def movel(pos, v, a):
        n['k'] += 1
        if n['k'] == 12:
            srv.cancel = True                    # 관제 [정지] (다지는 중간)
        return orig(pos, v, a)
    robot.movel = movel
    srv.run(1, ['upper'])
    last = msgs[-1]
    assert last['state'] == 'stopped'
    g = [e[1] for e in robot.log if e[0] == 'gripper']
    assert g == ['open', 'close', 'open', 'close']   # 그래도 판 반납
    assert len(last['done']) < 6


def test_request_parsing_and_busy_ignored():
    srv, msgs, robot = server()

    class M:
        data = json.dumps({'id': 3, 'areas': ['lower', 'bogus']})
    srv.on_req(M)
    assert srv.pending == [(3, ['lower'])]
    srv.st['state'] = 'running'
    srv.on_req(M)
    assert len(srv.pending) == 1
    assert tamp_serve.STATUS_TOPIC == '/paving/tamp_status'


def run_cancelled_at(k_cancel):
    """k_cancel 번째 동작(이동·측정·누르기)이 끝날 때 관제 [정지]. 반환 (서버, 로봇, 이동 목록[(전, 후)])."""
    srv, msgs, robot = server()
    moves, n = [], {'k': 0}

    def hook(name):
        orig = getattr(robot, name)

        def f(*a, **kw):
            before = robot.current_pos()
            out = orig(*a, **kw)
            if name == 'movel':
                moves.append((before, robot.current_pos()))
            n['k'] += 1
            if n['k'] == k_cancel:
                srv.cancel = True
            return out
        setattr(robot, name, f)
    for name in ('movel', 'probe_z', 'tap_down', 'gripper_close'):
        hook(name)
    srv.run(1, ['upper'])
    return msgs, robot, moves, n['k']


def test_cancel_anywhere_lifts_straight_before_moving_sideways():
    """12-16 실기: 홈 안에서 [정지] 되자 판이 거치대로 비스듬히 나가 벽을 침 → 어느 시점이든 Z 먼저."""
    _, _, _, total = run_cancelled_at(10 ** 6)
    travel = cfg()['travel_z'] + cfg()['tamper']['plate_offset_mm']
    stopped = 0
    for k in range(1, total + 1):
        msgs, robot, moves, _ = run_cancelled_at(k)
        for a, b in moves:
            if max(abs(a[0] - b[0]), abs(a[1] - b[1])) > 0.01:
                assert a[2] >= travel - 1.0, (k, a, b)          # 옆으로 가는 이동은 벽 위에서만
        assert [e[1] for e in robot.log if e[0] == 'gripper'] == ['open', 'close', 'open', 'close'], k
        assert not msgs[-1]['holding'] and msgs[-1]['state'] in ('stopped', 'done'), k
        stopped += msgs[-1]['state'] == 'stopped'
    assert stopped > 20


def test_return_passes_over_roller():
    """12-16 실기: 거치대로 돌아가다 세워 둔 롤러를 침 → 판 바닥이 롤러 꼭대기(117)보다 10 mm 넘게 위로 지나감."""
    _, _, moves, _ = run_cancelled_at(10 ** 6)
    off, rack = cfg()['tamper']['plate_offset_mm'], cfg()['tamper']['rack_pose']
    back = [(a, b) for a, b in moves if abs(b[0] - rack[0]) < 0.1 and abs(b[1] - rack[1]) < 0.1 and abs(a[1] - b[1]) > 1][-1]
    assert min(back[0][2], back[1][2]) - off >= 127.0


def test_lift_failure_does_not_go_to_rack():
    srv, msgs, robot = server()
    orig = robot.movel

    def movel(pos, v, a):
        if srv.st['phase'] == 'return':
            robot.log.append(('tried', tuple(pos)))
            raise RuntimeError('movel 실패 (가짜)')
        return orig(pos, v, a)
    robot.movel = movel
    tap = robot.tap_down

    def tap_down(*a, **k):
        srv.cancel = True
        return tap(*a, **k)
    robot.tap_down = tap_down
    srv.run(1, ['upper'])
    tried = [e[1] for e in robot.log if e[0] == 'tried']
    assert len(tried) == 1 and abs(tried[0][1] - 153.11) < 0.01   # 올리기 한 번만, 거치대로는 안 감
    assert msgs[-1]['state'] == 'failed' and msgs[-1]['holding']


def test_tap_log_lines_update_hit_count():
    srv, msgs, _ = server()
    srv.on_log('두드리기 시작 (392.6, 153.1) z 1.00↔2.00, 5회')
    assert msgs[-1]['phase'] == 'press' and (msgs[-1]['press_k'], msgs[-1]['press_n']) == (0, 5)
    srv.on_log('  타격 3/5: 0.80 s, 최대 30.0 N')
    assert (msgs[-1]['press_k'], msgs[-1]['press_n']) == (3, 5) and msgs[-1]['method'] == 'tap'
