"""다짐판 다지기 요청 대기 모드 (12-16 chan, 사용자 "평탄화 공정에 유찬이 탬핑 집어넣자 / 스크래퍼처럼").

스크래퍼(paving_scraper scraper_node)와 같은 방식으로 요청을 받아 다지고 상태를 보낸다.
다지는 동작은 tamp_flat.run_tamp_flat (신유찬 12-15) 을 그대로 부르고, 여기서는 바꾸지 않는다.
  - 로봇 객체를 TampRobot 으로 감싸서 그리퍼 다묾/벌림·이동만 엿보고 (판을 쥐었는지, 지금 X),
  - 로그 줄("두드리기 시작", "타격 k/n" 또는 "누르기 시작", "누르기 k/n", "{인도} {i}번 자리: 판 바닥 a → b")로 단계·결과를 읽는다.

실행:  ros2 run paving_inspect tamp_flat --ros-args -p wait_request:=true
토픽 (std_msgs/String JSON)
  /paving/tamp_request  관제 → 다지기  {"id": 번호, "areas": ["upper", "lower"]}   areas 없으면 ["upper"]
  /paving/tamp_cmd      관제 → 다지기  {"id": 번호, "cmd": "cancel" | "pause" | "resume"}
                        cancel: 다음 이동 전에 멈추고 판을 거치대에 반납 / pause·resume: 다음 이동 전에 멈춤 / 이어서
  /paving/tamp_status   다지기 → 관제  (transient_local, 바뀔 때 + 0.5초마다)
    {"state": "idle"|"running"|"done"|"stopped"|"failed", "id", "seq", "msg", "method": "press"|"tap",
     "tool": "보관"|"집는 중"|"사용 중"|"반납 중", "holding": 판을 쥐고 있음, "gripper_closed",
     "phase": "pick"|"move"|"probe"|"press"|"remeasure"|"return"|null,
     "area", "spot": 이번 인도 자리 번호(1부터), "spots": 인도마다 자리 수, "xs": 자리 X 목록, "y": 인도 가운데 Y,
     "press_k", "press_n": 누르기 k/n, "x": 지금 판 가운데 X (이동 목표),
     "done": [{"area", "spot", "x", "z_before", "z_after", "settle_mm", "push_mm", "peak_force_n", "reason"}],
     "progress": 0~1 (자리 단위), "plate_offset_mm", "bed_z", "rack_pose"}
"""
import json
import re
import threading
import time

from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from paving_inspect.tamp_flat import TampAbort, run_tamp_flat, spot_xs, write_csv
from paving_inspect.tcp_check import check_tcp

REQ_TOPIC = '/paving/tamp_request'
CMD_TOPIC = '/paving/tamp_cmd'
STATUS_TOPIC = '/paving/tamp_status'

SPOT_RE = re.compile(r'(upper|lower) (\d+)번 자리')


class TampCancel(TampAbort):
    """관제 [정지]: 판은 반납한다."""


class TampRobot:
    """RobotIO 를 감싸서 그리퍼·이동만 엿봄. 나머지(probe_z, dr, ws, current_pos ...)는 그대로 넘김."""

    def __init__(self, robot, srv):
        self._r, self._s = robot, srv

    def __getattr__(self, name):
        return getattr(self._r, name)

    def movel(self, pos, vel, acc):
        self._s.before_move(pos)
        return self._r.movel(pos, vel, acc)

    def stop_requested(self):
        return self._s.cancel

    def begin_return(self):
        self._s.st['phase'] = 'return'            # before_move 가 반납 이동을 [정지]로 끊지 않게

    def probe_z(self, *a, **k):
        self._s.set(phase='remeasure' if self._s.st['phase'] == 'press' else 'probe')
        return self._r.probe_z(*a, **k)

    def gripper_open(self, *a, **k):
        s = self._s
        if s.st['holding']:                       # 거치대에 내려놓음
            s.set(holding=False, tool='보관', phase='return', gripper_closed=False)
        else:                                     # 집으러 감
            s.set(tool='집는 중', phase='pick', gripper_closed=False)
        return self._r.gripper_open(*a, **k)

    def gripper_close(self, *a, **k):
        r = self._r.gripper_close(*a, **k)
        s = self._s
        if s.st['phase'] == 'pick' and not s.st['holding']:
            s.set(holding=True, tool='사용 중', gripper_closed=True, phase='move')
        else:
            s.set(gripper_closed=True)            # 반납 뒤 빈손으로 닫아 둠
        return r


class TampLog:
    """run_tamp_flat 로그를 그대로 넘기면서 단계·결과를 읽는다."""

    def __init__(self, log, srv):
        self._l, self._s = log, srv

    def __getattr__(self, name):
        return getattr(self._l, name)

    def info(self, m):
        self._l.info(m)
        self._s.on_log(m)


class TampServer:
    def __init__(self, node, robot, cfg, log, home):
        self.node, self.robot, self.cfg, self.log, self.home = node, robot, cfg, log, home
        self.lock = threading.Lock()
        self.cancel = False
        self.paused = False
        self.rows = []
        self.st = {'state': 'idle', 'id': None, 'seq': 0, 'msg': '요청 대기', 'method': cfg.get('method', 'tap'),
                   'tool': '보관', 'holding': False, 'gripper_closed': False, 'phase': None,
                   'area': None, 'spot': None, 'spots': 0, 'xs': [], 'y': None, 'x': None,
                   'press_k': None, 'press_n': None, 'done': [], 'progress': 0.0, 'areas': [],
                   'plate_offset_mm': float(cfg['tamper']['plate_offset_mm']), 'bed_z': float(cfg['bed_z']),
                   'rack_pose': list(cfg['tamper']['rack_pose'])}
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = node.create_publisher(String, STATUS_TOPIC, qos)
        self.pending = []
        node.create_subscription(String, REQ_TOPIC, self.on_req, 10)
        node.create_subscription(String, CMD_TOPIC, self.on_cmd, 10)
        self.last = 0.0

    # ------------------------------------------------------------------ 상태
    def set(self, **kw):
        with self.lock:
            self.st.update(kw)
            self.st['seq'] += 1
        self.publish()

    def publish(self):
        with self.lock:
            d = json.dumps(self.st, ensure_ascii=False)
        self.pub.publish(String(data=d))
        self.last = time.monotonic()

    def _progress(self):
        n = max(1, self.st['spots'] * max(1, len(self.st['areas'])))
        return min(1.0, len(self.st['done']) / n)

    def on_log(self, m):
        if m.startswith(('누르기 시작', '두드리기 시작')):
            kind = 'press' if m.startswith('누르기') else 'tap'      # 화면 단계 이름은 둘 다 press (HMI 가 그 이름으로 그림)
            self.set(phase='press', press_k=0, press_n=int(self.cfg.get(kind, {}).get('count', 1)))
            return
        k = re.match(r'\s*(?:누르기|타격) (\d+)/(\d+)', m)
        if k:
            self.set(press_k=int(k.group(1)), press_n=int(k.group(2)))
            return
        g = SPOT_RE.search(m)
        if g and ('판 바닥' in m or '건너뜀' in m):      # 자리 하나 끝 (다진 결과 또는 바닥 안 닿음)
            row = next((r for r in reversed(self.rows) if r['area'] == g.group(1) and r['spot'] == int(g.group(2))),
                       None)
            if row is not None:
                keys = ('area', 'spot', 'x', 'z_before', 'z_after', 'settle_mm', 'push_mm', 'peak_force_n', 'reason')
                done = self.st['done'] + [{k: row.get(k) for k in keys}]
                self.st['done'] = done
                self.set(progress=self._progress(), phase='move', msg=f"{'위쪽' if row['area'] == 'upper' else '아래쪽'} "
                         f"인도 {row['spot']}/{self.st['spots']} 자리 다짐"
                         + (f" {row['settle_mm']:+.2f} mm" if row.get('settle_mm') is not None else ''))

    def before_move(self, pos):
        """이동 전: 관제 일시정지면 기다리고, 취소면 판을 쥔 동안 한 번만 TampCancel (반납 이동은 그대로)."""
        while self.paused and not self.cancel:
            self._spin(0.1)
        if self.cancel and self.st['holding'] and self.st['phase'] != 'return':
            self.cancel = False
            self.st['phase'] = 'return'
            raise TampCancel('관제 [정지]')
        # 자리 추적: run_tamp_flat 이 자리마다 rows 에 하나씩 붙인 뒤 그 위로 이동함
        if self.rows and self.st['holding']:
            r = self.rows[-1]
            if (r['area'], r['spot']) != (self.st['area'], self.st['spot']):
                self.set(area=r['area'], spot=r['spot'], y=r['y'], press_k=None, press_n=None, phase='move',
                         msg=f"{'위쪽' if r['area'] == 'upper' else '아래쪽'} 인도 {r['spot']}/{self.st['spots']} 자리")
        self.st['x'] = float(pos[0])
        if time.monotonic() - self.last > 0.5:
            self.publish()

    def _spin(self, t):
        import rclpy
        rclpy.spin_once(self.node, timeout_sec=t)
        if time.monotonic() - self.last > 0.5:
            self.publish()

    # ------------------------------------------------------------------ 요청
    def on_req(self, m):
        try:
            d = json.loads(m.data or '{}')
        except ValueError:
            d = {}
        if self.st['state'] == 'running':
            self.log.warn('다지기 중에 온 요청은 무시합니다')
            return
        areas = [a for a in (d.get('areas') or ['upper']) if a in self.cfg['areas']] or ['upper']
        self.pending.append((d.get('id'), areas))

    def on_cmd(self, m):
        try:
            d = json.loads(m.data or '{}')
        except ValueError:
            return
        c = d.get('cmd')
        if c == 'cancel' and self.st['state'] == 'running':
            self.cancel, self.paused = True, False
            self.log.warn('다지기 취소 요청: 다음 이동 전에 멈추고 판을 반납합니다')
        elif c == 'pause':
            self.paused = True
        elif c == 'resume':
            self.paused = False

    def run(self, rid, areas):
        xs = spot_xs(self.cfg['wall_x'], self.cfg.get('wall_margin_mm', 3.0), self.cfg.get('step_mm', 57.0))
        self.rows = []
        self.cancel = self.paused = False
        with self.lock:
            self.st.update(state='running', id=rid, areas=areas, xs=[round(x, 2) for x in xs], spots=len(xs),
                           done=[], progress=0.0, area=None, spot=None, phase=None, msg='다짐판 집으러 감')
        self.set()
        r = self.cfg['robot']
        try:
            check_tcp(self.robot, r)
            self.robot.movej(*self.home)
            run_tamp_flat(TampRobot(self.robot, self), self.cfg, areas, False, TampLog(self.log, self), self.rows)
            self.robot.movej(*self.home)
            self.set(state='done', phase=None, progress=1.0, tool='보관', holding=False,
                     msg=f"다지기 끝 ({len(self.st['done'])}자리)")
        except TampCancel:
            self.set(state='stopped', phase=None, msg='다지기 정지 (판 반납)')
        except Exception as e:
            self.log.error(f'다지기 중단: {e}')
            self.set(state='failed', phase=None, msg=f'다지기 중단: {e}')
        finally:
            if self.rows:
                self.log.info(f"결과 기록 {write_csv(self.rows, self.cfg.get('log_dir', '~/c1_logs/tamp_flat'))}")

    def serve(self):
        import rclpy
        self.publish()
        self.log.info(f'다지기 요청 대기: {REQ_TOPIC} → 상태 {STATUS_TOPIC}, 명령 {CMD_TOPIC}')
        while rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if self.pending:
                rid, areas = self.pending.pop(0)
                self.pending.clear()
                self.run(rid, areas)
                self.log.info(f'다지기 요청 대기: {REQ_TOPIC}')
            if time.monotonic() - self.last > 0.5:
                self.publish()
