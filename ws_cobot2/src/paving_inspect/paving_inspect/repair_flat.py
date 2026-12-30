"""07-2 블록을 뺀 자리를 평탄화 v2 (paving_flatten flatten_serve) 에 맡겨 고르기 (12-30 사용자 "부분보수도 V2방식으로"). 길이 mm.

보수 노드는 빈 자리와 남은 블록의 네모를 /paving/flat_request 로 보내고 /paving/flat_result 의 마지막 답을 기다린다.
스크래퍼 집기, 찍기, 쓸기, 반납은 모두 v2 가 한다. 그동안 보수 노드는 로봇에 명령을 보내지 않는다.
  목표 높이는 주지 않는다: v2 가 처음 찍은 자리의 평균으로 고른다 (자갈이 모자라거나 남는지는 보수 노드의 판정이 앞뒤로 본다).
  네모는 카메라로 본 자리 그대로다. 두 노드가 같은 T_gripper2camera.npy 를 쓰므로 카메라-로봇 차이(offset_xy)를 더하지 않는다.
  req_id 는 "patch-" 로 시작한다: HMI 와 기록이 ② 전체 평탄화 결과로 세지 않는다.
설정: config/repair.yaml 의 flat.
"""
import json
import math
import time

from .pattern_cells import cell_size
from .repair_scrap import PushAbort

REQ_TOPIC, RESULT_TOPIC = '/paving/flat_request', '/paving/flat_result'
ENDED = ('done', 'rejected', 'failed')
LINK_S = 5.0                       # 요청 뒤 이 안에 받았다는 답이 와야 함
STOP_S = 3.0                       # Ctrl+C 뒤 v2 가 멈췄다는 답을 기다리는 시간. 그 뒤에는 보수 노드가 직접 정지 명령을 보낸다
WIDE = 100.0                       # 블록 네모의 폭. 인도(80)를 넘게 덮는다
REACH, WRIST = 757.0, 214.0        # 팔을 이보다 멀리 펴지 않음 (paving_flatten stroke_node.top 과 같은 식)


def rects(gap, cells, res, gone, block, frame):
    """(고를 네모, 피할 블록 네모들). 네모는 BASE 의 가운데·길이·폭·각도. gap: see_bed 의 빈 자리.
    비었다고 확인된 칸만 블록이 없는 것으로 본다. 경계는 사진으로 잰 그대로: 당겨 잡으면 블록 옆에 자갈 턱이 남는다 (12-30 v2 실기)."""
    empty = {c['cell_id'] for c in res['cells'] if c['status'] == 'MISSING'} | set(gone)
    mid_v, mid_u, left, right = (gap.v0 + gap.v1) / 2, (gap.u0 + gap.u1) / 2, [], []
    for c in cells:
        if c.cell_id not in empty:
            u, half = c.center_uv[0], cell_size(c, block)[0] / 2
            (left if u < mid_u else right).append((u - half, u + half))

    def rect(u0, u1, width):
        x, y = frame.to_base((u0 + u1) / 2, mid_v)
        return {'center': [round(x, 2), round(y, 2)], 'length': round(u1 - u0, 2), 'width': round(width, 2), 'yaw': round(frame.yaw_deg, 3)}
    out = []
    if left:                       # 바로 옆 블록이면 사진의 경계까지, 떨어져 있으면 그 블록 끝까지
        end = max(b for _, b in left)
        out.append(rect(min(a for a, _ in left) - 15.0, gap.u0 if end > gap.u0 - 12.0 else end, WIDE))
    if right:
        end = min(a for a, _ in right)
        out.append(rect(gap.u1 if end < gap.u1 + 12.0 else end, max(b for _, b in right) + 15.0, WIDE))
    return rect(gap.u0, gap.u1, gap.v1 - gap.v0), out


def request(area, region, exclude, cfg, view=None):
    d = {'kind': 'fix', 'area': area, 'region': region, 'exclude': exclude, 'last': int(cfg['last']), 'every': int(cfg['every']), 'dig': float(cfg['dig'])}
    return dict(d, view=[round(float(q), 2) for q in view]) if view is not None else d


def view_joints(center, cfg, ikin, now):
    """빈 자리를 바로 위에서 찍을 관절각과, 안 되면 그 이유. ikin(posx) → 관절각 6개, 못 구하면 None 이나 -1. now: 지금 관절각."""
    c = cfg['close']
    x, y, z = (float(p + d) for p, d in zip((*center, 0.0), c['offset']))
    if math.sqrt(max(REACH ** 2 - x * x - y * y, 0.0)) - WRIST < z:
        return None, '먼 자리라 팔이 안 닿음'
    q = ikin([x, y, z, *map(float, c['orient'])])
    if q is None or isinstance(q, int) or len(q) != 6 or not all(math.isfinite(v) for v in q):
        return None, '관절각을 못 구함'
    far = max(abs(a - b) for a, b in zip(q, now))
    if far > c['turn_max']:
        return None, f'관절이 {far:.0f}도나 돌아야 함'
    return [float(v) for v in q], ''


def usable(m):
    """v2 가 끝까지 하고 잰 답이면 True, 아무것도 못 했으면 False (부른 쪽이 전처럼 직접 민다). 로봇을 이어서 움직이면 안 되는 답은 PushAbort."""
    why = m.get('reason') or m['state']
    if m.get('holding') or m.get('blocked'):
        raise PushAbort(f"v2 평탄화가 멈춤: {why}. " + ('스크래퍼를 쥐고 있음. 치우고 ' if m.get('holding') else '로봇과 스크래퍼를 확인하고 ')
                        + 'HMI 를 껐다 켤 것 (평탄화 노드가 새로 켜져야 함)', bool(m.get('holding')))
    if m['state'] == 'rejected' and 'holding' not in m:       # 다른 요청을 하는 중이거나, 앞에서 멈춘 채 사람을 기다리는 중
        raise PushAbort(f'평탄화 노드가 요청을 받지 않음: {why}')
    return m['state'] != 'rejected' and 'judged_mm2' in m


class FlatLink:
    """보수 노드 안에서 v2 에 요청 하나를 보내고 마지막 답을 받는다."""

    def __init__(self, node):
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import String
        self.node, self.String, self.got = node, String, []
        self.pub = node.create_publisher(String, REQ_TOPIC, 10)
        self.sub = node.create_subscription(String, RESULT_TOPIC, self._on, QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _on(self, msg):
        try:
            m = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(m, dict):
            self.got.append(m)

    def _spin(self, s=0.1):
        import rclpy
        rclpy.spin_once(self.node, timeout_sec=s)

    def _send(self, d):
        self.pub.publish(self.String(data=json.dumps(d, ensure_ascii=False)))

    def alive(self, wait_s=0.0):
        """평탄화 노드가 켜져 있는지."""
        end = time.monotonic() + wait_s
        while not (self.node.count_publishers(RESULT_TOPIC) and self.pub.get_subscription_count()):
            if time.monotonic() >= end:
                return False
            self._spin()
        return True

    def run(self, req, tell=lambda m: None):
        """마지막 답. 답이 없거나 도중에 노드가 꺼지면 PushAbort. Ctrl+C 면 v2 를 세운 뒤 그대로 올린다."""
        rid = f'patch-repair-{time.time_ns() // 1000000}'         # 같은 번호에는 지난 답이 다시 오므로 늘 새 번호
        self.got.clear()
        try:
            self._send(dict(req, req_id=rid))
            t0, heard = time.monotonic(), False
            while True:
                self._spin()
                while self.got:
                    m = self.got.pop(0)
                    if m.get('req_id') != rid:
                        continue
                    heard = True
                    if m.get('state') in ENDED:
                        return m
                    tell(m)
                if not heard and time.monotonic() - t0 > LINK_S:
                    self._stop(rid)                              # 늦게 받아 혼자 움직이지 않게
                    raise PushAbort(f'평탄화 노드가 {LINK_S:.0f}초 안에 답하지 않음 → 노드가 멀쩡한지 볼 것')
                if heard and not self.node.count_publishers(RESULT_TOPIC):     # 길을 계산하는 동안(수십 초)은 조용하므로 소식이 아니라 노드가 있는지로 본다
                    raise PushAbort('평탄화 도중 평탄화 노드가 꺼짐. 로봇이 멈췄는지, 스크래퍼를 쥐고 있는지 볼 것', True)
        except KeyboardInterrupt:
            self._stop(rid)
            raise

    def _stop(self, rid):
        end, sent = time.monotonic() + STOP_S, 0.0
        while time.monotonic() < end:
            if time.monotonic() - sent > 0.5:
                self._send({'req_id': rid + '-stop', 'kind': 'stop'})
                sent = time.monotonic()
            self._spin()
            if any(m.get('state') in ENDED and str(m.get('req_id')).startswith(rid) for m in self.got):
                return
