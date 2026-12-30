"""부분 보수의 고르기를 v2 에 맡기기: 요청 네모, 찍는 자세, 답 가르기, 정지 (12-30)."""
import json
import os
import threading
import time
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
import yaml

from paving_common.geometry import AreaFrame
from paving_inspect.repair_flat import ENDED, REQ_TOPIC, RESULT_TOPIC, FlatLink, rects, request, usable, view_joints
from paving_inspect.repair_scrap import Gap, PushAbort

CFG = yaml.safe_load((Path(__file__).parents[1] / 'config' / 'repair.yaml').read_text(encoding='utf-8'))['flat']
FRAME = AreaFrame((362.0, -158.0), (662.0, -158.0))
BLOCK = {'length': 75.0, 'width': 24.5}
CELLS = [NS(cell_id=i + 1, center_uv=(37.5 + 75 * (i // 3), 12.5 + 25 * (i % 3))) for i in range(12)]      # 가로 3장씩 4줄


def world(gone, missing=()):
    return {'cells': [{'cell_id': c.cell_id, 'status': 'MISSING' if c.cell_id in (*gone, *missing) else 'OK'} for c in CELLS]}


def ends(r):
    return r['center'][0] - r['length'] / 2 - 362, r['center'][0] + r['length'] / 2 - 362


def test_blocks_on_both_sides_are_kept_out_at_the_seen_edge():
    gone = [4, 5, 6]
    region, blocks = rects(Gap(76, 149, -2, 77), CELLS, world(gone), gone, BLOCK, FRAME)
    assert ends(region) == pytest.approx((76, 149)) and region['width'] == 79 and region['center'][1] == pytest.approx(-120.5)
    left, right = map(ends, blocks)
    assert left[1] == pytest.approx(76) and left[0] < 0 and right[0] == pytest.approx(149) and right[1] > 300


def test_row_end_and_empty_cells():
    gone = [1, 2, 3]
    assert [ends(b)[0] for b in rects(Gap(0, 74, 0, 78), CELLS, world(gone), gone, BLOCK, FRAME)[1]] == [pytest.approx(74)]
    _, blocks = rects(Gap(0, 74, 0, 78), CELLS, world(gone, (4, 5, 6)), gone, BLOCK, FRAME)       # 옆 줄도 비었으면 그다음 블록부터
    assert [ends(b)[0] for b in blocks] == [pytest.approx(150)]
    seen = world(gone, (4, 5))                                        # 하나라도 비었다고 확인되지 않으면 블록으로 본다
    seen['cells'][5]['status'] = 'UNCERTAIN'
    assert ends(rects(Gap(0, 74, 0, 78), CELLS, seen, gone, BLOCK, FRAME)[1][0])[0] == pytest.approx(74)


def test_close_view_matches_the_real_run_and_far_cells_fall_back():
    asked, now = [], [-21.4, 37.0, 26.9, 0.3, 116.1, -21.1]

    def ikin(p):
        asked.append(p)
        return [-25.7, 14.4, 70.6, 0.1, 95.1, -25.6]
    q, why = view_joints((396.29, -120.93), CFG, ikin, now)
    assert not why and q[2] == 70.6 and asked[0][:3] == pytest.approx([423.1, -199.7, 214.7], abs=0.1)
    assert view_joints((625.0, -120.0), CFG, ikin, now)[0] is None and len(asked) == 1
    assert view_joints((396.0, -120.0), CFG, lambda p: [300.0] * 6, now)[0] is None
    assert view_joints((396.0, -120.0), CFG, lambda p: None, now)[0] is None
    assert view_joints((396.0, -120.0), CFG, lambda p: -1, now)[0] is None        # DSR_ROBOT2.ikin 이 실패했을 때
    assert 'view' not in request('lower', {}, [], CFG) and request('lower', {}, [], CFG, q)['every'] == 1


def test_answers():
    done = {'state': 'done', 'reason': '합격', 'holding': False, 'blocked': False, 'judged_mm2': 5000}
    assert usable(done) and usable(dict(done, state='failed', reason='더 나아지는 쓸기 없음'))
    assert not usable({'state': 'rejected', 'reason': '영역이 인도 밖', 'holding': False, 'blocked': False})
    assert not usable({'state': 'failed', 'reason': '지도를 쓸 수 없음', 'holding': False, 'blocked': False})
    for bad, held in ((dict(done, holding=True), True), (dict(done, state='failed', blocked=True), False), ({'state': 'rejected', 'reason': '다른 요청 a 을 실행 중'}, False)):
        with pytest.raises(PushAbort) as e:
            usable(bad)
        assert e.value.holding is held


@pytest.fixture
def flat(monkeypatch):
    """가짜 평탄화 노드. answers(요청) 가 돌려주는 답들을 차례로 보낸다."""
    rclpy = pytest.importorskip('rclpy')
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String
    monkeypatch.setenv('ROS_DOMAIN_ID', os.environ.get('FLAT_DOMAIN', '94'))
    ctx = rclpy.Context()
    rclpy.init()
    rclpy.init(context=ctx)
    other, me = rclpy.create_node('fake_flat', context=ctx), rclpy.create_node('fake_repair')
    box = NS(asked=[], answers=lambda d: [], link=None, other=other)
    pub = other.create_publisher(String, RESULT_TOPIC, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on(msg):
        d = json.loads(msg.data)
        box.asked.append(d)
        for m in box.answers(d):
            pub.publish(String(data=json.dumps(dict({'req_id': d['req_id']}, **m))))
            time.sleep(0.05)
    other.create_subscription(String, REQ_TOPIC, on, 10)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(other)
    t = threading.Thread(target=ex.spin, daemon=True)
    t.start()
    box.link = FlatLink(me)
    assert box.link.alive(5.0)
    yield box
    ex.shutdown()
    t.join(2)
    me.destroy_node()
    other.destroy_node()
    rclpy.shutdown()
    rclpy.shutdown(context=ctx)


def test_waits_for_the_last_answer(flat):
    flat.answers = lambda d: [{'state': 'accepted'}, {'req_id': 'x', 'state': 'done'}, {'state': 'running', 'strokes': 1}, {'state': 'done', 'strokes': 2}]
    seen = []
    assert flat.link.run({'kind': 'fix'}, seen.append)['strokes'] == 2
    assert [m['state'] for m in seen] == ['accepted', 'running'] and flat.asked[0]['req_id'].startswith('patch-')


def test_silent_node_is_told_to_stop(flat, monkeypatch):
    monkeypatch.setattr('paving_inspect.repair_flat.LINK_S', 0.5)
    monkeypatch.setattr('paving_inspect.repair_flat.STOP_S', 0.7)
    with pytest.raises(PushAbort, match='답하지 않음'):
        flat.link.run({'kind': 'fix'})
    assert flat.asked[-1]['kind'] == 'stop'


def test_ctrl_c_stops_v2_first(flat):
    flat.answers = lambda d: [{'req_id': flat.asked[0]['req_id'], 'state': 'failed', 'holding': True}] if d['kind'] == 'stop' else [{'state': 'running'}]

    def tell(m):
        raise KeyboardInterrupt
    t = time.monotonic()
    with pytest.raises(KeyboardInterrupt):
        flat.link.run({'kind': 'fix'}, tell)
    assert flat.asked[-1]['kind'] == 'stop' and time.monotonic() - t < 2 and 'failed' in ENDED
