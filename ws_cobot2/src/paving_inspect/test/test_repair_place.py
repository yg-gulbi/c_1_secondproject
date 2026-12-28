"""합성 도로 영상으로 빈자리 찾기, 가짜 로봇으로 도로에 놓기 확인. 실제 로봇이 아니다."""
import copy

import numpy as np
import pytest

from paving_common.robot_io import ProbeResult
from paving_inspect.repair_lift import LiftAbort, run_lift
from paving_inspect.repair_place import PlaceError, find_spot, placed_height, plan_place, usual_face
from test_depth_step import CFG as DEPTH, INSP, K, SHAPE, cam
from test_repair_lift import CFG, FRAME, GRIP_Z, PLAN, Hand, Log, Robot

LEVEL, C = DEPTH['level'], CFG['place']
FACE, UP = LEVEL['seen_z'], CFG['move']['travel_z']
T = cam(*C['view_xy'])
ROAD = FACE - 2.0                                    # 도로는 블록 윗면보다 2 낮음


def shot(boxes=(), blind=(), road=ROAD, T=T):
    """도로 (X 390~685, Y -62~90) 와 그 밖 8 mm 낮은 곳. boxes: (x0, x1, y0, y1, 도로 위 높이)."""
    v, u = np.mgrid[:SHAPE[0], :SHAPE[1]]
    ray = T[:3, :3] @ np.stack([(u.ravel() - K[0, 2]) / K[0, 0], (v.ravel() - K[1, 2]) / K[1, 1], np.ones(u.size)])
    d = np.full(u.size, 1e9)
    for x0, x1, y0, y1, z in [(-1e9, 1e9, -1e9, 1e9, road - 8), (390, 685, -62, 90, road)] + [(*b[:4], road + b[4]) for b in boxes]:
        s = (z - T[2, 3]) / ray[2]
        x, y = T[0, 3] + s * ray[0], T[1, 3] + s * ray[1]
        d = np.where((x > x0) & (x < x1) & (y > y0) & (y < y1), np.minimum(d, s), d)
    for x0, x1, y0, y1 in blind:
        s = (road - T[2, 3]) / ray[2]
        x, y = T[0, 3] + s * ray[0], T[1, 3] + s * ray[1]
        d[(x > x0) & (x < x1) & (y > y0) & (y < y1)] = 0
    rng = np.random.default_rng(1)
    return [np.where(d > 0, d + rng.normal(0, 0.4, d.shape), 0).reshape(SHAPE) for _ in range(4)]


def spot(kind='H', near_x=620.0, **kw):
    return find_spot(shot(**kw), K, T, FRAME, kind, near_x, CFG, LEVEL)


def test_empty_road_takes_the_place_next_to_the_hole():
    h, v = spot(), spot('V')
    assert h['xy'] == pytest.approx([620.0, 15.0], abs=2.0) and v['xy'] == pytest.approx([620.0, 15.0], abs=2.0)
    assert h['road_mm'] == pytest.approx(-2.0, abs=0.3)
    assert spot(near_x=700.0)['xy'][0] < 685 - 37.5 - 3        # 도로 끝에서는 안쪽으로


@pytest.mark.parametrize('box', [(580, 660, -25, 55, 15.0), (600, 615, 0, 20, 6.0), (618, 624, 10, 16, 5.0)])
def test_keeps_off_blocks_already_there(box):
    x, y = spot(boxes=[box])['xy']
    assert x + 37.5 + 3 < box[0] or x - 37.5 - 3 > box[1]


def test_finger_side_and_tall_things():
    x, _ = spot(boxes=[(610, 630, 60, 85, 8.0)])['xy']         # 블록 자리는 비었지만 손가락이 닿는 곳
    assert abs(x - 620) > 10 + 10.2
    x, _ = spot(boxes=[(560, 575, -20, 20, 50.0)])['xy']       # 그리퍼 몸통이 닿을 높은 물건
    assert min(abs(x - 560), abs(x - 575)) > 68


def test_road_without_the_board_is_lower():
    s = spot(road=FACE - 17.0)                                 # 12-24 18:43 까지의 실물 높이
    assert s['road_mm'] == pytest.approx(-17.0, abs=0.3)
    x, _ = spot(boxes=[(560, 700, -62, 90, 14.0)])['xy']       # 판이 일부에만 있으면 판의 끝을 걸치지 않음
    assert x + 37.5 < 560 or x - 37.5 > 560


def test_says_what_is_in_the_way():
    """12-24 20:08 실물: 도로 위쪽 절반에 블록 두께의 긴 것이 놓여 남은 폭이 72 mm."""
    with pytest.raises(PlaceError, match=r'평평한 곳이 없음.*Y 1[5-7]~8[78], 도로 위 1[56] mm'):
        spot(road=FACE - 16.0, boxes=[(380, 690, 16, 92, 15.5)])


def test_no_place():
    with pytest.raises(PlaceError, match='빈 자리'):
        spot(boxes=[(x, x + 12, -10, 40, 15.0) for x in range(400, 690, 60)])
    with pytest.raises(PlaceError, match='안 보임'):
        spot(blind=[(380, 700, -70, 60)])
    x, _ = spot(blind=[(600, 640, -20, 40)])['xy']             # 안 보이는 곳은 비었다고 보지 않음
    assert abs(x - 620) > 20 + 37.5 - 0.5
    with pytest.raises(PlaceError, match='도로 높이'):
        spot(road=FACE - 30)


def test_height_from_the_two_pictures():
    plan = {**PLAN, 'dev_mm': {6: -1.0, 5: 1.5, 4: 0.0}}
    s = plan_place(shot(), K, T, FRAME, plan, usual_face(cam(504, 154), LEVEL), cam(504, 154), CFG, LEVEL)
    assert s['road_from_top_mm'] == pytest.approx(-3.5, abs=0.3)                    # 닿을 블록은 면보다 1.5 높고 도로는 2 낮음
    assert s['tcp_from_grip_mm'] == pytest.approx(-3.5 + 15.0 + 2.5, abs=0.3)       # 가장 낮은 6번 바닥이 먼저 닿음


def test_placed_height():
    s = spot()
    x, y = s['xy']
    assert placed_height(shot(boxes=[(x - 37, x + 37, y - 37, y + 37, 15.0)]), K, T, FRAME, s, LEVEL) == pytest.approx(15.0, abs=0.4)
    assert placed_height(shot(), K, T, FRAME, s, LEVEL) == pytest.approx(0.0, abs=0.4)


# ---- 동작
SPOT = {'xy': [600.0, 15.0], 'road_mm': -2.0, 'road_from_top_mm': -2.0, 'tcp_from_grip_mm': 13.0}
ROAD_Z = GRIP_Z + 13.0


class RoadRobot(Robot):
    """road: 도로에서 닿는 TCP Z. None 이면 안 닿음."""

    def __init__(self, road=ROAD_Z):
        super().__init__()
        self.road = road

    def probe_z(self, x, y, z0, z1, orient, p):
        if [x, y] != SPOT['xy']:
            return super().probe_z(x, y, z0, z1, orient, p)
        self.log.append(('road', round(z0, 1), round(z1, 1)))
        self.pos = [x, y, z0, *orient]
        return ProbeResult(False, reason='below_limit') if self.road is None else ProbeResult(True, self.road, 'contact')


def go(r, hand=None, **kw):
    out, log = {}, Log()
    run_lift(r, hand or Hand(r), PLAN, CFG, INSP['probe'], log, sleep=lambda s: None, out=out, spot=SPOT, **kw)
    return out


def moves_sideways_high(r):
    m = [q[1] for q in r.log if q[0] == 'movel']
    return all(min(a[2], b[2]) >= UP - 0.01 for a, b in zip(m, m[1:]) if a[:2] != b[:2])


def test_places_on_the_road_at_contact_height():
    r = RoadRobot(ROAD_Z + 1.2)
    out = go(r)
    assert out['where'] == 'road' and out['place_z'] == pytest.approx(ROAD_Z + 1.2, abs=0.01)
    last = [q for q in r.log if q[0] == 'open'][-1]
    assert last[2] == pytest.approx(ROAD_Z + 1.2, abs=0.1) and r.pos[:3] == [*SPOT['xy'], UP] and moves_sideways_high(r)


@pytest.mark.parametrize('road', [None, ROAD_Z + 12.0])
def test_strange_road_height_brings_the_blocks_back(road):
    r = RoadRobot(road)
    out = go(r)
    assert out['where'] == 'back' and '도로에 닿은 높이' in out['road_error']
    last = [q for q in r.log if q[0] == 'open'][-1]
    assert last[2] == pytest.approx(GRIP_Z, abs=0.1) and r.pos[:2] == PLAN['xy'] and moves_sideways_high(r)


def test_block_lost_on_the_way_up():
    class Loses(Hand):
        def width(self):                                     # 20 mm 들었을 때는 정상, 옮길 높이에서 빠짐
            return self.w if self.robot.pos[2] < 100 else 60.0
    r = RoadRobot()
    with pytest.raises(LiftAbort) as e:
        go(r, Loses(r))
    assert e.value.holding and 'road' not in [q[0] for q in r.log] and r.pos[:2] == PLAN['xy']


def test_dry_run_looks_at_both_places_without_gripping():
    r = RoadRobot()
    go(r, dry_run=True)
    assert [q[0] for q in r.log if q[0] != 'movel'] == ['close'] and moves_sideways_high(r)
    low = [q[1] for q in r.log if q[0] == 'movel' and q[1][2] < UP - 1]
    assert [list(q[:2]) for q in low] == [PLAN['touch_xy'], SPOT['xy']] and min(q[2] for q in low) > CFG['touch']['expect_z'] + 20


def test_config_is_consistent():
    c = copy.deepcopy(C)
    wide = CFG['grip']['open_mm'] / 2 + CFG['finger']['thick_mm'] + c['margin_mm']
    assert 2 * wide < c['y_range'][1] - c['y_range'][0] and c['above_mm'] > c['touch_tol_mm'] + CFG['check']['stop_above_mm']
