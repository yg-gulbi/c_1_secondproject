"""다짐판 틈 재기(plate_edge)와 경계석·벽·옆 블록에 붙여 다지기(plate_cover, repair_tamp, tamp_flat) 시험.
깊이 영상은 plate_scene.py 가 상자로 만든 가짜다. 실물 사진도, 실제 로봇도 아니다."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(__file__))

import plate_scene as S  # noqa: E402
from paving_common.fake_robot import FakeRobotIO  # noqa: E402
from paving_common.geometry import Workspace  # noqa: E402
from paving_inspect import plate_edge as PE  # noqa: E402
from paving_inspect.plate_cover import EdgeAbort, cover  # noqa: E402
from paving_inspect.repair_scrap import Gap, PushAbort  # noqa: E402
from paving_inspect.repair_tamp import edge_xs, plan_tamp, run_tamp  # noqa: E402
from paving_inspect.tamp_flat import run_tamp_flat, spot_xs  # noqa: E402
from test_depth_step import INSP  # noqa: E402
from test_repair_scrap import CFG as PUSH  # noqa: E402
from test_repair_scrap import FRAME, Hand, Watch, load  # noqa: E402

ECFG = load('plate_edge.yaml')
M = ECFG['measure']
TCFG, FLAT = load('repair_tamp.yaml'), load('tamp_flat.yaml')
ZERO = ECFG['zero_tcp_z']
OFF = (0.0, 1.4)                     # 로봇 = 카메라 + OFF (repair_scrap.yaml pose.offset_xy)
Y_ROBOT = FLAT['areas']['upper']['y']
WALLS = (355.0, 659.0)


def nominal(center, ends=WALLS, width=ECFG['nominal_width_mm']):
    return {'y': (center - width / 2, center + width / 2), 'x': ends, 'walls': WALLS}


class Log:
    def __init__(self):
        self.lines = []

    def info(self, m):
        self.lines.append(m)
    warn = info


# ---- 걷기 (한 줄의 높이에서 끝 찾기)
def prof(values, step=0.25):
    z = np.array(values, float)
    return np.arange(len(z)) * step + step / 2, z


def test_walk_finds_curb_end_then_plate():
    mid, z = prof([31.5] * 30 + [12.0] * 6 + [117.0] * 20)          # 바깥이 왼쪽 (out_sign -1)
    r = PE.walk(mid, z, -1, M)
    assert r['status'] == PE.OK and r['edge'] == pytest.approx(30 * 0.25, abs=0.26) and r['plate'] == pytest.approx(36 * 0.25)
    assert r['edge'] >= 30 * 0.25 and r['plate'] - r['edge'] <= 6 * 0.25        # 바깥 면 끝을 안쪽으로 봄 (틈을 크게 보지 않음)


def test_walk_touch_hidden_and_none():
    mid, z = prof([31.5] * 30 + [117.0] * 20)
    assert PE.walk(mid, z, -1, M)['status'] == PE.TOUCH
    mid, z = prof([31.5] * 30 + [np.nan] * 8 + [117.0] * 20)
    assert PE.walk(mid, z, -1, M)['status'] == PE.HIDDEN
    mid, z = prof([np.nan] * 60)
    assert PE.walk(mid, z, -1, M)['status'] == PE.NONE
    mid, z = prof([31.5] * 60)
    assert PE.walk(mid, z, -1, M)['status'] == PE.NONE


def test_walk_ignores_one_noisy_bin():
    mid, z = prof([31.5] * 20 + [28.0] + [31.5] * 9 + [12.0] * 6 + [117.0] * 20)
    assert PE.walk(mid, z, -1, M)['edge'] == pytest.approx(30 * 0.25, abs=0.26)


# ---- 가짜 깊이 영상에서 재기
YC = Y_ROBOT - OFF[1]                 # 인도 가운데 (카메라 좌표)
SCENE = S.sidewalk(y0=YC - 39.5, y1=YC + 39.5)


def look(x, y, h, grip=(0.0, 0.0), scene=SCENE, ends=WALLS, **kw):
    tcp = (x, y, ZERO + h)
    return PE.measure(*S.shot(tcp, scene, grip, **kw), tcp, nominal(YC, ends), M), S.true_gaps(tcp, grip, YC - 39.5, YC + 39.5, *WALLS)


@pytest.mark.parametrize('x, y, h', [(500.0, YC, 80.0), (500.0, YC + 1.0, 80.0), (500.0, YC - 1.5, 80.0), (500.0, YC, 8.0),
                                     (391.0, YC, 8.0), (622.5, YC, 80.0)])
def test_gaps_are_never_seen_larger_than_they_are(x, y, h):
    """보이는 틈은 실제보다 크게 재지 않고 (닿는 쪽으로 틀리지 않음), 작게 보는 것도 0.6 mm 안."""
    m, (gp, gm, gx0, gx1) = look(x, y, h)
    assert m['sx'] == -1 and m['sy'] == 1                          # 카메라는 판의 +Y, -X 쪽
    truth = {'y_near': gp, 'y_far': gm, 'x_cam': gx0, 'x_far': gx1}
    seen = 0
    for k, t in truth.items():
        g = m[k].get('gap')
        if m[k]['status'] == PE.OK and t < 10:
            seen += 1
            assert t - 0.6 <= g <= t + 0.05, (k, g, t)
    assert seen >= 1


def test_what_each_height_can_see():
    """높이 떠 있으면 반대쪽 경계석·먼 X 끝, 낮으면 카메라 쪽 X 끝. 판에 가린 끝은 닿았다고 하지 않고 hidden."""
    m, _ = look(622.5, YC, 80.0)
    assert m['y_far']['status'] == PE.OK and m['x_far']['status'] == PE.OK and 'width' in m
    m, _ = look(622.5, YC, 8.0)
    assert m['y_far']['status'] == PE.NONE and m['x_far']['status'] == PE.HIDDEN
    m, _ = look(391.0, YC, 80.0)
    assert m['x_cam']['status'] != PE.TOUCH and m['y_far']['status'] == PE.NONE        # 띠가 벽 밖
    m, _ = look(391.0, YC, 8.0)
    assert m['x_cam']['status'] == PE.OK


def test_plate_over_the_curb_is_touch():
    m, (gp, *_) = look(500.0, YC + 2.5, 8.0)
    assert gp < 0 and m['y_near']['status'] == PE.TOUCH and m['y_near']['gap'] == 0.0


def test_plate_unseen_uses_the_tcp():
    """판이 너무 가까워 깊이가 안 나와도 (D435 1280x720 이면 약 280 mm) 판 끝을 TCP 로 계산해 틈을 낸다."""
    m, (gp, *_) = look(500.0, YC, 80.0, min_z=280.0)
    assert m['y_near']['plate_seen'] is False and m['y_near']['gap'] == pytest.approx(gp, abs=0.4)


# ---- 붙이며 다지기 (가짜 로봇)
class Robot:
    def __init__(self):
        self.pos, self.moves = [500.0, Y_ROBOT, 300.0, 0.0, 180.0, 0.0], []

    def movel(self, p, v, a):
        self.pos = list(p)
        self.moves.append(tuple(p))

    def current_pos(self):
        return list(self.pos)


def run_cover(xs, grip=(0.0, 0.0), center=0.0, scene=None, ends=WALLS, dry_run=False, end='end'):
    yc = YC + center
    scene = scene or S.sidewalk(y0=yc - 39.5, y1=yc + 39.5)
    robot, done = Robot(), []

    def see(tag):
        x, y, z = robot.pos[:3]
        return S.shot((x - OFF[0], y - OFF[1], z), scene, grip)

    def tamp_at(x, y, out):
        done.append(S.true_gaps((x - OFF[0], y - OFF[1], 0.0), grip, yc - 39.5, yc + 39.5, *ends))
        out['taps'] = 5
    rec = cover(robot, see, xs, Y_ROBOT, [0.0, 180.0, 0.0], ZERO, ECFG, nominal(YC, ends), OFF, tamp_at, Log(), {}, dry_run,
                lambda s: None, end)
    return rec, done, robot


@pytest.mark.parametrize('grip, center', [((0.0, 0.0), 0.0), ((0.8, -0.6), 0.0), ((-0.5, 0.9), 1.2), ((0.0, 0.0), -1.5)])
def test_cover_touches_nothing_and_leaves_little(grip, center):
    """양 끝 자리만 (X 줄 끝 벽까지). 판을 쥔 자리·인도 가운데가 정해 둔 값과 달라도 틈은 0 보다 크고 1.5 mm 안.
    전에는 Y 양쪽 1.5, X 끝 3.5 mm 가 남았다."""
    xs = spot_xs(list(WALLS), ECFG['target_mm']['end'], 400.0)
    rec, done, _ = run_cover([x + OFF[0] for x in xs], grip, center)
    assert len(done) == 4 and [s['pass'] for s in rec['spots']] == ['near', 'far', 'near', 'far']
    near = [d[0] for d in done[0::2]]
    far = [d[1] for d in done[1::2]]
    assert all(0.2 <= g <= 1.0 for g in near) and all(0.2 <= g <= 1.2 for g in far), (near, far)
    assert 0.2 <= done[0][2] <= 1.6 and 0.2 <= done[2][3] <= 1.0                   # -X 끝은 낮게 내려가서, +X 끝은 높이 떠서 맞춤
    assert all(min(d) > 0 for d in done)
    assert all(t['how'] != 'fixed' for t in rec['edge'] if t['stage'] == 'hi')


def test_cover_dry_run_only_hovers_and_records():
    rec, done, robot = run_cover([500.0], dry_run=True)
    assert done == [] and len(rec['spots']) == 2 and all('gaps' in s for s in rec['spots'])
    assert min(p[2] for p in robot.moves) == pytest.approx(ZERO + ECFG['low_mm'])     # 낮은 곳보다 내려가지 않음


def test_cover_stops_when_the_curb_seems_far_off():
    """대략 자리가 크게 틀려 판을 한계보다 옮겨야 하면 멈춘다 (경계석을 잘못 본 것)."""
    with pytest.raises(EdgeAbort):
        run_cover([500.0], center=6.0)


def test_cover_without_camera_view_keeps_the_old_spot():
    """경계석이 아무것도 안 보이면 (빈 사진) 정한 자리에서 한 번만 다지고 반대쪽은 건너뜀."""
    robot, done = Robot(), []

    def see(tag):
        return [np.zeros(S.SIZE, np.float32)], S.K, S.camera(robot.pos[:3])
    log = Log()
    rec = cover(robot, see, [500.0], Y_ROBOT, [0.0, 180.0, 0.0], ZERO, ECFG, nominal(YC), OFF,
                lambda x, y, o: done.append((x, y)), log, {}, False, lambda s: None)
    assert done == [(500.0, Y_ROBOT)] and rec['spots'][1]['skipped'] and any('건너뜀' in q for q in log.lines)


# ---- 07: 빈 자리 양 끝의 블록에 붙여 다짐
def test_repair_tamp_covers_the_slot_between_blocks():
    """카메라-로봇 차이가 0 인 경우 (plan_tamp 가 본 인도 가운데를 정해 둔 Y 와 비교하므로 시험 화면을 거기에 맞춤)."""
    off, yc = (0.0, 0.0), Y_ROBOT + 1.2
    plan = plan_tamp({'bed': np.full((30, 40), -15.0), 'gap': Gap(224.0, 299.0, 0.0, 80.0),
                      'short': False, 'short_mm': 0.0, 'mean_off_mm': -0.3, 'top_off_mm': TCFG['zero']['camera_off_mm']},
                     FRAME, TCFG, list(off), Y_ROBOT)
    a, b = plan['ends_x']
    scene = S.sidewalk(y0=yc - 39.5, y1=yc + 39.5, blocks=((WALLS[0], a), (b, WALLS[1])))
    xs = edge_xs(plan, ECFG, TCFG, FLAT['wall_x'])
    assert len(xs) == 2 and xs[0] == pytest.approx(a + 35.8) and b > WALLS[1] and xs[1] == pytest.approx(FLAT['wall_x'][1] - 35.8)
    b = min(b, WALLS[1])                                                    # 줄 끝 칸: +X 끝은 벽
    ws = Workspace(**{k: tuple(v) if isinstance(v, list) else v for k, v in INSP['workspace'].items()})
    zero = TCFG['zero']['tcp_z']
    robot = FakeRobotIO(ws, lambda x, y: zero - 15.0, tap_force=40.0)
    robot.pos = [540.0, 72.0, 170.0, 0.0, 180.0, 0.0]
    probes = []

    def see(tag):
        return S.shot(tuple(robot.pos[:3]), scene)
    orig = robot.probe_z

    def probe(x, y, *rest):
        probes.append(S.true_gaps((x, y, 0.0), (0.0, 0.0), yc - 39.5, yc + 39.5, a, b))
        return orig(x, y, *rest)
    robot.probe_z = probe
    out = run_tamp(robot, Hand(robot.log), Watch(robot), plan, TCFG, PUSH, FLAT, Log(), sleep=lambda s: None,
                   edge={'see': see, 'cfg': ECFG, 'offset': list(off), 'nominal': nominal(Y_ROBOT, (a, b))})
    tamped = probes[0::2]                                                   # 두드리기 전 재기만 (뒤의 재기는 같은 자리)
    assert len(tamped) == 4 and out['taps'] == 4 * FLAT['tap']['count'] and 'plate_settle_mm' in out
    assert all(min(g) > 0 for g in tamped), tamped                          # 경계석·옆 블록 어디에도 닿지 않음
    assert max(tamped[0][0], tamped[2][0]) <= 1.0 and max(tamped[1][1], tamped[3][1]) <= 1.5      # 블록 옆 경계석은 단이 2.5 뿐이라 조금 더 남김
    assert tamped[0][2] <= 1.6 and tamped[2][3] <= 1.3                      # 양 끝 블록까지 (전에는 2.5 씩)
    assert len(out['edge']) >= 8 and [q[0] for q in robot.log if q[0] in ('open', 'close')][-1] == 'open'


def test_repair_tamp_edge_too_high_to_look_stops_before_picking():
    plan = {'xy': [700.0, 600.0], 'ends_x': [660.0, 740.0], 'orient': [0.0, 180.0, 0.0], 'top_off_mm': TCFG['zero']['camera_off_mm']}
    robot = FakeRobotIO(None, None)
    with pytest.raises(PushAbort, match='edge:=false|멂'):
        run_tamp(robot, Hand(robot.log), None, plan, TCFG, PUSH, FLAT, Log(),
                 edge={'see': None, 'cfg': ECFG, 'offset': list(OFF), 'nominal': nominal(YC)})
    assert not [q for q in robot.log if q[0] in ('open', 'close')]


# ---- 04: 인도 전체
def test_tamp_flat_edge_two_passes_per_spot():
    cfg = dict(FLAT, step_mm=400.0)
    ws = Workspace(**{k: tuple(v) if isinstance(v, list) else v for k, v in FLAT['workspace'].items()})
    bed_tcp = FLAT['bed_z'] + FLAT['tamper']['plate_offset_mm']
    robot = FakeRobotIO(ws, lambda x, y: bed_tcp)
    robot.pos = [400.0, 0.0, 300.0, 0.0, 180.0, 0.0]

    def see(tag):
        x, y, z = robot.pos[:3]
        return S.shot((x - OFF[0], y - OFF[1], z), SCENE)
    rows = run_tamp_flat(robot, cfg, ['upper'], log=Log(), sleep=lambda s: None,
                         edge={'upper': {'see': see, 'cfg': ECFG, 'offset': list(OFF), 'nominal': nominal(YC)}})
    assert [(r['spot'], r['pass']) for r in rows] == [(1, 'near'), (1, 'far'), (2, 'near'), (2, 'far')]
    assert all(r.get('taps') for r in rows)
    ys = sorted({round(r['y'], 1) for r in rows})
    assert len(ys) >= 2 and ys[-1] - ys[0] > 1.0                            # Y 로 옮겨 두 번
    gaps = [S.true_gaps((r['x'] - OFF[0], r['y'] - OFF[1], 0.0), (0.0, 0.0), YC - 39.5, YC + 39.5, *WALLS) for r in rows]
    assert all(min(g) > 0 for g in gaps) and max(gaps[0][0], gaps[1][1]) <= 1.2


def test_tamp_flat_without_edge_is_unchanged():
    ws = Workspace(**{k: tuple(v) if isinstance(v, list) else v for k, v in FLAT['workspace'].items()})
    bed_tcp = FLAT['bed_z'] + FLAT['tamper']['plate_offset_mm']
    robot = FakeRobotIO(ws, lambda x, y: bed_tcp)
    rows = run_tamp_flat(robot, FLAT, ['upper'], log=Log())
    assert len(rows) == len(spot_xs(FLAT['wall_x'], FLAT['wall_margin_mm'], FLAT['step_mm'])) and all(r['y'] == Y_ROBOT for r in rows)
