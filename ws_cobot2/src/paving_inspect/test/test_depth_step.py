"""합성 깊이 영상으로 단차 계산 확인. 실제 카메라 자료가 아니다."""
import math
import os
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from paving_inspect.depth_step import MISSING, OK, OVER, UNCERTAIN, camera_pose, measure_steps, moved, posx_to_matrix
from paving_inspect.depth_step_node import decode_depth, go_view, load_hand_eye, plan_view, scene

CFG_DIR = os.path.join(os.path.dirname(__file__), '..', 'config')


def load(name):
    with open(os.path.join(CFG_DIR, name), encoding='utf-8') as f:
        return yaml.safe_load(f)


CFG, INSP = load('depth_step.yaml'), load('inspect.yaml')
CELLS, FRAME, BLOCK = scene(INSP, 'upper', [])
BY_ID = {c.cell_id: c for c in CELLS}
K = np.array([[610.0, 0, 424], [0, 610.0, 240], [0, 0, 1]])
SHAPE = (480, 848)
TOP = 27.0


def cam(x=512.0, y=151.7, z=377.0, tilt=1.0):
    """아래를 보는 카메라. 영상 가로 = BASE +X."""
    T = posx_to_matrix([x, y, z, 0, 180 + tilt, 0])
    T[:3, :3] = T[:3, :3] @ np.diag([-1.0, -1.0, 1.0])
    return T


def render(T, dz=None, slope=None, gone=()):
    """dz {칸: 높이 차}, slope {칸: u 방향 기울기}. 바닥은 윗면보다 14 낮다."""
    v, u = np.mgrid[:SHAPE[0], :SHAPE[1]]
    ray = T[:3, :3] @ np.stack([(u.ravel() - K[0, 2]) / K[0, 0], (v.ravel() - K[1, 2]) / K[1, 1], np.ones(u.size)])
    o = T[:3, 3]
    out = (TOP - 14 - o[2]) / ray[2]
    for c in CELLS:
        if c.cell_id in gone:
            continue
        x0, y0 = FRAME.to_base(*c.center_uv)
        a, h = (slope or {}).get(c.cell_id, 0.0), TOP + (dz or {}).get(c.cell_id, 0.0)
        t = (h + a * (o[0] - x0) - o[2]) / (ray[2] - a * ray[0])
        x, y = o[0] + t * ray[0], o[1] + t * ray[1]
        hit = (abs(x - x0) <= BLOCK['length'] / 2) & (abs(y - y0) <= BLOCK['width'] / 2)
        out[hit] = np.minimum(out[hit], t[hit])
    return out.reshape(SHAPE)


def full(depths, T):
    return measure_steps(depths, K, T, CELLS, FRAME, BLOCK, CFG['surface'], CFG['joint'], CFG['level'])


def run(depths, T):
    r = full(depths, T)
    return {c['cell_id']: c for c in r['cells']}, {(j['cell_a'], j['cell_b']): j for j in r['joints']}


def test_flat_all_ok():
    cells, js = run([render(cam())] * 3, cam())
    assert len(js) == 17 and all(j['status'] == OK and abs(j['worst_mm']) < 0.05 for j in js.values())
    assert all(abs(c['dev_mm']) < 0.05 for c in cells.values())


def test_high_block_names_both_cells_and_sign():
    _, js = run([render(cam(), dz={5: 3.0})] * 3, cam())
    for (a, b), j in js.items():
        want = 3.0 if a == 5 else -3.0 if b == 5 else 0.0
        assert abs(j['step_mm'] - want) < 0.05 and j['status'] == (OVER if want else OK)


def test_noise_and_mm_rounding():
    """픽셀 잡음 1 mm, 1 mm 단위 반올림. 실제 D435 의 뭉친 오차는 흉내 내지 않는다."""
    rng = np.random.default_rng(0)
    d = render(cam(), dz={5: 3.0, 8: -1.0})
    _, js = run([np.round(d + rng.normal(0, 1.0, SHAPE)) for _ in range(10)], cam())
    assert abs(js[(5, 8)]['step_mm'] - 4.0) < 0.3 and js[(5, 8)]['status'] == OVER
    assert abs(js[(1, 4)]['step_mm']) < 0.3 and js[(1, 4)]['status'] == OK


def test_hand_eye_error_mostly_cancels():
    """보정이 높이 4 mm, 기울기 0.4° 틀려도 단차는 유지된다."""
    wrong = cam(z=381.0, tilt=1.4)
    cells, js = run([render(cam(), dz={5: 3.0})] * 3, wrong)
    assert abs(js[(5, 8)]['step_mm'] - 3.0) < 0.3 and abs(js[(1, 4)]['step_mm']) < 0.3
    assert all(c['status'] == OK for c in cells.values())


def test_tilted_block_worst_at_joint_end():
    _, js = run([render(cam(), slope={5: 0.08})] * 3, cam())   # 75 mm 에 6 mm
    j = js[(6, 5)] if (6, 5) in js else js[(5, 6)]
    assert abs(j['step_mm']) < 0.1 and abs(j['worst_mm']) > 2.0 and j['status'] == OVER


def test_missing_is_not_a_step():
    cells, js = run([render(cam(), gone=(5,))] * 3, cam())
    assert cells[5]['status'] == MISSING
    assert all(j['status'] == (MISSING if 5 in k else OK) for k, j in js.items())


def test_no_depth_and_blocked_are_uncertain():
    d = render(cam())
    x, y = FRAME.to_base(*BY_ID[5].center_uv)
    c = (np.array([x, y, TOP]) - cam()[:3, 3]) @ cam()[:3, :3]
    u, v = int(610 * c[0] / c[2] + 424), int(610 * c[1] / c[2] + 240)
    for value, why in ((0, 'no_depth'), (250, 'blocked')):
        e = d.copy()
        e[v - 25:v + 25, u - 70:u + 70] = value
        cells, js = run([e] * 3, cam())
        assert cells[5]['status'] == UNCERTAIN and cells[5]['reason'] == why
        assert all(j['status'] == UNCERTAIN for k, j in js.items() if 5 in k)


def test_out_of_view():
    T = cam(x=640)                             # 가까운 줄만 화면 밖
    cells, _ = run([render(T)] * 2, T)
    assert cells[1]['reason'] == 'out_of_view' and cells[8]['status'] == OK


def test_unstable_frames_are_uncertain():
    a, b = render(cam()), render(cam(), dz={5: 2.0})
    _, js = run([a, b] * 5, cam())
    assert js[(5, 8)]['status'] == UNCERTAIN and js[(5, 8)]['reason'] == 'spread'


def test_empty_frames_rejected():
    with pytest.raises(ValueError):
        run([], cam())


def test_camera_pose_uses_flange_plus_length():
    he = np.eye(4)
    he[:3, 3] = [31.6, 78.3, -206.8]
    T = camera_pose([500, 100, 500, 0, 180, 0], 228.0, he)
    assert np.allclose(T[:3, 3], [500 - 31.6, 178.3, 500 - 228 + 206.8])
    mm, deg = moved([0, 0, 0, 0, 180, 0], [3, 4, 0, 0, 179, 0])
    assert math.isclose(mm, 5) and math.isclose(deg, 1, abs_tol=1e-6)


def test_decode_depth_skips_row_padding():
    a = np.arange(12, dtype='<u2').reshape(3, 4)
    m = SimpleNamespace(encoding='16UC1', is_bigendian=0, height=3, width=3, step=8, data=a.tobytes())
    assert (decode_depth(m) == a[:, :3]).all()
    m.encoding = '32FC1'
    with pytest.raises(RuntimeError):
        decode_depth(m)


def test_hand_eye_file_checked(tmp_path):
    with pytest.raises(RuntimeError):
        load_hand_eye(str(tmp_path / 'none.npy'))
    np.save(tmp_path / 'bad.npy', np.ones((4, 4)))
    with pytest.raises(RuntimeError):
        load_hand_eye(str(tmp_path / 'bad.npy'))


def test_scene_lower_and_bad_ids():
    _, f, _ = scene(INSP, 'lower', [3])
    assert math.isclose(f.origin_xy[1], FRAME.origin_xy[1] - 272.71)
    with pytest.raises(ValueError):
        scene(INSP, 'upper', [99])


# ---- 촬영하러 가는 이동 (가짜 로봇)
HAND_EYE = np.array([[-0.9995, 0.0277, -0.0174, 31.5776], [-0.0278, -0.9996, 0.0027, 78.2671],
                     [-0.0173, 0.0032, 0.9998, -206.8128], [0, 0, 0, 1]])


class FakeRobot:
    def __init__(self, z, fail=None):
        self.pos, self.log, self.fail = [400.0, 100.0, z, 0.0, 180.0, 0.0], [], fail

    def ensure_tcp(self, name):
        self.log.append('tcp')
        if self.fail == 'tcp':
            raise RuntimeError('tcp')

    def current_pos(self):
        return self.pos

    def movel(self, p, vel, acc):
        self.log.append(('l', [round(v, 1) for v in p]))
        if self.fail == 'movel':
            raise RuntimeError('movel')
        self.pos = list(p)

    def movej(self, j, vel, acc):
        self.log.append('home')


@pytest.mark.parametrize('area', ['upper', 'lower'])
def test_view_pose_sees_every_cell(area):
    cells, frame, _ = scene(INSP, area, [])
    pose = plan_view(INSP, frame, CFG, HAND_EYE)
    assert 150 < pose[2] < 200                                    # 벽 31, 받침 공구 윗면 117 보다 위
    flange = [pose[0], pose[1], pose[2] + 228.0, *pose[3:]]
    T = camera_pose(flange, 228.0, HAND_EYE)
    for c in cells:
        for su in (-37.5, 37.5):
            for sv in (-12, 12):
                p = (np.array([*frame.to_base(c.center_uv[0] + su, c.center_uv[1] + sv), TOP]) - T[:3, 3]) @ T[:3, :3]
                assert 340 < p[2] < 360 and abs(p[0] / p[2]) < 0.55 and abs(p[1] / p[2]) < 0.25   # D435 컬러 약 69° x 42°


def test_view_outside_workspace_rejected():
    insp = {**INSP, 'workspace': {**INSP['workspace'], 'max_reach': 400}}
    with pytest.raises(ValueError):
        plan_view(insp, FRAME, CFG, HAND_EYE)


def test_go_view_raises_first_then_home():
    v, pose = {**CFG['view'], 'settle_s': 0}, [540.0, 73.0, 170.0, 0.0, 180.0, 0.0]
    low, high = FakeRobot(30.0), FakeRobot(300.0)
    go_view(low, INSP['robot'], v, pose)
    go_view(high, INSP['robot'], v, pose)
    assert low.log == ['tcp', ('l', [400.0, 100.0, 150.0, 0.0, 180.0, 0.0]), 'home', ('l', pose)]
    assert high.log == ['tcp', 'home', ('l', pose)]


@pytest.mark.parametrize('fail, count', [('tcp', 1), ('movel', 2)])
def test_go_view_stops_at_first_failure(fail, count):
    r = FakeRobot(30.0, fail)
    with pytest.raises(RuntimeError):
        go_view(r, INSP['robot'], {**CFG['view'], 'settle_s': 0}, [540.0, 73.0, 170.0, 0.0, 180.0, 0.0])
    assert len(r.log) == count


def test_five_frames_are_enough():
    _, js = run([render(cam(), dz={5: 3.0})] * CFG['camera']['min_frames'], cam())
    assert js[(5, 8)]['status'] == OVER and js[(1, 4)]['status'] == OK


def test_level_absorbs_camera_height_error():
    """12-23 실물처럼 카메라 보정이 높이 12 mm, 기울기 0.8° 틀려도 칸을 찾고 단차를 유지한다."""
    wrong = cam(z=389.0, tilt=1.8)
    r = full([render(cam(), dz={5: 3.0}, gone=(12,))] * 3, wrong)
    assert r['level']['status'] == OK
    st = {c['cell_id']: c['status'] for c in r['cells']}
    assert st.pop(12) == MISSING and set(st.values()) == {OK}
    js = {(j['cell_a'], j['cell_b']): j for j in r['joints']}
    assert abs(js[(5, 8)]['step_mm'] - 3.0) < 0.5 and abs(js[(1, 4)]['step_mm']) < 0.5


def test_empty_bed_is_not_blocks():
    """블록이 하나도 없으면 바닥이 평평해도 블록으로 보지 않는다."""
    r = full([render(cam(), gone=range(1, 13))] * 2, cam())
    assert r['level']['status'] == UNCERTAIN and r['level']['reason'] == 'road_gap'
    assert all(c['status'] == UNCERTAIN for c in r['cells'])


def test_half_missing_uses_upper_plane():
    r = full([render(cam(), gone=(1, 2, 3, 4, 5, 6))] * 2, cam())
    assert [c['status'] for c in r['cells']] == [MISSING] * 6 + [OK] * 6


def test_subset_uses_whole_layout_for_level():
    r = measure_steps([render(cam(), dz={5: 3.0})] * 2, K, cam(), [BY_ID[5], BY_ID[8]], FRAME, BLOCK, CFG['surface'], CFG['joint'],
                      CFG['level'], CELLS)
    assert len(r['cells']) == 2 and len(r['joints']) == 1 and abs(r['joints'][0]['step_mm'] - 3.0) < 0.1
