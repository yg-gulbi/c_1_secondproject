"""합성 깊이 영상으로 단차 계산 확인. 실제 카메라 자료가 아니다."""
import copy
import math
import os
import struct
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import yaml

from paving_inspect.depth_step import MISSING, OK, OVER, UNCERTAIN, camera_pose, measure_aligned, measure_steps, moved, posx_to_matrix, result_lines
from paving_inspect.depth_step_view import shown
from paving_inspect.depth_step_node import decode_depth, go_view, load_hand_eye, plan_view, scene
from paving_inspect.pattern_cells import cell_size, pattern_code

CFG_DIR = os.path.join(os.path.dirname(__file__), '..', 'config')


def load(name):
    with open(os.path.join(CFG_DIR, name), encoding='utf-8') as f:
        return yaml.safe_load(f)


CFG, INSP = load('depth_step.yaml'), load('inspect.yaml')
CELLS, FRAME, BLOCK = scene(INSP, 'upper', [])
BY_ID = {c.cell_id: c for c in CELLS}
# 합성 영상은 보정 오차가 없으므로 평소 블록 면도 높이 TOP 의 수평면이다
CFG['level'].update(seen_z=27.0, seen_slope=[0.0, 0.0])
K = np.array([[610.0, 0, 424], [0, 610.0, 240], [0, 0, 1]])
SHAPE = (480, 848)
TOP = 27.0


def cam(x=512.0, y=151.7, z=377.0, tilt=1.0):
    """아래를 보는 카메라. 영상 가로 = BASE +X."""
    T = posx_to_matrix([x, y, z, 0, 180 + tilt, 0])
    T[:3, :3] = T[:3, :3] @ np.diag([-1.0, -1.0, 1.0])
    return T


def render(T, dz=None, slope=None, gone=(), cells=CELLS):
    """dz {칸: 높이 차}, slope {칸: u 방향 기울기}. 바닥은 윗면보다 14 낮다."""
    v, u = np.mgrid[:SHAPE[0], :SHAPE[1]]
    ray = T[:3, :3] @ np.stack([(u.ravel() - K[0, 2]) / K[0, 0], (v.ravel() - K[1, 2]) / K[1, 1], np.ones(u.size)])
    o = T[:3, 3]
    out = (TOP - 14 - o[2]) / ray[2]
    for c in cells:
        if c.cell_id in gone:
            continue
        x0, y0 = FRAME.to_base(*c.center_uv)
        a, h = (slope or {}).get(c.cell_id, 0.0), TOP + (dz or {}).get(c.cell_id, 0.0)
        t = (h + a * (o[0] - x0) - o[2]) / (ray[2] - a * ray[0])
        x, y = o[0] + t * ray[0], o[1] + t * ray[1]
        lu, lv = cell_size(c, BLOCK)
        hit = (abs(x - x0) <= lu / 2) & (abs(y - y0) <= lv / 2)
        out[hit] = np.minimum(out[hit], t[hit])
    return out.reshape(SHAPE)


def full(depths, T, cells=CELLS):
    return measure_steps(depths, K, T, cells, FRAME, BLOCK, CFG['surface'], CFG['joint'], CFG['level'])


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
    far = a.copy()
    far[0, 0] = 65535
    assert decode_depth(SimpleNamespace(**{**vars(m), 'data': far.tobytes()}))[0, 0] == 0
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
    r = measure_steps([render(cam(), dz={5: 3.0}, gone=(12,))] * 3, K, wrong, CELLS, FRAME, BLOCK, CFG['surface'], CFG['joint'],
                      {**CFG['level'], 'seen_z': 39.0})
    assert r['level']['status'] == OK
    st = {c['cell_id']: c['status'] for c in r['cells']}
    assert st.pop(12) == MISSING and set(st.values()) == {OK}
    js = {(j['cell_a'], j['cell_b']): j for j in r['joints']}
    assert abs(js[(5, 8)]['step_mm'] - 3.0) < 0.5 and abs(js[(1, 4)]['step_mm']) < 0.5


def test_empty_bed_is_not_blocks():
    """블록이 하나도 없으면 바닥이 평평해도 블록으로 보지 않는다."""
    r = full([render(cam(), gone=range(1, 13))] * 2, cam())
    assert r['level']['status'] == UNCERTAIN and r['level']['reason'] == 'no_level'
    assert all(c['status'] == UNCERTAIN for c in r['cells'])


def test_one_line_of_blocks_uses_the_slope_from_the_wide_photo():
    """12-30 20:48 실제: 첫 가로 줄을 빼고 그 위에서 찍으니 한 줄로 선 세로 블록만 보여 no_level. 넓게 찍은 사진의 기울기를 주면 찾는다."""
    cells = scene(INSP, 'upper', [], 'HHHVVVVVVHHH', CFG['layout'])[0]
    gone = (1, 2, 3, 10, 11, 12)
    shot = [render(cam(), dz={7: 1.0}, gone=gone, cells=cells)] * 2
    look = lambda shots, **more: measure_steps(shots, K, cam(), cells, FRAME, BLOCK, CFG['surface'], CFG['joint'], {**CFG['level'], **more}, cells)
    assert look(shot)['level']['reason'] == 'no_level'
    r = look(shot, line_slope=0.0)
    assert r['level']['status'] == OK, r['level']
    dev = {c['cell_id']: c['dev_mm'] for c in r['cells'] if c['status'] == OK}
    assert set(dev) == {4, 5, 6, 7, 8, 9} and abs(dev[7] - 1.0) < 0.6 and abs(dev[5]) < 0.5
    assert look([render(cam(), gone=range(1, 13), cells=cells)] * 2, line_slope=0.0)['level']['status'] == UNCERTAIN      # 빈 바닥은 그대로 거절


def test_half_missing_uses_upper_plane():
    r = full([render(cam(), gone=(1, 2, 3, 4, 5, 6))] * 2, cam())
    assert [c['status'] for c in r['cells']] == [MISSING] * 6 + [OK] * 6


def test_subset_uses_whole_layout_for_level():
    r = measure_steps([render(cam(), dz={5: 3.0})] * 2, K, cam(), [BY_ID[5], BY_ID[8]], FRAME, BLOCK, CFG['surface'], CFG['joint'],
                      CFG['level'], CELLS)
    assert len(r['cells']) == 2 and len(r['joints']) == 1 and abs(r['joints'][0]['step_mm'] - 3.0) < 0.1


# ---- 패턴 배치 (12-24 실물에서 나온 문제 1)
P1, P3 = (scene(INSP, 'upper', [], p, CFG['layout'])[0] for p in ('1', '3'))


def pairs(cells, T=None, **kw):
    r = full([render(T or cam(), cells=cells, **kw)] * 3, T or cam(), cells)
    return {c['cell_id']: c for c in r['cells']}, {(j['cell_a'], j['cell_b']): j for j in r['joints']}


def test_pattern_places_match_team_layout():
    """jhk bed.py layout() 을 인도 경계 355~659, 115~194 로 계산한 값."""
    xy = {c.cell_id: tuple(round(q, 1) for q in FRAME.to_base(*c.center_uv)) for c in P1}
    assert [xy[i] for i in (1, 2, 3)] == [(367.7, 154.5), (392.4, 154.5), (417.1, 154.5)]
    assert [xy[i] for i in (4, 5, 6)] == [(467.3, 181.3), (467.3, 156.6), (467.3, 131.9)]
    assert xy[7] == (517.5, 154.5) and xy[12] == (617.1, 131.9)


def test_pattern_joints_are_real_neighbours():
    _, js = pairs(P1)
    assert set(js) == {(1, 2), (2, 3), (3, 4), (3, 5), (3, 6), (5, 4), (6, 5), (4, 7), (5, 7), (6, 7), (7, 8), (8, 9),
                       (9, 10), (9, 11), (9, 12), (11, 10), (12, 11)}
    assert all(j['status'] == OK and abs(j['worst_mm']) < 0.05 for j in js.values())
    _, js = pairs(P3)
    assert {(1, 4), (2, 4), (3, 4), (4, 5), (8, 9), (9, 10), (9, 12)} <= set(js) and len(js) == 15


@pytest.mark.parametrize('cells, cid, n', [(P1, 2, 2), (P1, 7, 4), (P1, 5, 4), (P3, 6, 2)])
def test_pattern_high_block_only_changes_its_joints(cells, cid, n):
    _, js = pairs(cells, dz={cid: 3.0})
    over = {k for k, j in js.items() if j['status'] == OVER}
    assert over == {k for k in js if cid in k} and len(over) == n
    assert all(abs(abs(js[k]['step_mm']) - 3.0) < 0.05 for k in over)


def test_lower_area_pattern_and_bad_codes():
    c, f, _ = scene(INSP, 'lower', [], 1, CFG['layout'])
    assert [round(q, 1) for q in f.to_base(*c[0].center_uv)] == [369.7, -127.0]
    for bad in ('VH', 'HH', 'VX', '4'):
        with pytest.raises(ValueError):
            pattern_code(bad)
    with pytest.raises(ValueError):                                # 인도보다 긴 패턴
        scene(INSP, 'upper', [], 'HHH' * 5, CFG['layout'])


# ---- 솟은 블록과 가림 (문제 2)
def test_block_stacked_on_top_is_over_not_blocked():
    cells, js = pairs(P1, dz={5: 14.5})
    assert cells[5]['status'] == OK and cells[5]['reason'] == 'high' and abs(cells[5]['dev_mm'] - 14.5) < 0.1
    assert {k for k, j in js.items() if j['status'] == OVER} == {k for k in js if 5 in k}


def test_uneven_thing_on_block_is_blocked():
    """손처럼 울퉁불퉁하거나 크게 기운 것은 같은 높이라도 가린 것으로 본다."""
    c5 = next(c for c in P1 if c.cell_id == 5)
    d = render(cam(), dz={5: 14.0}, cells=P1)
    base = render(cam(), cells=P1)
    v, u = np.nonzero(base - d > 5)
    d[v, u] -= 5 * np.sin(u / 6.0)
    for e in (d, render(cam(), dz={5: 14.0}, slope={5: 0.2}, cells=P1)):
        r = full([e] * 3, cam(), P1)
        assert next(c for c in r['cells'] if c['cell_id'] == c5.cell_id)['reason'] == 'blocked'


# ---- 오차를 감안한 판정 (문제 3)
def test_only_near_limit_is_remeasured():
    """프레임마다 0.5 mm 씩 달라져도 단차가 작으면 OK, 크면 OVER, 2 mm 에 걸치면 재측정."""
    rng = np.random.default_rng(1)
    noise = rng.normal(0, 0.5, 10)
    noise -= np.median(noise)
    for step, want in ((0.2, OK), (2.0, UNCERTAIN), (4.0, OVER)):
        r = full([render(cam(), dz={5: step + n}, cells=P1) for n in noise], cam(), P1)
        j = next(j for j in r['joints'] if (j['cell_a'], j['cell_b']) == (5, 4))
        assert 0.3 < j['spread_mm'] < 0.8 and j['status'] == want
        assert j['reason'] == ('near_limit' if want == UNCERTAIN else None)


# ---- 압축 깊이 (Wi-Fi)
def packed(a, fmt='16UC1; compressedDepth png'):
    ok, png = cv2.imencode('.png', a)
    return SimpleNamespace(format=fmt, data=struct.pack('iff', 0, 0.0, 0.0) + png.tobytes())


def test_compressed_depth_is_lossless():
    a = np.round(render(cam(), dz={5: 3.0})).astype(np.uint16)
    assert (decode_depth(packed(a)) == a).all()


def test_other_compressed_formats_rejected():
    a = np.full((8, 8), 350, np.uint16)
    for m in (packed(a, '32FC1; compressedDepth png'), packed(a, 'rgb8; jpeg compressed bgr8'), packed(a.astype(np.uint8)),
              SimpleNamespace(format='16UC1; compressedDepth rvl', data=bytes(64)), SimpleNamespace(format='16UC1; compressedDepth png', data=b'')):
        with pytest.raises(RuntimeError):
            decode_depth(m)


# ---- 배치 자리 맞추기 (12-24 16:43 실물에서 나온 문제)
def moved_cells(cells, du, dv):
    out = [copy.copy(c) for c in cells]
    for c in out:
        c.center_uv = (c.center_uv[0] + du, c.center_uv[1] + dv)
    return out


def aligned(depths, cells=P1):
    r, placed = measure_aligned(depths, K, cam(), cells, FRAME, BLOCK, CFG['surface'], CFG['joint'], CFG['level'], CFG['align'])
    return r, placed, {(j['cell_a'], j['cell_b']): j for j in r['joints']}


@pytest.mark.parametrize('cells', [P1, P3, CELLS])
@pytest.mark.parametrize('du, dv', [(5, -4), (-6, 3), (0, 0), (11, -5)])
def test_shifted_layout_is_found(cells, du, dv):
    r, placed, js = aligned([render(cam(), dz={5: 3.0}, cells=moved_cells(cells, du, dv))] * 2, cells)
    assert abs(r['shift_mm'][0] - du) <= 1 and abs(r['shift_mm'][1] - dv) <= 1
    assert {k for k, j in js.items() if j['status'] == OVER} == {k for k in js if 5 in k}
    assert all(j['status'] == OK for k, j in js.items() if 5 not in k)
    assert abs(placed[0].center_uv[0] - cells[0].center_uv[0] - r['shift_mm'][0]) < 1e-9


@pytest.mark.parametrize('up', [2.0, 3.0, 5.0, 9.0])
def test_raised_first_row_does_not_pull_the_layout(up):
    """12-30 14:36 실제: 끝 줄이 3 mm 솟자 벽으로 보고 배치를 10 mm 옆으로 밀었음."""
    end = [c.cell_id for c in P1 if c.center_uv[0] < min(q.center_uv[0] for q in P1) + 5]
    r, _, _ = aligned([render(cam(), dz={i: up for i in end}, cells=moved_cells(P1, 1, 2))] * 2)
    assert abs(r['shift_mm'][0] - 1) <= 1 and abs(r['shift_mm'][1] - 2) <= 1


def test_shift_with_missing_corner_blocks():
    r, _, js = aligned([render(cam(), gone=(1, 12), cells=moved_cells(P1, 4, -3))] * 2)
    assert abs(r['shift_mm'][0] - 4) <= 1 and abs(r['shift_mm'][1] + 3) <= 1
    assert js[(1, 2)]['status'] == MISSING and js[(7, 8)]['status'] == OK


def test_too_far_shift_is_not_judged():
    r, _, js = aligned([render(cam(), cells=moved_cells(P1, 15, 0), dz={5: 4.0})] * 2)
    assert r['level']['reason'] == 'position' and all(j['status'] == UNCERTAIN and j['cause'] is None for j in js.values())


def test_empty_bed_does_not_shift():
    r, _, _ = aligned([render(cam(), gone=range(1, 13), cells=P1)] * 2)
    assert r['shift_mm'] == [0.0, 0.0] and r['level']['status'] == UNCERTAIN


@pytest.mark.parametrize('gone, du', [((1, 2, 3, 4, 5, 6), 5), ((7, 8, 9, 10, 11, 12), -5), ((1, 2, 3), 5), ((10, 11, 12), -5), ((4,), 6)])
def test_missing_blocks_are_never_ok(gone, du):
    """한쪽 절반이 비어도 바닥과 블록을 비스듬히 잇는 면을 기준면으로 잡지 않고, 자리도 맞게 찾는다."""
    r, _, js = aligned([render(cam(), gone=gone, cells=moved_cells(P1, du, -4))] * 2)
    assert abs(r['shift_mm'][0] - du) <= 1 and abs(r['shift_mm'][1] + 4) <= 1
    assert {c['cell_id'] for c in r['cells'] if c['status'] == MISSING} == set(gone)
    assert all(j['status'] == (MISSING if set(k) & set(gone) else OK) for k, j in js.items())


@pytest.mark.parametrize('cells', [P1, P3])
@pytest.mark.parametrize('up', [2.5, 5.0])
@pytest.mark.parametrize('raised', [(1,), (3,), (6,), (9,), (10,), (12,), (9, 10), (11, 12)])
def test_raised_block_does_not_pull_the_level(cells, up, raised):
    """몇 mm 솟은 블록이 기준면 허용 범위 안에 있어도 건드리지 않은 칸의 높이가 변하지 않는다."""
    r, _, _ = aligned([render(cam(), dz={c: up for c in raised}, cells=cells)] * 2, cells)
    dev = {c['cell_id']: c['dev_mm'] for c in r['cells']}
    assert all(abs(d - (up if c in raised else 0.0)) < 0.25 for c, d in dev.items()), dev


@pytest.mark.parametrize('dz, slope, cause, word', [
    ({5: 4.0}, {}, 'height', '→ 높이'), ({5: -4.0}, {}, 'height', '→ 높이'),
    ({}, {5: 0.09}, 'tilt', '→ 기울기'), ({}, {8: 0.25}, 'tilt', '→ 기울기'),
    ({5: 4.0}, {5: 0.05}, 'height', '→ 높이')])
def test_over_names_height_or_tilt(dz, slope, cause, word):
    """같은 OVER 라도 통째로 솟거나 꺼진 것과 기울어진 것을 나눈다. 정상 줄눈에는 원인이 없다."""
    bad = next(iter({**dz, **slope}))
    r, _, js = aligned([render(cam(), dz=dz, slope=slope, cells=P1)] * 3)
    over = {k: j for k, j in js.items() if j['status'] == OVER}
    assert over and all(bad in k and j['cause'] == cause for k, j in over.items())
    assert all(j['cause'] is None for j in js.values() if j['status'] != OVER)
    lines = [q for q in result_lines(r) if ' OVER ' in q]
    assert len(lines) == len(over) and all(word in q for q in lines)
    for j in over.values():
        q, mark = shown(j)
        assert abs(q) > 2.0 and mark == (' T' if cause == 'tilt' else '')


@pytest.mark.parametrize('height', [-14.0, 0.0, 30.0])
def test_things_on_the_road_do_not_matter(height):
    """12-24 18:44: 옆 도로를 블록이 덮어도 (height 0), 비었어도, 더 높은 물건이 있어도 인도 블록 결과는 같다."""
    clean = render(cam(), dz={9: 4.0}, cells=P1)
    v, u = np.mgrid[:SHAPE[0], :SHAPE[1]]
    ray = cam()[:3, :3] @ np.stack([(u.ravel() - K[0, 2]) / K[0, 0], (v.ravel() - K[1, 2]) / K[1, 1], np.ones(u.size)])
    t = (TOP + height - cam()[2, 3]) / ray[2]
    y = cam()[1, 3] + t * ray[1]
    d = np.where(((y > 20) & (y < 92)).reshape(SHAPE), np.minimum(clean, t.reshape(SHAPE)), clean)
    r, _, js = aligned([d] * 2)
    r0, _, _ = aligned([clean] * 2)
    assert r['level']['status'] == OK and r['shift_mm'] == r0['shift_mm'] and r['cells'] == r0['cells'] and r['joints'] == r0['joints']
    assert {k for k, j in js.items() if j['status'] == OVER} == {k for k in js if 9 in k}


def test_empty_bed_beside_blocks_on_the_road():
    """인도가 비었으면 도로 위에 블록이 있어도 인도에 블록이 있다고 하지 않는다."""
    moved_out = moved_cells(P1, 0, -100)
    r, _, js = aligned([render(cam(), cells=moved_out)] * 2)
    assert r['level']['reason'] == 'no_level' and all(j['status'] == UNCERTAIN for j in js.values())


def test_area_level_only_changes_that_area():
    """아래쪽 인도만 기준면 값이 바뀌고 위쪽과 한계는 그대로."""
    from paving_inspect.depth_step_node import area_level
    raw = load('depth_step.yaml')['level']
    up, low = area_level(raw, 'upper'), area_level(raw, 'lower')
    assert up == {k: v for k, v in raw.items() if k != 'by_area'}
    assert {k for k in up if up[k] != low[k]} == {'seen_z', 'seen_slope'}
