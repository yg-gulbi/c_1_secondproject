"""칸마다 가서 재는 단차. 합성 깊이에 화면에 붙은 오차를 넣어 한곳에서 볼 때와 비교."""
import math
import os

import numpy as np
import pytest
from test_depth_hmi import CODE, TCP
from test_depth_step import K, P1, SHAPE, cam, posx_to_matrix, render

from paving_inspect.depth_cells import reachable
from paving_inspect.depth_hmi import DepthInspect
from paving_inspect.hmi_state import J_FAIL, J_MEAS_FAIL, J_NOT_INST, J_PASS

V, U = np.mgrid[:SHAPE[0], :SHAPE[1]]
BOWL = ((U - K[0, 2]) ** 2 + 3 * (U - K[0, 2]) * (V - K[1, 2])) / 300.0 ** 2      # 가운데 0, 가장자리로 갈수록 크고 비대칭


@pytest.fixture
def di():
    d = DepthInspect(np.linalg.inv(posx_to_matrix(TCP)) @ cam(), os.path.join(os.path.dirname(__file__), '..', 'config'))
    d.cfg['level'].update(seen_z=27.0, seen_slope=[0.0, 0.0])
    return d


def go(di, bowl=0.0, spots=0.0, phase=0, tol=1.0, placed=(), skip=(), **kw):
    def shot(p):
        T = posx_to_matrix(p) @ di.hand_eye
        return [render(T, cells=P1, **kw) + bowl * BOWL + spots * np.sin(U / 23.0 + phase) * np.sin(V / 19.0 + 2 * phase)] * 5
    todo = di.start('upper', CODE, tol, shot(TCP), K, TCP, TCP)
    for n, p in todo:
        if n not in skip:
            di.add(n, shot(p), p, p)
    return di.finish(placed, save=False), todo


def test_finds_the_same_steps_without_camera_error(di):
    out, todo = go(di, dz={5: 3.0})
    assert [n for n, _ in todo] == [2, 5, 8, 11] and '4자리' in out['lines'][-1]
    c = out['cells']
    assert c[5]['judge'] == J_FAIL and c[5]['dz'] == pytest.approx(3.0, abs=0.05) and c[5]['reason'] == '높음'
    assert all(c[n]['judge'] == J_PASS and abs(c[n]['dz']) < 0.05 for n in c if n != 5)


def test_errors_fixed_to_the_image_shrink(di):
    """화면 자리마다 다른 얼룩 오차 (장수를 늘려도 안 줄어듦): 두 자리에서 재면 줄고, view_gap 으로 드러난다."""
    far, near, gaps = [], [], []
    for k in range(6):                                           # 얼룩의 위치를 바꿔 가며
        out, _ = go(di, spots=0.8, phase=k)
        res = di.last
        far += [j['worst_mm'] for j in di.job['base']['joints']]
        near += [j['worst_mm'] for j in res['joints']]
        gaps += [j['view_gap_mm'] for j in res['joints']]
    far, near = (float(np.sqrt(np.mean(np.square(q)))) for q in (far, near))
    assert far > 0.3 and near < 0.85 * far and np.mean(gaps) > 0.2, (far, near, np.mean(gaps))
    go(di)
    assert max(j['view_gap_mm'] for j in di.last['joints']) < 0.05


def test_smooth_error_hardly_makes_steps_even_from_one_place(di):
    go(di, bowl=2.0)
    assert max(abs(j['worst_mm']) for q in (di.job['base'], di.last) for j in q['joints']) < 0.3


def test_missing_and_unseen_cells(di):
    c = go(di, gone=(5,))[0]['cells']
    assert c[5]['judge'] == J_NOT_INST and c[4]['judge'] == J_PASS
    assert go(di, gone=(5,), placed={5})[0]['cells'][5]['judge'] == J_FAIL
    c = go(di, skip=(8,))[0]['cells']                            # 한 자리가 빠져도 다른 자리에서 잼
    assert all(c[n]['judge'] == J_PASS for n in c) and min(j['views'] for j in di.last['joints']) >= 2


def test_one_place_per_cell_still_works(di):
    di.cfg['cells']['group'] = 1
    out, todo = go(di, dz={5: 3.0})
    assert [n for n, _ in todo] == list(range(1, 13)) and out['cells'][5]['dz'] == pytest.approx(3.0, abs=0.05)


def test_empty_bed_visits_nothing(di):
    out, todo = go(di, gone=range(1, 13))
    assert not todo and {c['judge'] for c in out['cells'].values()} == {J_MEAS_FAIL}


def test_reach_is_limited():
    p = reachable([650.0, -231.0, 170.2, 0, 180, 0], 650.0)
    assert math.hypot(*p[:2]) == pytest.approx(650.0) and p[1:] == [-231.0, 170.2, 0, 180, 0]
    assert reachable([500.0, -181.0, 170.2, 0, 180, 0], 650.0)[0] == 500.0


def test_shaky_joint_is_judged_not_failed():
    """장마다 값이 조금 더 흔들려도 잰 값이 있으면 합격·불합격을 내고 경계로 알림. 장면이 바뀐 만큼 크면 못 잼 (2026-12-28 실제 4-5번)."""
    from paving_inspect.depth_hmi import cell_values
    from paving_inspect.hmi_state import J_FAIL, J_MEAS_FAIL, J_PASS

    def judge(worst, spread):
        j = {'cell_a': 5, 'cell_b': 4, 'status': 'UNCERTAIN', 'reason': 'spread', 'worst_mm': worst, 'spread_mm': spread, 'err_mm': 0.4,
             'height_mm': 0.0, 'worst_dev_mm': [-0.4, 1.3]}
        cells = [{'cell_id': n, 'status': 'OK', 'dev_mm': d} for n, d in ((4, 0.8), (5, 0.0))]
        return cell_values({'level': {'status': 'OK'}, 'cells': cells, 'joints': [j]}, 1.0, (4, 5))
    c = judge(-1.88, 0.86)
    assert c[4]['judge'] == J_FAIL and c[4]['near'] and c[5]['judge'] == J_PASS
    c = judge(-0.57, 0.88)
    assert c[4]['judge'] == c[5]['judge'] == J_PASS and c[4]['near']
    assert judge(-0.57, 2.5)[4]['judge'] == J_MEAS_FAIL
