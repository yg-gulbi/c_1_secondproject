"""블록 노드가 직접 재는 ④: 깊이 → HMI 칸 값. 합성 깊이라 보정 오차는 없다."""
import os

import numpy as np
import pytest
from test_depth_step import K, P1, cam, posx_to_matrix, render

from paving_inspect.depth_hmi import DepthInspect, culprit
from paving_inspect.hmi_state import J_FAIL, J_MEAS_FAIL, J_NOT_INST, J_PASS

CODE = 'VVVHHHVVVHHH'
TCP = [512.0, 151.7, 377.0, 0.0, 180.0, 0.0]


@pytest.fixture
def di():
    d = DepthInspect(np.linalg.inv(posx_to_matrix(TCP)) @ cam(), os.path.join(os.path.dirname(__file__), '..', 'config'))
    d.cfg['level'].update(seen_z=27.0, seen_slope=[0.0, 0.0])
    return d


def values(di, tol=2.0, placed=(), **kw):
    return di.measure('upper', CODE, tol, [render(cam(), cells=P1, **kw)] * 6, K, TCP, TCP, placed, save=False)


def test_flat_bed_passes(di):
    out = values(di)
    assert {c['judge'] for c in out['cells'].values()} == {J_PASS} and set(out['cells']) == set(range(1, 13))
    assert all(abs(c['dz']) < 0.1 for c in out['cells'].values()) and '합격 12칸' in out['summary']


def test_high_block_fails_and_limit_comes_from_the_plan(di):
    out = values(di, dz={5: 3.0})['cells']
    assert out[5]['judge'] == J_FAIL and out[5]['dz'] == pytest.approx(3.0, abs=0.1) and out[5]['reason'] == '높음'
    assert all(out[n]['judge'] == J_PASS and abs(out[n]['dz']) < 0.1 for n in out if n != 5)      # 이웃 칸은 합격이고 큰 값을 안 보임
    assert values(di, tol=4.0, dz={5: 3.0})['cells'][5]['judge'] == J_PASS


def test_low_block_is_negative(di):
    assert values(di, dz={5: -3.0})['cells'][5]['dz'] == pytest.approx(-3.0, abs=0.1)


@pytest.mark.parametrize('dz, limit, judge, near', [(1.9, 2.0, J_PASS, True), (2.1, 2.0, J_FAIL, True), (0.9, 1.0, J_PASS, True), (1.1, 1.0, J_FAIL, True),
                                                    (1.5, 1.0, J_FAIL, False), (0.5, 1.0, J_PASS, False), (0.6, 0.5, J_FAIL, True), (-1.1, 1.0, J_FAIL, True)])
def test_any_limit_gives_a_verdict_and_marks_near_ones(di, dz, limit, judge, near):
    """작업자가 고른 허용값으로 늘 합격·불합격을 내고, 오차(합성은 0.2) 안이면 경계로 알림."""
    out = values(di, tol=limit, dz={5: dz})
    c = out['cells'][5]
    assert (c['judge'], c['near']) == (judge, near) and c['dz'] == pytest.approx(dz, abs=0.05)
    assert ('경계 5번' in out['summary']) == near and '측정 실패' not in out['summary']


def test_same_cell_is_named_when_two_are_alike():
    """12-28 실물: 1-2번 줄눈은 늘 1.0 을 넘는데 문제 칸이 1번과 2번을 오갔음."""
    def j(da, db, a=1, b=2):
        return {'cell_a': a, 'cell_b': b, 'worst_dev_mm': [da, db]}
    dev = {1: 0.84, 2: 0.42, 3: 0.0, 4: -0.03}
    assert culprit(j(0.62, -0.55), dev) == culprit(j(0.50, -0.61), dev) == (1, 2)
    assert culprit(j(0.6, -0.55, 3, 4), dev) == culprit(j(0.5, -0.65, 3, 4), dev) == (3, 4)
    assert culprit(j(0.1, -1.0), dev) == (2, 1)                  # 뚜렷하면 많이 벗어난 쪽


def test_missing_block_depends_on_whether_it_was_placed(di):
    assert values(di, gone=(5,))['cells'][5]['judge'] == J_NOT_INST
    assert values(di, gone=(5,), placed={5})['cells'][5]['judge'] == J_FAIL


def test_empty_bed_never_passes(di):
    out = values(di, gone=range(1, 13))
    assert {c['judge'] for c in out['cells'].values()} == {J_MEAS_FAIL} and '찾지 못함' in out['summary']


def test_robot_moved_during_shots(di):
    with pytest.raises(RuntimeError, match='움직임'):
        di.measure('upper', CODE, 2.0, [render(cam(), cells=P1)] * 6, K, TCP, [513.0, *TCP[1:]], save=False)


def test_verdict_is_by_the_reference_plane_not_the_neighbour(di):
    """12-28 사용자: 옆 칸과의 단차가 아니라 기준면에서 벗어난 높이로 판정. 큰 턱은 참고로만 알림. 줄눈 색은 턱 기준(2.0)."""
    kw = dict(dz={5: 0.8, 6: -0.8})
    out = values(di, tol=1.0, **kw)
    assert {c['judge'] for c in out['cells'].values()} == {J_PASS} and out['summary'].startswith('기준면 허용 1.0')
    assert out['cells'][5]['dz'] == pytest.approx(0.8, abs=.2) and out['cells'][6]['dz'] == pytest.approx(-0.8, abs=.2)      # 두 칸이 어긋나면 기준면도 0.15 쯤 따라감
    assert not any('참고' in q for q in out['lines'])
    out = values(di, tol=1.0, dz={5: 1.2, 6: -1.2})
    assert out['cells'][5]['judge'] == out['cells'][6]['judge'] == J_FAIL and any('참고: 5번과 6번' in q or '참고: 6번과 5번' in q for q in out['lines'])
    assert any('5번 → 불합격 (높음) 기준면보다 +1.' in q for q in out['lines'])
    di.cfg['hmi']['by_plane'] = False                            # 전 방식으로 되돌릴 수 있음
    assert values(di, tol=1.0, **kw)['cells'][5]['judge'] == J_FAIL
