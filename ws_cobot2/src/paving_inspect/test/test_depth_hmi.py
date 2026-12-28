"""블록 노드가 직접 재는 ④: 깊이 → HMI 칸 값. 합성 깊이라 보정 오차는 없다."""
import os

import numpy as np
import pytest
from test_depth_step import K, P1, cam, posx_to_matrix, render

from paving_inspect.depth_hmi import DepthInspect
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


def test_missing_block_depends_on_whether_it_was_placed(di):
    assert values(di, gone=(5,))['cells'][5]['judge'] == J_NOT_INST
    assert values(di, gone=(5,), placed={5})['cells'][5]['judge'] == J_FAIL


def test_empty_bed_never_passes(di):
    out = values(di, gone=range(1, 13))
    assert {c['judge'] for c in out['cells'].values()} == {J_MEAS_FAIL} and '찾지 못함' in out['summary']


def test_robot_moved_during_shots(di):
    with pytest.raises(RuntimeError, match='움직임'):
        di.measure('upper', CODE, 2.0, [render(cam(), cells=P1)] * 6, K, TCP, [513.0, *TCP[1:]], save=False)
