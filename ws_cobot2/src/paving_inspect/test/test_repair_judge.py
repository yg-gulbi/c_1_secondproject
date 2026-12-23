import json
import os

import pytest
import yaml

from paving_inspect.repair_judge import (HOLD, MISALIGNED, RECHECK, REPAIR, STEP_HIGH, STEP_LOW, TILT, judge_cells,
                                         load_limits)
from paving_inspect.step_eval import MISSING, PASS

CONF = os.path.join(os.path.dirname(__file__), '..', 'config')
TZ = -11.55


def lim(**kw):
    return {**load_limits(os.path.join(CONF, 'repair_judge.yaml')), **kw}


def cell(cid, *zs, **kw):
    """3칸씩 한 줄. 1 2 3 / 4 5 6 / ..."""
    return {'cell_id': cid, 'row': (cid - 1) // 3, 'col': (cid - 1) % 3, 'z_points_mm': list(zs),
            'target_z_mm': TZ, **kw}


def flat(**changed):
    """9칸 모두 -11.0. changed: c5=[...] 처럼 바꿀 칸."""
    return [cell(i, *changed.get(f'c{i}', [-11.0])) for i in range(1, 10)]


def pick(out, cid):
    return next(c for c in out['cells'] if c['cell_id'] == cid)


def test_all_pass():
    out = judge_cells(flat(), lim(), ref_z=-11.0)
    assert out['counts'] == {PASS: 9, RECHECK: 0, REPAIR: 0, HOLD: 0}
    assert all(c['defects'] == [] and c['evidence'] == [] and c['attempt'] == 1 for c in out['cells'])


@pytest.mark.parametrize('z,defect', [(-8.6, STEP_HIGH), (-13.4, STEP_LOW)])
def test_step_direction_and_evidence(z, defect):
    c = pick(judge_cells(flat(c5=[z]), lim(), ref_z=-11.0), 5)
    assert c['verdict'] == REPAIR and c['defects'] == [defect]
    assert c['evidence'][0] == {'rule': 'tolerance', 'value': pytest.approx(z + 11.0), 'limit': 1.5, 'source': 'probe'}
    assert {e.get('neighbor') for e in c['evidence'] if e['rule'] == 'neighbor'} == {2, 4, 6, 8}


def test_only_the_bad_cell_is_blamed():
    out = judge_cells(flat(c5=[-13.4]), lim(), ref_z=-11.0)
    assert [c['cell_id'] for c in out['cells'] if c['verdict'] != PASS] == [5]


def test_neighbor_alone_can_fail():
    # 둘 다 평균 ±1.5 안이지만 서로 2.4 차이 → 기준에서 더 먼 5번만
    out = judge_cells(flat(c5=[-9.6], c6=[-12.0]), lim(), ref_z=-11.0)
    c = pick(out, 5)
    assert c['verdict'] == REPAIR and c['defects'] == [STEP_HIGH]
    assert [(e['rule'], e['neighbor']) for e in c['evidence']] == [('neighbor', 6)]
    assert pick(out, 6)['verdict'] == PASS


def test_diagonal_is_not_neighbor():
    out = judge_cells(flat(c1=[-9.6], c5=[-12.0]), lim(), ref_z=-11.0)
    assert out['counts'][PASS] == 9


def test_tilt_from_points_and_from_roller():
    a = pick(judge_cells(flat(c5=[-10.0, -12.2]), lim(), ref_z=-11.0), 5)
    rows = flat()
    rows[4]['tilt_mm'] = 2.2
    b = pick(judge_cells(rows, lim(), ref_z=-11.0), 5)
    assert a['defects'] == b['defects'] == [TILT] and a['verdict'] == b['verdict'] == REPAIR


@pytest.mark.parametrize('dev,inclusive,verdict', [
    (1.5, True, PASS), (-1.5, True, PASS), (1.5, False, REPAIR), (1.51, True, REPAIR), (-1.51, True, REPAIR)])
def test_limit_boundary(dev, inclusive, verdict):
    out = judge_cells([cell(1, -11.0 + dev)], lim(boundary_inclusive=inclusive), ref_z=-11.0)
    assert out['cells'][0]['verdict'] == verdict


@pytest.mark.parametrize('dev,verdict', [(1.2, PASS), (1.35, RECHECK), (1.65, RECHECK), (1.8, REPAIR)])
def test_band_rechecks_only_near_limit(dev, verdict):
    assert judge_cells([cell(1, -11.0 + dev)], lim(band_mm=0.2), ref_z=-11.0)['cells'][0]['verdict'] == verdict


def test_clear_defect_wins_over_near_limit():
    # 기울기는 경계(1.9)지만 높이는 분명히 벗어남 → 다시 잴 필요 없음
    c = judge_cells([cell(1, -8.0, tilt_mm=1.9)], lim(band_mm=0.2), ref_z=-11.0)['cells'][0]
    assert c['verdict'] == REPAIR and c['defects'] == [STEP_HIGH]


@pytest.mark.parametrize('zs', [[None], [-11.0, None], [-25.0, None], [float('nan')], []])
def test_failed_probe_is_recheck_not_repair(zs):
    c = pick(judge_cells(flat(c5=zs), lim(), ref_z=-11.0), 5)
    assert c['verdict'] == RECHECK and c['defects'] == [] and c['evidence'][0]['rule'] == 'probe_failed'


def test_points_disagree_on_missing():
    c = pick(judge_cells(flat(c5=[-25.0, -11.0]), lim(), ref_z=-11.0), 5)
    assert c['verdict'] == RECHECK and c['evidence'][0]['rule'] == 'partial_missing'


def test_invalid_probe_after_tap():
    rows = flat(c5=[-8.0])
    rows[4]['repress_invalid_probe'] = True
    assert pick(judge_cells(rows, lim(), ref_z=-11.0), 5)['verdict'] == RECHECK


def test_missing_from_probe_and_install():
    rows = flat(c5=[-25.0], c6=[None])
    rows[5]['missing_source'] = 'install'
    out = judge_cells(rows, lim(), ref_z=-11.0)
    for cid, src in ((5, 'probe'), (6, 'install')):
        c = pick(out, cid)
        assert c['verdict'] == REPAIR and c['defects'] == [MISSING] and c['evidence'][0]['source'] == src


def test_vision_disagreement_is_recheck():
    rows = flat(c5=[-25.0])
    seen = {5: {'present': True}, 1: {'present': False}, 2: {'height_dev_mm': 1.2}, 3: {'height_dev_mm': 0.3}}
    out = judge_cells(rows, lim(agree_mm=0.8), ref_z=-11.0, vision=seen)
    assert [pick(out, i)['verdict'] for i in (5, 1, 2, 3)] == [RECHECK, RECHECK, RECHECK, PASS]
    assert pick(out, 2)['evidence'][0]['rule'] == 'source_mismatch'


def test_vision_rules_off_by_default():
    out = judge_cells(flat(), lim(), ref_z=-11.0, vision={1: {'height_dev_mm': 5.0, 'angle_err_deg': 20.0}})
    assert out['counts'][PASS] == 9


def test_misaligned():
    out = judge_cells(flat(), lim(angle_deg=3.0), ref_z=-11.0,
                      vision={1: {'angle_err_deg': -4.0}, 2: {'angle_err_deg': 3.0}})
    assert pick(out, 1)['defects'] == [MISALIGNED] and pick(out, 1)['verdict'] == REPAIR
    assert pick(out, 2)['verdict'] == PASS


@pytest.mark.parametrize('done,verdict', [(0, RECHECK), (1, RECHECK), (2, HOLD), (3, HOLD)])
def test_recheck_limit(done, verdict):
    c = judge_cells([cell(1, None)], lim(), ref_z=-11.0, rechecks={1: done})['cells'][0]
    assert c['verdict'] == verdict and c['attempt'] == done + 1


def test_failed_again_after_repair_is_hold():
    out = judge_cells(flat(c5=[-13.4], c6=[-8.6]), lim(), ref_z=-11.0, repaired=[5])
    assert pick(out, 5)['verdict'] == HOLD and pick(out, 5)['defects'] == [STEP_LOW]
    assert pick(out, 6)['verdict'] == REPAIR           # 이웃에 새로 생긴 불량은 처음이므로 보수 대상


def test_insert_fail_counts_as_repaired():
    rows = flat(c5=[-8.0])
    rows[4]['status'] = 'INSERT_FAIL'
    assert pick(judge_cells(rows, lim(), ref_z=-11.0), 5)['verdict'] == HOLD


def test_first_reference_is_kept_on_reinspection():
    first = judge_cells(flat(c5=[-13.4]), lim())
    part = [cell(5, -13.4), cell(2, -13.3)]            # 둘만 다시 재면 평균도 낮아져 합격처럼 보인다
    assert judge_cells(part, lim())['counts'][PASS] == 2
    again = judge_cells(part, lim(), ref_z=first['ref_z_mm'], repaired=[5])
    assert again['ref_z_mm'] == first['ref_z_mm']
    assert [c['verdict'] for c in again['cells']] == [HOLD, REPAIR]


@pytest.mark.parametrize('kw', [{'repaired': [5]}, {'rechecks': {5: 1}}])
def test_reinspection_without_reference_is_rejected(kw):
    with pytest.raises(ValueError, match='ref_z'):
        judge_cells(flat(), lim(), **kw)


def test_all_missing_and_empty():
    out = judge_cells([cell(1, -25.0), cell(2, -25.0)], lim())
    assert out['ref_z_mm'] is None and out['counts'][REPAIR] == 2
    assert judge_cells([], lim())['cells'] == []


def test_accepted_is_reported_but_not_hidden():
    rows = flat(c5=[-8.0])
    rows[4]['accepted'] = True
    c = pick(judge_cells(rows, lim(), ref_z=-11.0), 5)
    assert c['verdict'] == REPAIR and c['accepted']


def test_input_not_changed_and_json_ready():
    rows = flat(c5=[-8.0], c6=[None])
    before = json.dumps(rows)
    json.dumps(judge_cells(rows, lim()), allow_nan=False)
    assert json.dumps(rows) == before


def test_duplicate_cell_rejected():
    with pytest.raises(ValueError):
        judge_cells([cell(1, -11.0), cell(1, -11.0)], lim())


@pytest.mark.parametrize('bad', [{'tolerance_mm': 0}, {'tilt_mm': -1}, {'band_mm': None}, {'neighbor_mm': '2'},
                                 {'max_recheck': 1.5}, {'reference': 'median'}, {'boundary_inclusive': 'yes'}])
def test_bad_limits_rejected(bad):
    with pytest.raises(ValueError):
        judge_cells(flat(), lim(**bad), ref_z=-11.0)


def test_limits_match_inspect_yaml():
    """같은 허용값이 두 파일에 있으므로 따로 바뀌면 알 수 있게 한다."""
    with open(os.path.join(CONF, 'inspect.yaml'), encoding='utf-8') as f:
        j = yaml.safe_load(f)['judge']
    c = lim()
    assert (c['tolerance_mm'], c['tilt_mm'], c['neighbor_mm'], c['missing_below_mm']) == \
        (j['tolerance'], j['tilt_tol_mm'], j['neighbor_tol_mm'], j['missing_below'])
    assert (c['boundary_inclusive'], c['reference']) == (j['boundary_inclusive'], j['reference'])
