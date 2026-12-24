"""06-3 깊이 단차용 판정. 합성 깊이 영상으로 depth_step 부터 이어서 본다."""
import json

import pytest
from test_depth_step import CFG, P1, aligned, cam, render

from paving_inspect.depth_judge import judge_depth, judge_lines
from paving_inspect.repair_judge import HOLD, RECHECK, REPAIR, STEP_HIGH, STEP_LOW, TILT
from paving_inspect.step_eval import MISSING, PASS


def judge(rechecks=None, repaired=(), **scene):
    r = aligned([render(cam(), cells=P1, **scene)] * 2)[0]
    out = judge_depth(r, CFG['joint']['limit_mm'], 2, rechecks, repaired)
    json.dumps(out, allow_nan=False)
    assert sum(out['counts'].values()) == len(P1) and judge_lines(out)
    return out, {c['cell_id']: c for c in out['cells']}


def test_flat_all_pass():
    out, _ = judge()
    assert out['counts'][PASS] == 12 and len(judge_lines(out)) == 1


@pytest.mark.parametrize('scene, cid, defect', [
    ({'dz': {9: 5.0}}, 9, STEP_HIGH), ({'dz': {5: -4.0}}, 5, STEP_LOW), ({'slope': {5: 0.09}}, 5, TILT), ({'slope': {8: 0.25}}, 8, TILT),
    ({'gone': (6,)}, 6, MISSING)])
def test_only_the_bad_block_is_repaired(scene, cid, defect):
    out, cells = judge(**scene)
    assert cells[cid]['verdict'] == REPAIR and cells[cid]['defects'] == [defect] and cells[cid]['evidence']
    assert out['counts'][PASS] == 11


def test_near_limit_is_rechecked_then_held():
    assert judge(dz={5: 2.0})[1][5]['verdict'] == RECHECK
    out, cells = judge(dz={5: 2.0}, rechecks={5: 2})
    assert cells[5]['verdict'] == HOLD and out['counts'][PASS] == 11 and cells[5]['evidence'][-1]['rule'] == 'recheck_limit'


def test_failed_after_repair_is_held():
    assert judge(dz={5: -4.0}, repaired=[5])[1][5]['verdict'] == HOLD


@pytest.mark.parametrize('scene', [{'gone': range(1, 13)}, {'dz': {c: 40.0 for c in range(1, 13)}}])
def test_nothing_passes_without_level(scene):
    out, cells = judge(**scene)
    assert out['counts'][RECHECK] == 12 and all(c['evidence'] for c in cells.values())


def test_uncertain_cell_is_not_blamed_on_neighbors():
    _, cells = judge(dz={5: 40.0})
    assert cells[5]['verdict'] == RECHECK and all(c['verdict'] == PASS for i, c in cells.items() if i != 5)
