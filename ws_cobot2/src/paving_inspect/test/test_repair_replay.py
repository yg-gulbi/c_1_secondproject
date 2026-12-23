import os

from paving_inspect import repair_replay
from paving_inspect.inspector import write_csv
from paving_inspect.repair_judge import RECHECK, REPAIR, load_limits
from paving_inspect.step_eval import PASS

LIMITS = os.path.join(os.path.dirname(__file__), '..', 'config', 'repair_judge.yaml')


def row(cid, zs, status, tol):
    return {'cell_id': cid, 'row': 0, 'col': cid - 1, 'status': status, 'z_points_mm': zs, 'target_z_mm': -11.55,
            'tolerance_mm': tol, 'ref_z_mm': -11.0, 'missing_source': None, 'accepted': False}


def test_recorded_and_current_limits(tmp_path):
    path = write_csv([row(1, [-11.0, -11.1], 'PASS', 2.0), row(2, [-9.3, -9.4], 'PASS', 2.0),
                      row(3, [None, -11.0], 'PROBE_TIMEOUT', 2.0)], str(tmp_path))
    rows, limits = repair_replay.read_rows(path), load_limits(LIMITS)
    assert [c['verdict'] for c in repair_replay.replay(rows, limits, True)] == [PASS, PASS, RECHECK]
    assert [c['verdict'] for c in repair_replay.replay(rows, limits, False)] == [PASS, REPAIR, RECHECK]


def test_report(tmp_path, capsys):
    path = write_csv([row(1, [-11.0, -11.1], 'PASS', 1.5)], str(tmp_path))
    repair_replay.main(['--limits', LIMITS, path])
    assert capsys.readouterr().out.count('같음 1/1') == 2
