"""저장된 검사 CSV 를 06-3 으로 다시 판정해 기록된 상태와 비교한다. 로봇·ROS 없음, CSV 는 읽기만 한다.

  python3 -m paving_inspect.repair_replay --limits config/repair_judge.yaml ~/c1_logs/inspect/inspect_*.csv
당시 기준: 파일의 허용값을 쓰고, 그때 기록하지 않던 검사(기울기·이웃)는 끈다. 현재 기준: --limits 그대로.
"""
import argparse
import csv
import os

from .repair_judge import HOLD, RECHECK, REPAIR, judge_cells, load_limits
from .step_eval import MISSING, PASS, PROBE_TIMEOUT, STEP_FAIL

# 기록된 상태 → 같은 뜻으로 보는 판정
SAME = {PASS: (PASS,), STEP_FAIL: (REPAIR,), MISSING: (REPAIR,), PROBE_TIMEOUT: (RECHECK,), 'INSERT_FAIL': (HOLD,)}


def _num(s):
    return None if s in (None, '', 'None') else float(s)


def read_rows(path):
    with open(path, encoding='utf-8-sig', newline='') as f:
        rows = list(csv.DictReader(f))
    return [{**r, 'cell_id': int(r['cell_id']), 'row': int(r['row']), 'col': int(r['col']),
             'z_points_mm': [_num(z) for z in r['z_points_mm'].split(';')],
             **{k: _num(r.get(k)) for k in ('target_z_mm', 'tolerance_mm', 'ref_z_mm', 'tilt_mm')},
             'missing_source': r.get('missing_source') or None,
             'accepted': r.get('accepted') == 'True',
             'repress_invalid_probe': r.get('repress_invalid_probe') == 'True'} for r in rows]


def replay(rows, limits, as_recorded):
    """기록된 기준 높이를 그대로 쓴다. 기준 높이 기록이 없는 초기 파일은 target_z 기준이었다."""
    lim = dict(limits)
    if as_recorded:
        lim['tolerance_mm'] = rows[0]['tolerance_mm']
        if all(r['tilt_mm'] is None for r in rows):
            lim['tilt_mm'] = 0
        if 'neighbor_max_diff_mm' not in rows[0]:
            lim['neighbor_mm'] = 0
    ref = next((r['ref_z_mm'] for r in rows if r['ref_z_mm'] is not None), rows[0]['target_z_mm'])
    return judge_cells(rows, lim, ref_z=ref)['cells']


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--limits', required=True)
    ap.add_argument('csv', nargs='+')
    a = ap.parse_args(argv)
    limits = load_limits(a.limits)
    for name, as_recorded in (('당시 기준', True), ('현재 기준', False)):
        total = same = 0
        print(f'== {name}')
        for path in a.csv:
            rows = read_rows(path)
            if not rows:
                continue
            for r, c in zip(rows, replay(rows, limits, as_recorded)):
                total += 1
                if c['verdict'] in SAME[r['status']]:
                    same += 1
                    continue
                why = ', '.join(f"{e['rule']} {e['value']}" for e in c['evidence'])
                print(f"  {os.path.basename(path)} 칸 {r['cell_id']}: {r['status']} → {c['verdict']} {c['defects']} ({why})")
        print(f'  같음 {same}/{total}')


if __name__ == '__main__':
    main()
