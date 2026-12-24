"""06-3 보수 대상 판정, 깊이 단차용. depth_step 의 줄눈 결과 → 칸마다 PASS / RECHECK / REPAIR / HOLD 와 근거. 로봇·ROS 없음.

결과 형식은 repair_judge.judge_cells 와 같다. 판정 순서 (먼저 걸리는 것):
  1. 기준면·자리를 못 찾았거나 그 칸을 못 쟀음       → RECHECK
  2. 블록 없음                                       → REPAIR (MISSING)
  3. 줄눈이 OVER 이고 이 칸이 문제 칸                → REPAIR (STEP_HIGH / STEP_LOW / TILT)
  4. 줄눈이 UNCERTAIN (허용값 근처 등)               → RECHECK
  5. 나머지                                          → PASS
RECHECK 를 max_recheck 번 했으면 HOLD, 이미 보수한 칸이 또 REPAIR 면 HOLD (작업자 확인).
문제 칸: 줄눈에서 단차가 가장 큰 자리의 높이가 기준면에서 더 많이 벗어난 쪽. 두 칸이 비슷하게 벗어났으면 틀릴 수 있어 근거에 둘 다 남긴다.
"""
from .depth_step import HEIGHT, MISSING, OK, OVER, UNCERTAIN
from .repair_judge import HOLD, RECHECK, REPAIR, STEP_HIGH, STEP_LOW, TILT, VERDICTS, _ev
from .step_eval import PASS

VERDICT_KO = {PASS: '합격', RECHECK: '재측정', REPAIR: '보수', HOLD: '작업자 확인'}
DEFECT_KO = {MISSING: '블록 없음', STEP_HIGH: '높음', STEP_LOW: '낮음', TILT: '기울어짐'}


def judge_depth(res, limit_mm, max_recheck, rechecks=None, repaired=()):
    """res: measure_aligned 결과. rechecks {칸: 재측정한 횟수}, repaired: 이미 보수한 칸."""
    rechecks, repaired, level = rechecks or {}, set(repaired), res['level']
    over, near = ({c['cell_id']: [] for c in res['cells']} for _ in range(2))
    for j in res['joints']:
        a, b = j['cell_a'], j['cell_b']
        if j['status'] in (OK, MISSING) or j['reason'] == 'uncertain_cell':      # 못 잰 칸은 그 칸에서 이미 재측정
            continue
        if j['worst_dev_mm'] is None or (j['status'] == UNCERTAIN and j['reason'] != 'near_limit'):
            for c, n in ((a, b), (b, a)):
                near[c].append(_ev(j['reason'], j['worst_mm'], limit_mm, 'depth', neighbor=n))
            continue
        da, db = j['worst_dev_mm']
        c, n, dev, other = (a, b, da, db) if abs(da) >= abs(db) else (b, a, db, da)
        step = j['worst_mm'] if c == a else -j['worst_mm']                       # + 면 문제 칸이 이웃보다 높음
        ev = _ev('joint', step, limit_mm, 'depth', neighbor=n, dev_mm=dev, neighbor_dev_mm=other)
        if j['status'] == OVER:
            over[c].append(((STEP_HIGH if step > 0 else STEP_LOW) if j['cause'] == HEIGHT else TILT, ev))
        else:
            near[c].append(ev)
    cells = []
    for r in res['cells']:
        c, done = r['cell_id'], int(rechecks.get(r['cell_id'], 0))
        defects, evidence = [], []
        if level['status'] != OK:
            verdict, evidence = RECHECK, [_ev(level['reason'], source='depth')]
        elif r['status'] == UNCERTAIN:
            verdict, evidence = RECHECK, [_ev(r['reason'] or 'uncertain_cell', source='depth')]
        elif r['status'] == MISSING:
            verdict, defects, evidence = REPAIR, [MISSING], [_ev('missing', source='depth')]
        elif over[c]:
            verdict, defects, evidence = REPAIR, list(dict.fromkeys(d for d, _ in over[c])), [e for _, e in over[c]]
        else:
            verdict, evidence = (RECHECK, near[c]) if near[c] else (PASS, [])
        if verdict == RECHECK and done >= max_recheck:
            verdict, evidence = HOLD, evidence + [_ev('recheck_limit', done, max_recheck, 'history')]
        elif verdict == REPAIR and c in repaired:
            verdict, evidence = HOLD, evidence + [_ev('failed_after_repair', source='history')]
        cells.append({'cell_id': c, 'verdict': verdict, 'defects': defects, 'evidence': evidence, 'attempt': done + 1,
                      'repaired': c in repaired, 'accepted': False, 'ref_z_mm': None})
    return {'ref_z_mm': None, 'cells': cells, 'counts': {v: sum(q['verdict'] == v for q in cells) for v in VERDICTS}}


def judge_lines(out):
    """터미널에 보일 칸별 판정. 합격은 수만 적는다."""
    lines = ['칸 판정: ' + ', '.join(f'{VERDICT_KO[v]} {n}칸' for v, n in out['counts'].items() if n)]
    for c in out['cells']:
        if c['verdict'] == PASS:
            continue
        why = ', '.join(f"{e['neighbor']}번과 {e['value']:+.2f} mm" if 'neighbor' in e and e['value'] is not None else e['rule']
                        for e in c['evidence'])
        name = ' '.join(DEFECT_KO[d] for d in c['defects'])
        lines.append(f"  {c['cell_id']}번 → {VERDICT_KO[c['verdict']]}{f' ({name})' if name else ''}: {why}")
    return lines
