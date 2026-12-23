"""06-3 보수 대상 판정. 칸별 측정 결과 → PASS / RECHECK / REPAIR / HOLD 와 근거. 로봇·ROS 없음.

입력은 inspector.run_inspection 의 칸 결과 dict, 허용값은 config/repair_judge.yaml.
판정 순서 (먼저 걸리는 것):
  1. 측정 실패, 일부 점만 빠짐, 두드린 뒤 측정 무효      → RECHECK
  2. 접촉과 영상이 서로 다름                             → RECHECK
  3. 블록 없음                                           → REPAIR (MISSING)
  4. 틀어짐·높이·기울기·이웃 차이가 허용값을 분명히 넘음 → REPAIR
  5. 넘은 것은 없지만 허용값 경계(band_mm) 안            → RECHECK
  6. 나머지                                              → PASS
RECHECK 를 max_recheck 번 했으면 HOLD. 이미 보수한 칸이 또 REPAIR 면 HOLD (작업자 확인).

재검사는 일부 칸만 재므로 평균이 달라진다. 첫 검사의 ref_z_mm 를 ref_z 로 넘겨야 한다.
한계: 평균 기준이라 바닥 전체가 같이 내려간 것은 찾지 못한다.
"""
import math

from .step_eval import (EPS, MISSING, PASS, STEP_FAIL, block_tilt, cell_height, classify_point, neighbor_eval,
                        reference_z, within)

RECHECK, REPAIR, HOLD = 'RECHECK', 'REPAIR', 'HOLD'
VERDICTS = (PASS, RECHECK, REPAIR, HOLD)
MISALIGNED, STEP_HIGH, STEP_LOW, TILT = 'MISALIGNED', 'STEP_HIGH', 'STEP_LOW', 'TILT'

LIMIT_KEYS = ('tolerance_mm', 'tilt_mm', 'neighbor_mm', 'missing_below_mm', 'band_mm', 'agree_mm', 'angle_deg')


def check_limits(limits):
    """허용값 확인. 빠지거나 잘못된 값이면 ValueError (조용히 기본값을 쓰지 않는다)."""
    for k in LIMIT_KEYS:
        v = limits.get(k)
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v < 0:
            raise ValueError(f'repair_judge.{k} 는 0 이상 숫자여야 합니다: {v!r}')
    if limits['tolerance_mm'] <= 0 or limits['missing_below_mm'] <= limits['tolerance_mm']:
        raise ValueError('repair_judge: 0 < tolerance_mm < missing_below_mm 이어야 합니다')
    n = limits.get('max_recheck')
    if isinstance(n, bool) or not isinstance(n, int) or n < 0:
        raise ValueError(f'repair_judge.max_recheck 는 0 이상 정수여야 합니다: {n!r}')
    if limits.get('reference') not in ('mean', 'fixed'):
        raise ValueError(f"repair_judge.reference 는 mean | fixed: {limits.get('reference')!r}")
    if not isinstance(limits.get('boundary_inclusive'), bool):
        raise ValueError('repair_judge.boundary_inclusive 는 true | false')
    return limits


def load_limits(path):
    import yaml
    with open(path, encoding='utf-8') as f:
        return check_limits(yaml.safe_load(f) or {})


def _grade(value, limit, band, inclusive=True):
    """'ok' | 'near' (경계 ±band 안) | 'over'."""
    if band > 0 and abs(abs(value) - limit) <= band + EPS:
        return 'near'
    return 'ok' if within(value, limit, inclusive) else 'over'


def _ev(rule, value=None, limit=None, source='probe', **more):
    v = round(value, 3) if isinstance(value, float) else value
    return {'rule': rule, 'value': v, 'limit': limit, 'source': source, **more}


def _points(res):
    """측정점 Z. NaN·무한대는 측정 실패(None)로 본다."""
    return [z if z is not None and math.isfinite(z) else None for z in (res.get('z_points_mm') or [])]


def _uncertain(res, zs, states, height, ref, seen, lim):
    """측정을 믿을 수 없는 이유 목록."""
    out = []
    installed = res.get('missing_source') != 'install'
    if installed and (not zs or None in zs):
        out.append(_ev('probe_failed', sum(z is None for z in zs) if zs else None))
    if MISSING in states and any(s in (PASS, STEP_FAIL) for s in states):
        out.append(_ev('partial_missing', states.count(MISSING)))
    if res.get('repress_invalid_probe'):
        out.append(_ev('invalid_probe'))
    if out:
        return out
    if seen.get('present') is not None and bool(seen['present']) != (height is not None):
        out.append(_ev('presence_mismatch', bool(seen['present']), source='vision'))
    dz = seen.get('height_dev_mm')
    if height is not None and dz is not None and lim['agree_mm'] > 0:
        diff = (height - ref) - dz
        if not within(diff, lim['agree_mm']):
            out.append(_ev('source_mismatch', diff, lim['agree_mm'], 'probe-vision'))
    return out


def _defects(res, zs, states, ref, heights, pos, seen, lim):
    """허용값과 비교 → (넘은 [(결함, 근거)], 경계에 걸린 근거)."""
    cid, band, incl = res['cell_id'], lim['band_mm'], lim['boundary_inclusive']
    over, near = [], []

    def put(grade, defect, ev):
        if grade == 'over':
            over.append((defect, ev))
        elif grade == 'near':
            near.append(ev)

    ang = seen.get('angle_err_deg')
    if ang is not None and lim['angle_deg'] > 0:
        put(_grade(ang, lim['angle_deg'], 0), MISALIGNED, _ev('angle', ang, lim['angle_deg'], 'vision'))

    devs = [z - ref for z, s in zip(zs, states) if s in (PASS, STEP_FAIL)]
    for d in sorted({max(devs), min(devs)}, reverse=True):
        put(_grade(d, lim['tolerance_mm'], band, incl), STEP_HIGH if d > 0 else STEP_LOW,
            _ev('tolerance', d, lim['tolerance_mm']))

    tilt = res.get('tilt_mm')
    tilt = block_tilt(zs, states) if tilt is None else tilt
    if tilt is not None and lim['tilt_mm'] > 0:
        put(_grade(tilt, lim['tilt_mm'], band), TILT, _ev('tilt', tilt, lim['tilt_mm']))

    if lim['neighbor_mm'] > 0:
        h = heights[cid]
        for n, hn in heights.items():
            if n == cid or hn is None:
                continue
            # 이웃이고, 둘 중 기준에서 더 먼 쪽이 이 칸일 때만 이 칸의 문제로 본다 (inspector 와 같은 규칙)
            if not neighbor_eval(cid, {cid: h, n: hn}, {cid: pos[cid], n: pos[n]}, ref, EPS)[0]:
                continue
            put(_grade(h - hn, lim['neighbor_mm'], band, incl), STEP_HIGH if h > hn else STEP_LOW,
                _ev('neighbor', h - hn, lim['neighbor_mm'], neighbor=n))
    return over, near


def judge_cells(results, limits, ref_z=None, rechecks=None, repaired=(), vision=None):
    """results: 칸 결과 dict 목록 (cell_id, row, col, z_points_mm, target_z_mm, tilt_mm, missing_source ...).
    ref_z: 기준 높이. 첫 검사는 None (여기서 계산), 재검사는 첫 검사가 돌려준 ref_z_mm.
    rechecks: {칸 번호: 지금까지 재측정한 횟수}. repaired: 이미 보수한 칸 번호.
    vision: {칸 번호: {'present': bool, 'height_dev_mm': 기준 대비 mm, 'angle_err_deg': °}} 있는 값만 쓴다.
    반환: {'ref_z_mm', 'cells': [{cell_id, verdict, defects, evidence, attempt, repaired, accepted, ref_z_mm}],
           'counts': {verdict: 칸 수}}"""
    check_limits(limits)
    rechecks, vision, repaired = rechecks or {}, vision or {}, set(repaired)
    ids = [r['cell_id'] for r in results]
    if len(set(ids)) != len(ids):
        raise ValueError(f'같은 칸이 두 번 들어왔습니다: {ids}')
    if ref_z is not None and not math.isfinite(ref_z):
        raise ValueError(f'ref_z 가 숫자가 아닙니다: {ref_z}')
    if ref_z is None and limits['reference'] == 'mean' and (repaired or any(rechecks.values())):
        raise ValueError('재검사에는 첫 검사의 ref_z_mm 를 ref_z 로 넘겨야 합니다')
    if not results:
        return {'ref_z_mm': ref_z, 'cells': [], 'counts': {v: 0 for v in VERDICTS}}

    tz = results[0]['target_z_mm']
    if any(abs(r['target_z_mm'] - tz) > EPS for r in results):
        raise ValueError('칸마다 target_z_mm 가 다릅니다')
    miss = limits['missing_below_mm']
    points = {r['cell_id']: [] if r.get('missing_source') == 'install' else _points(r) for r in results}
    ref = ref_z
    if ref is None:
        ref = reference_z([z for zs in points.values() for z in zs], tz, miss, limits['reference'])
    base = tz if ref is None else ref             # 유효한 점이 하나도 없으면 비교할 칸도 없다
    states = {c: [classify_point(z, base, limits['tolerance_mm'], miss, tz) for z in zs] for c, zs in points.items()}
    heights = {c: cell_height(zs, states[c]) for c, zs in points.items()}
    pos = {r['cell_id']: (r['row'], r['col']) for r in results}

    cells = []
    for r in results:
        c = r['cell_id']
        zs, sts, seen = points[c], states[c], vision.get(c) or {}
        was_repaired = c in repaired or r.get('status') == 'INSERT_FAIL'     # 두드려 넣기를 다 하고 실패한 칸 포함
        done = int(rechecks.get(c, 0))
        defects, evidence = [], _uncertain(r, zs, sts, heights[c], base, seen, limits)
        if evidence:
            verdict = RECHECK
        elif heights[c] is None:
            src = 'install' if r.get('missing_source') == 'install' else 'probe'
            verdict, defects, evidence = REPAIR, [MISSING], [_ev('missing', source=src)]
        else:
            over, near = _defects(r, zs, sts, base, heights, pos, seen, limits)
            defects = list(dict.fromkeys(d for d, _ in over))
            evidence = [e for _, e in over] or near
            verdict = REPAIR if over else (RECHECK if near else PASS)
        if verdict == RECHECK and done >= limits['max_recheck']:
            verdict = HOLD
            evidence = evidence + [_ev('recheck_limit', done, limits['max_recheck'], 'history')]
        elif verdict == REPAIR and was_repaired:
            verdict = HOLD
            evidence = evidence + [_ev('failed_after_repair', source='history')]
        cells.append({'cell_id': c, 'verdict': verdict, 'defects': defects, 'evidence': evidence,
                      'attempt': done + 1, 'repaired': was_repaired, 'accepted': bool(r.get('accepted')),
                      'ref_z_mm': None if ref is None else round(ref, 3)})
    return {'ref_z_mm': ref, 'cells': cells,
            'counts': {v: sum(x['verdict'] == v for x in cells) for v in VERDICTS}}
