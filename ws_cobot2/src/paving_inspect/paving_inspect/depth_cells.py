"""06-1 여러 자리로 가서 재는 깊이 단차. ROS·로봇 없음.

깊이 오차는 화면 자리마다 얼룩처럼 달라서, 한곳에서 여러 장 찍으면 늘 같은 오차가 남는다 (12-28: 카메라를 63 mm 높이니 값이 달라짐).
그래서 줄눈 하나를 그것이 보이는 모든 자리에서 재고 평균한다. 같은 줄눈이 화면의 다른 자리에 찍히므로 얼룩 오차가 줄고, 자리마다 잰 값의 차이(view_gap_mm)로 그 크기를 안다.
가장자리로 갈수록 부드럽게 커지는 오차는 이웃 칸에 거의 똑같이 들어가 한곳에서 재도 단차를 거의 만들지 않는다.
단차는 늘 사진 한 장 안의 두 칸을 비교한 값이라, 로봇이 옮겨 다닐 때의 높이 오차는 섞이지 않는다.
"""
import math

import numpy as np

from .depth_step import HEIGHT, MISSING, OK, OVER, TILT, UNCERTAIN, _height, cell_plane, joints


def view_level(base, T0, T):
    """전체 사진에서 찾은 기준면을 다른 촬영 자리로 옮김. 보이는 기울기는 주로 카메라 것이라 카메라 바로 밑 높이를 같게 둔다. 점을 거르는 데만 쓴다."""
    a, b, c = base['level']['coef']
    return a, b, c + a * (T0[0, 3] - T[0, 3]) + b * (T0[1, 3] - T[1, 3])


def _pair(pa, pb, xys):
    """두 칸이 다 보인 장들의 비교 위치별 단차 (장수 x 3)."""
    return np.array([[_height(p[1], q) - _height(r[1], q) for q in xys] for p, r in zip(pa, pb) if p[0] == OK and r[0] == OK])


def measure_cells(base, T0, cells, views, K, frame, block, surface, joint):
    """base: 전체 사진의 measure_aligned 결과 (기준면을 찾은 것), cells: 자리를 맞춘 칸, views {자리 번호: (깊이 목록, T)}.
    반환은 measure_steps 와 같은 모양. joints 에 views(쓴 자리 수), view_gap_mm(자리마다 잰 값의 최대 - 최소) 가 더 있다."""
    by, pairs = {c.cell_id: c for c in cells}, joints(cells, frame, block, surface['edge_mm'])
    seen, refs = {}, {}
    for n, (depths, T) in views.items():
        refs[n] = view_level(base, T0, T)
        seen[n] = {q: [cell_plane(d, K, T, by[q], frame, block, surface, refs[n]) for d in depths] for q in by}
    state, why = {}, {}
    for n in by:                                                 # 칸이 있는지·재졌는지는 가장 가까운 자리에서 본 것으로
        xy = np.array(frame.to_base(*by[n].center_uv)[:2])
        v = min(views, key=lambda q: np.linalg.norm(views[q][1][:2, 3] - xy))
        kinds = [r[0] for r in seen[v][n]]
        top = max((OK, MISSING, UNCERTAIN), key=kinds.count) if kinds else UNCERTAIN
        ok = kinds and kinds.count(top) >= joint['min_frames'] * len(kinds)
        state[n] = top if ok else UNCERTAIN
        why[n] = None if state[n] != UNCERTAIN else next((r[3] for r in seen[v][n] if r[0] == UNCERTAIN), 'few_frames')

    out, local = [], {}
    for a, b, xys in pairs:
        res = {'cell_a': a, 'cell_b': b, 'status': UNCERTAIN, 'step_mm': None, 'worst_mm': None, 'spread_mm': None, 'err_mm': None,
               'height_mm': None, 'worst_dev_mm': None, 'cause': None, 'frames': 0, 'reason': None, 'views': 0, 'view_gap_mm': None}
        out.append(res)
        if MISSING in (state[a], state[b]):
            res.update(status=MISSING, reason='missing_cell')
            continue
        if UNCERTAIN in (state[a], state[b]):
            res['reason'] = 'uncertain_cell'
            continue
        med, var, spread, high, tilt = [], [], 0.0, [], []
        for n in seen:
            d = _pair(seen[n][a], seen[n][b], xys)
            if len(d) == 0 or len(d) < joint['min_frames'] * len(seen[n][a]):
                continue
            med.append(np.median(d, 0))
            var.append(d.var(0) / len(d))
            spread, res['frames'] = max(spread, float(d.std(0).max())), res['frames'] + len(d)
            dev = {q: float(np.median([p[2] for p in seen[n][q] if p[0] == OK])) for q in (a, b)}
            high.append(dev[a] - dev[b])
            tilt.append([[float(np.median([_height(p[1], xy) for p in seen[n][q] if p[0] == OK])) - _height(refs[n], xy) - dev[q] for xy in xys]
                         for q in (a, b)])
        if not med:
            res['reason'] = 'few_frames'
            continue
        m = np.mean(med, 0)
        err = joint['noise_k'] * 1.253 * np.sqrt(np.sum(var, 0)) / len(med) + joint['repeat_mm']
        w = int(np.argmax(np.abs(m)))
        res.update(step_mm=round(float(m[0]), 2), worst_mm=round(float(m[w]), 2), spread_mm=round(spread, 2), err_mm=round(float(err[w]), 2),
                   height_mm=round(float(np.mean(high)), 2), views=len(med),
                   view_gap_mm=round(float(np.ptp([q[w] for q in med])), 2) if len(med) > 1 else None)
        local[a, b] = np.mean(tilt, 0)[:, w]
        if spread > joint['max_spread_mm']:
            res['reason'] = 'spread'
        elif (np.abs(m) - err > joint['limit_mm']).any():
            res.update(status=OVER, cause=HEIGHT if abs(res['height_mm']) > joint['limit_mm'] else TILT)
        elif (np.abs(m) + err <= joint['limit_mm']).all():
            res['status'] = OK
        else:
            res['reason'] = 'near_limit'

    dev = _chain(out, {c['cell_id']: c['dev_mm'] for c in base['cells']}, [n for n in by if state[n] == OK])
    for j in out:
        if (j['cell_a'], j['cell_b']) in local:
            j['worst_dev_mm'] = [round(float(dev[n] + t), 2) for n, t in zip((j['cell_a'], j['cell_b']), local[j['cell_a'], j['cell_b']])]
    return {'level': base['level'], 'shift_mm': base.get('shift_mm'), 'joints': out,
            'cells': [{'cell_id': n, 'status': state[n], 'reason': why[n], 'dev_mm': None if n not in dev else round(float(dev[n]), 2)} for n in sorted(by)]}


def _chain(js, first, ids):
    """칸마다 기준면에서 벗어난 높이: 이웃 높이 차를 이어 맞춘 것 (수준 측량처럼). 전체 높이는 전체 사진 값(first)의 평균에 맞춘다."""
    at = {n: i for i, n in enumerate(ids)}
    rows, z = [], []
    for j in js:
        if j['height_mm'] is not None:
            r = np.zeros(len(ids))
            r[at[j['cell_a']]], r[at[j['cell_b']]] = 1, -1
            rows.append(r)
            z.append(j['height_mm'])
    for n in ids:                                                # 약하게 붙들어 둠: 이웃이 없는 칸은 전체 사진 값 그대로
        r = np.zeros(len(ids))
        r[at[n]] = 0.01
        rows.append(r)
        z.append(0.01 * (first.get(n) or 0.0))
    return dict(zip(ids, np.linalg.lstsq(np.array(rows), np.array(z), rcond=None)[0])) if ids else {}


def reachable(pose, max_xy):
    """베이스에서 수평 max_xy 보다 멀면 X 만 줄인 자세 (팔이 다 펴지지 않게)."""
    r = math.hypot(pose[0], pose[1])
    return list(pose) if r <= max_xy else [math.copysign(math.sqrt(max_xy ** 2 - pose[1] ** 2), pose[0]), *pose[1:]]
