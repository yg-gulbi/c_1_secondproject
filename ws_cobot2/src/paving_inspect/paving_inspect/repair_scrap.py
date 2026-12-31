"""07-2 블록을 뺀 자리를 스크래퍼로 고르기: 각도·경로 계산과 밀기 동작 순서. ROS 없음 (로봇·그리퍼는 넘겨받는다). 길이 mm.

앞부분 (계산, 로봇을 움직이지 않음): 깊이 영상 → 빈 자리의 길이와 폭(find_gap) → 날이 들어가는 각도(yaw_limits) → 밀기 순서(plan_scrape).
  높이는 모두 이웃 블록 윗면이 0 이다 (depth_step.find_level 의 기준면). 카메라의 절대 높이 오차가 들어가지 않는다.
  비스듬히 밀기는 두 단계다. move: 높은 쪽 자갈을 꺼진 쪽으로 옮긴다. trim: 남은 솟은 곳을 깎는다.
  자갈 계산(gravel.py)은 실물과 비교하지 않았다.
뒷부분 (밀기): plan_push 가 날을 세워 X축과 나란히 왕복하는 순서를 정하고(실물은 이 방식), run_push 가 스크래퍼를 집어 밀고 다시 꽂는다.
  날끝 높이는 치수로 계산하지 않고, 블록 윗면에 날을 대서 잰 값(config 의 zero)을 쓴다.
설정: config/repair_scrap.yaml (calc 는 계산 값, plan 은 그중 이 밀기에서 바꾸는 값). 예전 이름 repair_scrape.py + repair_push.py 를 합침 (12-28).
"""
import copy
import math
import time
import warnings
from dataclasses import asdict, dataclass

import cv2
import numpy as np

from .depth_step import _height, roi_points
from .gravel import CELL, blade_axes, relax, sweep
from .pattern_cells import cell_size

FLAT, SCRAPE, SUPPLY, EXCESS, HOLD = 'FLAT', 'SCRAPE', 'SUPPLY', 'EXCESS', 'HOLD'
DIGS = np.round(np.arange(-1.0, 4.01, 0.1), 1)      # 파이는 깊이의 후보. 음수는 날이 생각보다 높다는 뜻
SECTION = 25.0                     # 이 크기로 나눠 평균 높이를 본다 (블록 폭)


@dataclass
class Gap:
    """빈 자리. 작업 영역 u, v 좌표."""
    u0: float
    u1: float
    v0: float
    v1: float

    @property
    def size(self):
        return self.u1 - self.u0, self.v1 - self.v0


def check_config(cfg):
    """빠지거나 잘못된 값이면 ValueError (조용히 기본값을 쓰지 않는다)."""
    keys = {'blade': ('length_mm', 'thick_mm', 'clear_u_mm', 'clear_v_mm'), 'gravel': ('dig_mm', 'repose_deg', 'slip'),
            'gap': ('margin_mm', 'floor_below_mm', 'max_empty'), 'bed': ('seat_mm', 'settle_mm', 'volume_tol_mm'),
            'accept': ('flat_mm', 'high_mm', 'low_mm'),
            'plan': ('tries', 'move_max', 'trim_max', 'candidates', 'push_max_ml', 'max_cut_mm', 'min_move_mm', 'seed')}
    for sec, names in keys.items():
        for k in names:
            v = (cfg.get(sec) or {}).get(k)
            least = DIGS[0] if k == 'dig_mm' else 0
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v < least:
                raise ValueError(f'repair_scrap.yaml calc.{sec}.{k} 는 {least:g} 이상 숫자여야 합니다: {v!r}')
    return cfg


# ---- 깊이 영상 → 높이 지도와 빈 자리
def height_map(depths, K, T, frame, ref, rect, below):
    """rect (u0, u1, v0, v1) 의 1 mm 격자 높이. 이웃 블록 윗면(ref)이 0. 점이 없는 칸은 nan, 화면 밖이면 None.
    below: 바닥이 윗면보다 이만큼 낮다고 보고 화면에서 찾는다."""
    u0, u1, v0, v1 = rect
    mid = ((u0 + u1) / 2, (v0 + v1) / 2)
    d = np.stack(depths).astype(np.float32)
    d[d == 0] = np.nan
    seen = np.isfinite(d).any(0)
    med = np.zeros(d.shape[1:])
    med[seen] = np.nanmedian(d[:, seen], 0)
    got = roi_points(med, K, T, mid, ((u1 - u0) / 2 + 8, (v1 - v0) / 2 + 8), _height(ref, frame.to_base(*mid)) - below / 2, frame)
    if got is None:
        return None
    p, a = got[0], math.radians(frame.yaw_deg)
    dx, dy = p[0] - frame.origin_xy[0], p[1] - frame.origin_xy[1]
    n, m = int(round(u1 - u0)), int(round(v1 - v0))
    i = np.floor(dx * math.cos(a) + dy * math.sin(a) - u0).astype(int)
    j = np.floor(-dx * math.sin(a) + dy * math.cos(a) - v0).astype(int)
    ok = (i >= 0) & (i < n) & (j >= 0) & (j < m)
    key, h = i[ok] * m + j[ok], (p[2] - _height(ref, p))[ok]
    order = np.lexsort((h, key))
    key, h = key[order], h[order]
    cells, first, count = np.unique(key, return_index=True, return_counts=True)
    out = np.full(n * m, np.nan)
    out[cells] = (h[first + (count - 1) // 2] + h[first + count // 2]) / 2
    return out.reshape(n, m)


def _run(ok, mid):
    """mid 를 포함해 이어진 참의 구간 [a, b). 없으면 None."""
    if not ok[mid]:
        return None
    a = b = mid
    while a > 0 and ok[a - 1]:
        a -= 1
    while b < len(ok) and ok[b]:
        b += 1
    return a, b


def _edge(profile, k, step, blur):
    """안쪽에서 step 방향으로 나가며, 바닥과 바깥 높이의 중간을 넘기 전 마지막 칸. k: 높이 한계로 찾은 마지막 바닥 칸.
    깊이가 번져서 높이 한계만 쓰면, 바깥이 낮은 경계석일 때 그 위까지 바닥으로 본다. k 보다 넓게는 잡지 않는다."""
    def level(a, b):
        q = [profile[i] for i in range(min(a, b), max(a, b) + 1) if 0 <= i < len(profile) and np.isfinite(profile[i])]
        return float(np.median(q)) if len(q) >= 3 else None
    b = int(blur)
    inside, outside = level(k - step * (b + 6), k - step * (b + 2)), level(k + step * (b - 1), k + step * (b + 5))
    if inside is None or outside is None or outside <= inside:
        return k
    i, mid = k - step * (b + 2), (inside + outside) / 2
    while i != k and not profile[i + step] > mid:
        i += step
    return i


def find_gap(z, origin, cfg, limit=None):
    """1 mm 높이 지도에서 가운데의 빈 자리를 찾는다. 반환 (Gap 또는 None, 이유).
    지도 끝까지 바닥이면 어디까지 비었는지 모르므로 no_edge. limit (u0, u1, v0, v1): 이보다 넓게 잡지 않는다."""
    floor = np.where(np.isfinite(z), z < -cfg['floor_below_mm'], False)
    n, m = z.shape
    near = slice(m // 2 - 8, m // 2 + 8)
    ru = _run(floor[:, near].mean(1) >= 0.5, n // 2)
    if ru is None:
        return None, 'no_gap'
    rv = _run(floor[ru[0]:ru[1]].mean(0) >= 0.5, m // 2)
    if rv is None:
        return None, 'no_gap'
    ru = _run(floor[:, rv[0]:rv[1]].mean(1) >= 0.5, n // 2)
    if ru is None:
        return None, 'no_gap'
    if ru[0] == 0 or rv[0] == 0 or ru[1] == n or rv[1] == m:
        return None, 'no_edge'
    b = cfg['edge_mm']
    if min(ru[1] - ru[0], rv[1] - rv[0]) <= 4 * b:
        return None, 'no_gap'
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)    # 모두 빈 줄
        pu, pv = np.nanmedian(z[:, rv[0]:rv[1]], 1), np.nanmedian(z[ru[0]:ru[1]], 0)
    (u0, v0), (u1, v1) = ((_edge(p, r[0], -1, b) for p, r in ((pu, ru), (pv, rv))), (_edge(p, r[1] - 1, 1, b) + 1 for p, r in ((pu, ru), (pv, rv))))
    g = [float(q) for q in (origin[0] + u0, origin[0] + u1, origin[1] + v0, origin[1] + v1)]
    if limit is not None:
        g = [max(g[0], math.ceil(limit[0])), min(g[1], math.floor(limit[1])), max(g[2], math.ceil(limit[2])), min(g[3], math.floor(limit[3]))]
        if min(g[1] - g[0], g[3] - g[2]) <= 4 * b:
            return None, 'no_gap'
    return Gap(*(float(q) for q in g)), None


def bed_map(z, origin, gap, cfg):
    """빈 자리 안쪽만 CELL 격자로. 반환 (지도, 이유). 남은 블록이나 물건이 있으면 obstacle, 안 보이는 곳이 많으면 no_depth."""
    k = int(CELL)
    n, m = (int(q // CELL) for q in gap.size)
    a, b = int(round(gap.u0 - origin[0])), int(round(gap.v0 - origin[1]))
    q = z[a:a + n * k, b:b + m * k].reshape(n, k, m, k).transpose(0, 2, 1, 3).reshape(n, m, k * k)
    good = np.isfinite(q)
    cnt = good.sum(-1)
    if (cnt == 0).mean() > cfg['max_empty']:
        return None, 'no_depth'
    out = np.where(cnt > 0, np.where(good, q, 0).sum(-1) / np.maximum(cnt, 1), np.nan)
    while np.isnan(out).any():                             # 빈 칸은 둘레 값의 평균으로
        w = np.isfinite(out).astype(float)
        s = cv2.blur(np.nan_to_num(out), (3, 3), borderType=cv2.BORDER_REFLECT)
        c = cv2.blur(w, (3, 3), borderType=cv2.BORDER_REFLECT)
        out = np.where(w > 0, out, np.where(c > 0, s / np.maximum(c, 1e-9), np.nan))
    e = int(math.ceil(cfg['edge_mm'] / CELL))
    if n > 2 * e + 4 and m > 2 * e + 4:
        if (_smooth(out)[e:-e, e:-e] > -cfg.get('obstacle_above_mm', cfg['floor_below_mm'])).any():
            return None, 'obstacle'
        out = np.pad(out[e:-e, e:-e], e, 'edge')           # 번진 가장자리는 바로 안쪽 높이로
    return out, None


# ---- 날이 들어가는 각도
def _room(size, yaw, blade):
    """그 각도에서 날 가운데가 움직일 수 있는 (u, v) 반거리. 음수면 안 들어간다."""
    a = np.radians(np.abs(np.asarray(yaw, float)))
    s, c, L, t = np.sin(a), np.cos(a), blade['length_mm'], blade['thick_mm']
    return (size[0] - L * s - t * c) / 2 - blade['clear_u_mm'], (size[1] - L * c - t * s) / 2 - blade['clear_v_mm']


def yaw_limits(size, blade):
    """빈 자리 (길이, 폭) 에 날이 들어가는 각도 범위 (최소, 최대) 도. 부호는 양쪽 다 된다. 없으면 None."""
    deg = np.arange(0, 91)
    ru, rv = _room(size, deg, blade)
    ok = deg[(ru >= 0) & (rv >= 0)]
    if len(ok) == 0:
        return None
    cut = np.nonzero(np.diff(ok) > 1)[0]                    # 끊긴 구간이 있으면 작은 각도 쪽
    return int(ok[0]), int(ok[cut[0]] if len(cut) else ok[-1])


# ---- 바닥 평가
def _smooth(z):
    """이웃 3x3 칸(6 mm) 평균. 깊이 노이즈로 튄 칸 하나를 솟은 곳으로 보지 않기 위함."""
    return cv2.blur(np.asarray(z, np.float64), (3, 3), borderType=cv2.BORDER_REFLECT)


def _smooth_many(z):
    p = np.pad(z, ((0, 0), (1, 1), (1, 1)), mode='symmetric')
    p = p[:, :-2] + p[:, 1:-1] + p[:, 2:]
    return (p[..., :-2] + p[..., 1:-1] + p[..., 2:]) / 9


def _sections(e):
    """[밀기 수, u, v] 를 약 25 mm 구역으로 나눈 평균 [밀기 수, 구역]."""
    n, m = (max(1, int(round(k * CELL / SECTION))) for k in e.shape[1:])
    return np.stack([s.mean((1, 2)) for r in np.array_split(e, n, axis=1) for s in np.array_split(r, m, axis=2)], 1)


def rate(z):
    """바닥 [..., u, v] → (구역 평균이 전체 평균에서 가장 벗어난 양, 가장 솟은 양, 가장 파인 양). 모두 0 이상."""
    q = z[None] if z.ndim == 2 else z
    e = q - q.mean((1, 2), keepdims=True)
    g = _smooth_many(e)
    out = np.abs(_sections(e)).max(1), np.maximum(g.max((1, 2)), 0), np.maximum(-g.min((1, 2)), 0)
    return tuple(float(k[0]) for k in out) if z.ndim == 2 else out


def badness(r, accept):
    """허용값에 대한 비율 중 가장 큰 것. 1 이하면 합격."""
    return max(r[0] / accept['flat_mm'], r[1] / accept['high_mm'], r[2] / accept['low_mm'])


def accepted(r, accept):
    return badness(r, accept) <= 1.0


def _cost(z, stage):
    """고를 때 쓰는 점수 (작을수록 좋음). 가장 나쁜 구역 하나만 보면 옮기는 도중을 나쁘게 봐서 막히므로 구역 전체의 제곱평균을 쓴다.
    move 는 자갈을 옮기는 중이라 솟은 곳을 따지지 않는다."""
    all_, rough = np.sqrt((_sections(z - z.mean((1, 2), keepdims=True)) ** 2).mean(1)), z.std((1, 2))
    if stage == 'move':
        return all_ + 0.15 * rough
    flat, high, low = rate(z)
    return all_ + 0.3 * flat + 0.3 * rough + 0.25 * np.maximum(high - 1.5, 0) + 0.1 * np.maximum(low - 1.5, 0)


# ---- 밀기 고르기
def _candidates(rng, z, size, limits, blade, plan, count):
    lo, hi = limits
    yaw = np.where(rng.random(count) < 0.35, rng.uniform(lo, min(lo + 6, hi), count), rng.uniform(lo, hi, count))
    yaw = yaw * rng.choice([-1, 1], count)
    ru, rv = (np.maximum(q, 0) for q in _room(size, yaw, blade))
    mid = np.array(size) / 2
    ends = [mid[0] + rng.uniform(-1, 1, count) * ru, mid[1] + rng.uniform(-1, 1, count) * rv,
            mid[0] + rng.uniform(-1, 1, count) * ru, mid[1] + rng.uniform(-1, 1, count) * rv]
    tip = plan['low'] + rng.uniform(0, max(1.0, z.max() - z.mean() + 1.5), count)
    s = np.stack([*ends, yaw, tip], 1)
    _, n = blade_axes(yaw)
    return s[np.abs(((s[:, 2:4] - s[:, :2]) * n).sum(1)) >= plan['min_move_mm']]


def _refine(rng, best, size, limits, blade, plan, count):
    """좋은 밀기 둘레를 조금씩 바꾼 것."""
    s = np.repeat(best, count, axis=0) + rng.normal(size=(len(best) * count, 6)) * [6, 6, 6, 6, 5, 0.4]
    s[:, 4] = np.where(s[:, 4] < 0, -1, 1) * np.clip(np.abs(s[:, 4]), *limits)
    ru, rv = (np.maximum(q, 0) for q in _room(size, s[:, 4], blade))
    for i, r, w in ((0, ru, size[0]), (2, ru, size[0]), (1, rv, size[1]), (3, rv, size[1])):
        s[:, i] = np.clip(s[:, i], w / 2 - r, w / 2 + r)
    s[:, 5] = np.maximum(s[:, 5], plan['low'])
    _, n = blade_axes(s[:, 4])
    return s[np.abs(((s[:, 2:4] - s[:, :2]) * n).sum(1)) >= plan['min_move_mm']]


def choose(z, stage, size, limits, cfg, rng):
    """다음 밀기 하나. 반환 (밀기, 밀고 난 바닥, 민 양 mL) 또는 나아지는 것이 없으면 None."""
    blade, g = cfg['blade'], cfg['gravel']
    plan = dict(cfg['plan'], low=z.mean() - cfg['plan']['max_cut_mm'] + g['dig_mm'])      # 실제로 파이는 깊이를 제한

    def score(s):
        out, ml = sweep(z, s, blade, g)
        use = np.nonzero(ml <= plan['push_max_ml'])[0]
        use = use[np.argsort(_cost(out[use], 'move'))[:80]]    # 무너지는 계산은 오래 걸려 가망 있는 것만
        out = relax(out[use], g['repose_deg'], 20)
        return _cost(out, stage), out, ml[use], s[use]
    s = _candidates(rng, z, size, limits, blade, plan, int(plan['candidates']))
    if len(s) == 0:
        return None
    c, out, ml, s = score(s)
    if len(s) == 0:
        return None
    more = _refine(rng, s[np.argsort(c)[:6]], size, limits, blade, plan, 15)
    if len(more):
        c, out, ml, s = (np.concatenate(q) for q in zip((c, out, ml, s), score(more)))
    i = int(np.argmin(c))
    if c[i] > _cost(z[None], stage)[0] - 0.02:
        return None
    return s[i], out[i], float(ml[i])


def plan_scrape(z, gap, frame, cfg):
    """바닥 지도(bed_map)와 빈 자리로 밀기 순서를 정한다.

    status: FLAT 고를 것 없음 | SCRAPE 밀기 | SUPPLY 자갈 부족 | EXCESS 자갈 남음 | HOLD 날이 안 들어가거나 나아지지 않음.
    양이 모자라거나 남으면 고르기 전에 양부터 맞춘다. 밀기로는 평균 높이가 바뀌지 않기 때문이다.
    strokes 의 tip_mm 은 이웃 블록 윗면 기준 날끝 높이다. 로봇 높이로 바꾸려면 블록 윗면을 로봇으로 한 번 재서 더해야 한다."""
    check_config(cfg)
    size, bed, acc, plan = gap.size, cfg['bed'], cfg['accept'], cfg['plan']
    limits = yaw_limits(size, cfg['blade'])
    target = -bed['seat_mm'] + bed['settle_mm']            # 다지면 내려갈 만큼 높게
    off = float(z.mean()) - target
    now = rate(z)
    res = {'status': HOLD, 'reason': None, 'gap': asdict(gap), 'gap_size_mm': [round(q, 1) for q in size],
           'yaw_limits_deg': None if limits is None else list(limits), 'target_mm': round(target, 2),
           'mean_off_mm': round(off, 2), 'volume_ml': round(off * size[0] * size[1] / 1000, 1),
           'before': _rate_dict(now), 'expected': None, 'expected_ok': False, 'strokes': []}
    if abs(off) > bed['volume_tol_mm']:
        res.update(status=SUPPLY if off < 0 else EXCESS, reason='volume')
        return res
    if accepted(now, acc):
        res.update(status=FLAT, expected=_rate_dict(now), expected_ok=True)
        return res
    if limits is None:
        res['reason'] = 'blade_does_not_fit'
        return res
    z, best = np.asarray(z, float), (badness(now, acc), now, [])
    for k in range(int(plan['tries'])):                    # 고르기에 무작위가 있어 몇 번 해 보고 가장 나은 것
        got = _search(z, size, limits, cfg, np.random.default_rng([int(plan['seed']), k]))
        if got[0] < best[0] - 1e-9:
            best = got
        if best[0] <= 1.0:
            break
    if not best[2]:
        res['reason'] = 'no_better_stroke'
        return res
    res.update(status=SCRAPE, expected=_rate_dict(best[1]), expected_ok=best[0] <= 1.0,
               strokes=[_stroke(*q, gap, frame) for q in best[2]])
    return res


def _search(z, size, limits, cfg, rng):
    """밀기를 하나씩 이어 붙인다. 반환 (badness, rate, 가장 나았던 때까지의 밀기)."""
    acc, plan, done = cfg['accept'], cfg['plan'], []
    r = rate(z)
    best = (badness(r, acc), r, [])
    # 구역 평균이 이미 맞으면 옮기기를 건너뛴다. 다시 찍고 계획할 때 거의 고른 바닥을 흐트러뜨리지 않게
    stages = [('move', plan['move_max'])] if r[0] > acc['flat_mm'] else []
    for stage, most in stages + [('trim', plan['trim_max'])]:
        for _ in range(int(most)):
            if best[0] <= 1.0 or (stage == 'move' and r[0] <= acc['flat_mm'] / 2):
                break
            got = choose(z, stage, size, limits, cfg, rng)
            if got is None:
                break
            z, r = got[1], rate(got[1])
            done.append((stage, got[0], got[2]))
            if badness(r, acc) < best[0]:
                best = (badness(r, acc), r, list(done))
    return best


def learn_dig(history, gap, cfg):
    """실제로 민 전후 지도에서 날이 파고드는 깊이(gravel.dig_mm)를 구한다. 날 높이가 조금 틀린 것도 여기에 섞여 함께 맞춰진다.
    history: [(밀기 전 지도, 민 뒤 지도, 밀기 dict)]. 다음 계획 전에 cfg['gravel']['dig_mm'] 에 넣어 쓴다.
    아무것도 안 밀렸으면 얕다는 것만 알 수 있으므로, 설명되는 값 중 가장 깊은 쪽을 고른다 (한꺼번에 깊이 내려가지 않게)."""
    if not history:
        return cfg['gravel']['dig_mm']
    err = np.zeros(len(DIGS))
    for before, after, s in history:
        a = [s['start_uv'][0] - gap.u0, s['start_uv'][1] - gap.v0, s['end_uv'][0] - gap.u0, s['end_uv'][1] - gap.v0, s['yaw_deg']]
        out, _ = sweep(before, [[*a, s['tip_mm'] - d] for d in DIGS], cfg['blade'], dict(cfg['gravel'], dig_mm=0.0))
        err += _smooth_many(np.abs(relax(out, cfg['gravel']['repose_deg'], 20) - after)).mean((1, 2))
    return float(DIGS[np.nonzero(err <= err.min() + 0.01 * len(history))[0][-1]])


def _rate_dict(r):
    return {'flat_mm': round(r[0], 2), 'high_mm': round(r[1], 2), 'low_mm': round(r[2], 2)}


def _stroke(stage, s, ml, gap, frame):
    a, b = ((gap.u0 + s[i], gap.v0 + s[i + 1]) for i in (0, 2))
    return {'stage': stage, 'yaw_deg': round(float(s[4]), 1), 'start_uv': [round(float(q), 2) for q in a], 'end_uv': [round(float(q), 2) for q in b],
            'start_xy': [round(float(q), 2) for q in frame.to_base(*a)], 'end_xy': [round(float(q), 2) for q in frame.to_base(*b)],
            'blade_base_deg': round((90.0 - float(s[4]) + frame.yaw_deg) % 180.0, 1),      # BASE X축에서 잰 날의 방향
            'tip_mm': round(float(s[5]), 2), 'push_ml': round(ml, 1)}


def look(depths, K, T, cells, frame, block, ref, cfg, gap=None):
    """뺀 칸들(cells)의 자리를 깊이 영상에서 찾는다. 반환 (바닥 지도, Gap, 이유). gap 을 주면 그 자리를 그대로 쓴다 (민 전후를 비교할 때)."""
    from .pattern_cells import cell_size
    check_config(cfg)
    if not cells or not depths:
        raise ValueError('뺀 칸과 깊이 영상이 있어야 합니다')
    m, over = cfg['gap']['margin_mm'], cfg['gap']['over_mm']
    half = np.array([cell_size(c, block) for c in cells], float) / 2
    mid = np.array([c.center_uv for c in cells], float)
    lo, hi = np.floor((mid - half).min(0) - m), np.ceil((mid + half).max(0) + m)
    if gap is not None:
        lo = np.floor(np.minimum(lo, [gap.u0, gap.v0]))
        hi = np.ceil(np.maximum(hi, [gap.u1, gap.v1]))
    z = height_map(depths, K, T, frame, ref, (lo[0], hi[0], lo[1], hi[1]), cfg['bed']['seat_mm'])
    if z is None:
        return None, None, 'out_of_view'
    if gap is None:
        (a, c), (b, e) = (mid - half).min(0) - over, (mid + half).max(0) + over
        gap, why = find_gap(z, lo, cfg['gap'], (a, b, c, e))
        if gap is None:
            return None, None, why
    bed, why = bed_map(z, lo, gap, cfg['gap'])
    return bed, gap, why


def plan_from_depth(depths, K, T, cells, frame, block, ref, cfg):
    """뺀 칸 목록(cells)의 자리를 깊이 영상에서 찾아 밀기를 정한다. ref: find_level 이 찾은 이웃 블록 윗면. 반환 plan_scrape 의 결과."""
    bed, gap, why = look(depths, K, T, cells, frame, block, ref, cfg)
    if bed is None:
        got = {} if gap is None else {'gap': asdict(gap), 'gap_size_mm': [round(q, 1) for q in gap.size]}
        return {'status': HOLD, 'gap': None, 'strokes': [], 'expected_ok': False, 'reason': why, **got}
    return plan_scrape(bed, gap, frame, cfg)


# ---- 밀기 (예전 repair_push.py) ----
class PushAbort(RuntimeError):
    """시험 중단. holding 이면 스크래퍼를 쥔 채 멈춘 것."""

    def __init__(self, msg, holding=False):
        super().__init__(msg)
        self.holding = holding


class ForceWatch:
    """힘을 보면서 직선으로 움직인다. 출발 전 힘과 limit 넘게 달라지면 정지 명령을 보내고 PushAbort."""

    def __init__(self, robot):
        self.robot = robot
        self.peak = 0.0

    def _force(self):
        return np.array(self.robot.dr.get_tool_force(self.robot.dr.DR_BASE)[:3], float)

    def rest(self):
        """멈춰 있을 때의 힘. 로봇의 힘 값은 0.1 초마다 바뀌므로 0.5 초 평균."""
        time.sleep(0.3)
        got, t = [], time.monotonic()
        while time.monotonic() - t < 0.5:
            got.append(self._force())
            time.sleep(0.02)
        return np.mean(got, 0)

    def move(self, pose, vel, rest, limit, what):
        r, dr = self.robot, self.robot.dr
        why = r.ws.check(pose)
        if why:
            raise ValueError(f'이동 거부 (SR-S06): {why}')
        r.log.info(f"{what} → x={pose[0]:.1f} y={pose[1]:.1f} z={pose[2]:.1f}, {vel} mm/s, 힘 한계 {limit:.0f} N")
        far = math.dist(r.current_pos()[:3], pose[:3])
        self.peak, end = 0.0, time.monotonic() + 5 + 2 * far / vel
        if dr.amovel(r.posx(*pose), vel=vel, acc=2 * vel, ref=dr.DR_BASE, mod=dr.DR_MV_MOD_ABS) not in (0, None):
            raise PushAbort(f'{what}: 이동 명령이 거부됨 (펜던트 알람 확인)', holding=True)
        idle = 0
        while True:
            df = float(np.linalg.norm(self._force() - rest))
            self.peak = max(self.peak, df)
            if df > limit:
                r._move_stop()
                time.sleep(0.3)
                raise PushAbort(f"{what}: 힘이 {df:.1f} N 변함 (한계 {limit:.0f}), 멈춘 자리 X {r.current_pos()[0]:.1f}, Y {r.current_pos()[1]:.1f}, Z {r.current_pos()[2]:.1f}", holding=True)
            idle = idle + 1 if dr.check_motion() == 0 else 0
            left = math.dist(r.current_pos()[:3], pose[:3]) if idle else far
            if idle and left < 1.0:
                return self.peak
            if idle > 50 or time.monotonic() > end:                   # 명령 직후의 0 은 아직 출발 전일 수 있어 조금 기다린다
                r._move_stop()
                raise PushAbort(f'{what}: 목표에 도착하지 못함', holding=True)
            time.sleep(0.01)


# ---- 계산
def merge(cfg):
    """repair_scrap.yaml 의 calc(각도·경로 계산 값)에 plan 의 바꾸는 값을 덮은 것."""
    out = copy.deepcopy(cfg['calc'])
    for k, v in cfg['plan'].items():
        if isinstance(v, dict):
            out[k].update(v)
    return out


def touch_cell(cells, res, gone, block, cfg):
    """날을 대 볼 블록: 고른 블록 중 뺀 자리에서 가장 가까운 것. 바로 옆 블록은 한쪽이 비어 기울 수 있어 뺀다. 반환 (칸, 높이, 날 각도)."""
    info = {c['cell_id']: c for c in res['cells']}
    out = [c for c in cells if c.cell_id in gone]
    lo, hi = min(c.center_uv[0] - cell_size(c, block)[0] / 2 for c in out), max(c.center_uv[0] + cell_size(c, block)[0] / 2 for c in out)

    def away(c):
        return max(lo - c.center_uv[0], c.center_uv[0] - hi) - cell_size(c, block)[0] / 2
    ok = [c for c in cells if c.cell_id not in gone and info[c.cell_id]['status'] == 'OK' and abs(info[c.cell_id]['dev_mm']) <= cfg['touch']['max_dev_mm'] and away(c) > 5]
    if not ok:
        raise PushAbort('날을 대 볼 고른 블록이 없음')
    c = min(ok, key=lambda c: (round(away(c)), abs(info[c.cell_id]['dev_mm'])))
    lu, lv = cell_size(c, block)
    return c, info[c.cell_id]['dev_mm'], 0.0 if lv > lu else 90.0


def level_plane(ref, at, T, level):
    """at 에서 ref 와 만나고 기울기는 평소 수평면인 평면. 날은 수평으로 움직이므로, 기운 블록 때문에 기준면이 기울어도 따라가지 않게 한다."""
    from .repair_place import usual_face          # repair_place 가 이 파일의 height_map 을 써서 여기서 부른다
    a, b, _ = usual_face(T, level)
    return np.array([a, b, ref[0] * at[0] + ref[1] * at[1] + ref[2] - a * at[0] - b * at[1]])


def tool_pose(uv, yaw, frame, cfg):
    """날끝 가운데가 (u, v), 날 각도가 yaw 가 되는 TCP 의 [x, y] 와 [rx, ry, rz]. 6번 축이 덜 도는 쪽으로 쥔다 (flatten 브랜치와 같은 규칙)."""
    p, (sx, sy) = cfg['pose'], cfg['blade']['side_mm']
    way = 90.0 - yaw + frame.yaw_deg + (0.0 if yaw < 0 else 180.0)     # 공구 x 축의 BASE 방향
    a = math.radians(way)
    x, y = frame.to_base(*uv)
    rx, ry = p['orient_xy']
    rz = (rx + 180.0 - way + 180.0) % 360.0 - 180.0
    return ([round(x + p['offset_xy'][0] - math.cos(a) * sx - math.sin(a) * sy, 2),
             round(y + p['offset_xy'][1] - math.sin(a) * sx + math.cos(a) * sy, 2)], [rx, ry, round(rz, 2)])


def under_blade(bed, uv, yaw, blade):
    """시작 자리의 날 밑에서 가장 높은 자갈."""
    t, n = blade_axes(yaw)
    u, v = np.meshgrid((np.arange(bed.shape[0]) + .5) * CELL - uv[0], (np.arange(bed.shape[1]) + .5) * CELL - uv[1], indexing='ij')
    on = (np.abs(u * t[0] + v * t[1]) <= blade['length_mm'] / 2) & (np.abs(u * n[0] + v * n[1]) <= blade['thick_mm'] / 2 + CELL)
    return float(bed[on].max())


def straight_strokes(bed, size, scfg, st):
    """날을 세운 채(각도 0) 길이 방향으로 왕복하는 순서. 파이는 깊이가 dig_try 만큼 달라도 고르게 되는 것을 고른다.
    반환 ([(시작 u, 끝 u, 날끝 높이)], 가운데 v, [그때까지의 계산 바닥])."""
    ru, rv = _room(size, 0.0, scfg['blade'])
    if rv < 0 or 2 * ru < st['min_move_mm']:
        raise PushAbort(f'날을 세워서 밀 수 없는 크기 ({size[0]:.0f} x {size[1]:.0f})')
    lo, hi, v = size[0] / 2 - ru, size[0] / 2 + ru, size[1] / 2
    acc, digs = scfg['accept'], np.array(st['dig_try_mm'], float)
    grav = dict(scfg['gravel'], dig_mm=0.0)
    tips = np.arange(st['tips_mm'][1], st['tips_mm'][0] + 1e-6, st['tip_step_mm'])
    moves = [(lo + a, hi - b) if way > 0 else (hi - a, lo + b) for way in (1, -1) for a in st['trim_mm'] for b in st['trim_mm'] if hi - lo - a - b >= st['min_move_mm']]
    tries = [(a, b, float(t)) for a, b in moves for t in tips]
    nd, off = len(digs), len(digs) // 2

    def cost(maps):                                         # 파이는 깊이마다의 평균과 가장 나쁜 것의 중간
        r = rate(maps)
        q = np.maximum.reduce([r[0] / acc['flat_mm'], r[1] / acc['high_mm'], r[2] / acc['low_mm']]).reshape(-1, nd)
        return (q.mean(1) + q.max(1)) / 2
    start = np.repeat(bed[None], nd, 0)
    best = (float(cost(start)[0]), [], [bed])
    beam = [(best[0], [], start, [bed])]
    for _ in range(int(st['strokes_max'])):
        got = []
        for _, done, maps, seen in beam:
            z = np.tile(maps, (len(tries), 1, 1))
            s = [[a, v, b, v, 0.0, t - d] for a, b, t in tries for d in digs]
            out, ml = sweep(z, s, scfg['blade'], grav)
            out = relax(out, scfg['gravel']['repose_deg'], 20)
            c = cost(out)
            ok = ml.reshape(-1, nd).max(1) <= scfg['plan']['push_max_ml']
            for k in np.argsort(c)[:st['beam'] * 3]:
                if ok[k]:
                    got.append((float(c[k]), [*done, tries[k]], out[k * nd:(k + 1) * nd], [*seen, out[k * nd + off]]))
        if not got:
            break
        got.sort(key=lambda q: q[0])
        beam = got[:st['beam']]
        if beam[0][0] < best[0] - st['more_worth']:
            best = (beam[0][0], beam[0][1], beam[0][3])
    return best[1], v, best[2]


def see_bed(depths, K, T, cells, res, frame, block, gone, cfg, scfg, level, last=None):
    """뺀 자리의 바닥과 크기. cells, res: measure_aligned 의 결과. gone: 뺀 칸 번호들. scfg: merge 결과. 못 읽으면 PushAbort.
    last: 밀기 전의 view. 주면 그때와 같은 자리로 본 바닥(same)과 가장자리가 옮겨진 양도 구한다."""
    from .repair_place import usual_face
    if res['level']['status'] != 'OK':
        raise PushAbort(f"블록 윗면 기준을 못 찾음 ({res['level']['reason']})")
    info = {c['cell_id']: c for c in res['cells']}
    out = [c for c in cells if c.cell_id in gone]
    if len(out) != len(set(gone)) or not out:
        raise PushAbort(f'없는 칸 번호가 있음: {sorted(gone)}')
    left = [c.cell_id for c in out if info[c.cell_id]['status'] == 'OK']
    if left:
        raise PushAbort(f'{left}번 칸에 블록이 아직 있음')
    touch, dev, touch_yaw = touch_cell(cells, res, gone, block, cfg)
    at = frame.to_base(*touch.center_uv)
    ref = level_plane(res['level']['coef'], at, T, level)
    bed, gap, why = look(depths, K, T, out, frame, block, ref, scfg)
    if bed is None:
        raise PushAbort(f'빈 자리를 못 읽음 ({why})')
    need = max(c.center_uv[0] + cell_size(c, block)[0] / 2 for c in out) - min(c.center_uv[0] - cell_size(c, block)[0] / 2 for c in out)
    pt, ot = tool_pose(touch.center_uv, touch_yaw, frame, cfg)
    view = {'bed': bed, 'gap': gap, 'gone': sorted(gone), 'gap_size_mm': [round(q, 1) for q in gap.size],
            'mean_off_mm': round(float(bed.mean()) - scfg['bed']['settle_mm'] + scfg['bed']['seat_mm'], 2),
            'short_mm': round(need - gap.size[0], 1), 'short': bool(need - gap.size[0] > cfg['short_mm']), 'before': rates(bed),
            'touch_cell': touch.cell_id, 'touch_dev_mm': dev, 'touch_xy': pt, 'touch_orient': ot, 'top_off_mm': round(float((ref - usual_face(T, level))[2]), 2)}
    if last is not None:
        same, _, why = look(depths, K, T, out, frame, block, ref, scfg, last['gap'])
        if same is None:
            raise PushAbort(f'민 뒤 바닥을 못 읽음 ({why})')
        a, b = last['gap'], gap
        view.update(same=same, moved_mm=max(abs(a.u0 - b.u0), abs(a.u1 - b.u1), abs(a.v0 - b.v0), abs(a.v1 - b.v1)))
    return view


def rates(bed):
    return dict(zip(('flat_mm', 'high_mm', 'low_mm'), (round(q, 2) for q in rate(bed))))


def plan_push(view, frame, cfg, scfg):
    """see_bed 의 바닥을 고르는 순서. 반환 계획 dict (expect 는 민 뒤의 계산 바닥). 나아지는 밀기가 없으면 None."""
    bed, gap = view['bed'], view['gap']
    got, v, seen = straight_strokes(bed, gap.size, scfg, cfg['straight'])
    if not got:
        return None
    strokes = []
    for k, (a, b, tip) in enumerate(got):
        (p0, o), (p1, _) = (tool_pose((gap.u0 + u, gap.v0 + v), 0.0, frame, cfg) for u in (a, b))
        strokes.append({'start_xy': p0, 'end_xy': p1, 'tip_mm': round(tip, 2), 'gravel_mm': round(under_blade(seen[k], (a, v), 0.0, scfg['blade']), 2)})
    return {**{k: q for k, q in view.items() if k not in ('bed', 'gap', 'same')}, 'strokes': strokes, 'orient': o, 'expected': rates(seen[-1]), 'expect': seen[-1]}


def view_line(v):
    b = v['before']
    return (f"빈 자리 {v['gap_size_mm'][0]:.0f} x {v['gap_size_mm'][1]:.0f}, 바닥 평균은 목표보다 {v['mean_off_mm']:+.1f} mm. "
            f"구역 높이 차이 {b['flat_mm']:.1f}, 솟은 곳 {b['high_mm']:.1f}, 파인 곳 {b['low_mm']:.1f} mm")


def plan_lines(p):
    b, e = p['before'], p['expected']
    return [f"날을 세워 X축으로 {len(p['strokes'])}번 밀기",
            *(f"  {k}번째: X {s['start_xy'][0]:.0f} → {s['end_xy'][0]:.0f}, 날끝 {s['tip_mm']:.0f} mm" for k, s in enumerate(p['strokes'], 1)),
            f"계산: 구역 높이 차이 {b['flat_mm']:.1f} → {e['flat_mm']:.1f}, 솟은 곳 {b['high_mm']:.1f} → {e['high_mm']:.1f}, 파인 곳 {b['low_mm']:.1f} → {e['low_mm']:.1f} mm"]


def compare_push(before, after, expect, scfg):
    """전후 바닥과 계산의 비교."""
    def rms(e):
        return round(float(np.sqrt((e ** 2).mean())), 2)
    return {'before': rates(before), 'expected': rates(expect), 'after': rates(after),
            'accepted': bool(badness(rate(after), scfg['accept']) <= 1.0), 'error_expected_mm': rms(after - expect), 'error_unchanged_mm': rms(after - before),
            'volume_change_ml': round(float((after - before).sum()) * CELL ** 2 / 1000, 1)}


# ---- 동작
SHOULDER_Z = 134.5 - 121.0 - 228.0                          # 어깨 높이 - (손목~플랜지) - (플랜지~TCP). M0609, 공구가 수직 아래일 때


def travel_z(x, y, move):
    """그 자리에서 팔이 닿는 만큼만 올린 이동 높이 (TCP Z)."""
    left = move['reach_mm'] ** 2 - x * x - y * y
    top = SHOULDER_Z + math.sqrt(left) if left > 0 else -math.inf
    if top < move['travel_z'] - 60.0:                       # 날끝이 블록 윗면에서 45 mm 위도 안 되면
        raise PushAbort(f'X {x:.0f}, Y {y:.0f} 는 로봇에서 너무 멂')
    return min(move['travel_z'], top)


def _up(robot, cfg):
    m, cur = cfg['move'], robot.current_pos()
    z = travel_z(*cur[:2], m)
    if cur[2] < z - 1.0:
        robot.movel([*cur[:2], z, *cur[3:6]], m['mid_vel'], m['mid_vel'])


def pick(robot, hand, watch, cfg, log):
    """받침에서 스크래퍼를 집는다. scraper 에 name 과 near_mm 을 주면 다짐판에도 쓴다."""
    m, s = cfg['move'], cfg['scraper']
    d, near, name = s['dock'], s.get('near_mm', 30.0), s.get('name', '스크래퍼')

    def dock(up):
        return [*d[:2], d[2] + up, *d[3:]]
    _up(robot, cfg)
    robot.movel([*d[:2], m['travel_z'], *d[3:]], m['vel'], m['acc'])
    hand.open(s['open_mm'])
    robot.movel(dock(near), m['mid_vel'], m['mid_vel'])
    try:
        watch.move(dock(0), m['slow_vel'], watch.rest(), cfg['force']['push_n'], f'{name} 받침으로')
    except PushAbort as e:
        _up(robot, cfg)
        raise PushAbort(f'{e}: 받침 자리 확인') from None
    w = hand.close()
    log.info(f'{name} 손잡이를 문 폭 {w:.1f} mm')
    if not s['held_mm'][0] <= w <= s['held_mm'][1]:
        hand.open(s['open_mm'])
        _up(robot, cfg)
        raise PushAbort(f"{name}: 잡지 못함 (폭 {w:.1f} mm, 정상 {s['held_mm']}): 받침에 꽂혀 있는지, 받침이 옮겨졌는지 확인")
    robot.movel(dock(near), m['slow_vel'], m['slow_vel'])
    robot.movel([*d[:2], m['travel_z'], *d[3:]], m['mid_vel'], m['mid_vel'])
    return w


def put(robot, hand, watch, cfg, log):
    """집은 것을 받침에 꽂는다. 실패하면 쥔 채 멈춘다."""
    m, s = cfg['move'], cfg['scraper']
    d, near, name = s['dock'], s.get('near_mm', 30.0), s.get('name', '스크래퍼')
    up = s['release_up_mm']
    if s.get('put'):                                        # 놓는 자세가 따로 있으면 (다짐판) 그 높이에서 그대로 벌림
        d, up = s['put'], 0.0
    _up(robot, cfg)
    robot.movel([*d[:2], m['travel_z'], *d[3:]], m['vel'], m['acc'])
    robot.movel([*d[:2], d[2] + near, *d[3:]], m['mid_vel'], m['mid_vel'])
    watch.move([*d[:2], d[2] + up, *d[3:]], m['slow_vel'], watch.rest(), cfg['force']['push_n'], f'{name} 꽂기')
    hand.open(s['open_mm'])
    robot.movel([*d[:2], d[2] + near, *d[3:]], m['slow_vel'], m['slow_vel'])
    robot.movel([*d[:2], m['travel_z'], *d[3:]], m['mid_vel'], m['mid_vel'])
    log.info(f'{name}: 받침에 꽂음')


def touch_top(robot, plan, cfg, log):
    """날끝을 블록 윗면에 댄다. 반환: 날끝 높이가 0 (이웃 블록 윗면)일 때의 TCP Z."""
    t, m = cfg['touch'], cfg['move']
    expect = t['finger_z'] + cfg['blade']['tip_below_finger_mm'] + plan['touch_dev_mm']
    (x, y), o = plan['touch_xy'], plan['touch_orient']
    robot.movel([x, y, travel_z(x, y, m), *o], m['vel'], m['acc'])
    r = robot.probe_z(x, y, expect + t['above_mm'], expect - t['below_mm'], o, t['probe'])
    top = r.z_contact if r.z_contact is not None else r.z
    robot.movel([x, y, travel_z(x, y, m), *o], m['mid_vel'], m['mid_vel'])
    if not r.ok or top is None or abs(top - expect) > t['tol_mm']:
        raise PushAbort(f"날끝이 블록 윗면에 닿은 높이가 이상함: {r.reason}, Z {top} (예상 {expect:.1f} ± {t['tol_mm']})", holding=True)
    log.info(f"{plan['touch_cell']}번 블록에 날끝이 닿은 TCP Z {top:.2f} (예상 {expect:.1f})")
    return top - plan['touch_dev_mm']


def zero_from_camera(plan, cfg):
    """전에 날을 대서 잰 값에, 그때와 지금 카메라로 본 블록 윗면의 차이를 더한 것."""
    z = cfg['zero']
    d = plan['top_off_mm'] - z['camera_off_mm']
    if abs(d) > z['tol_mm']:
        raise PushAbort(f'블록 윗면이 날 높이를 잴 때보다 {d:+.1f} mm 달라짐 → -p touch:=true 로 다시 잴 것')
    return z['tcp_z'] + d


def stroke_all(robot, watch, plan, zero, cfg, log, out):
    """차례로 민다. 막히면 멈춘 자리에서 곧게 올라온 뒤 PushAbort."""
    m, f, o = cfg['move'], cfg['force'], plan['orient']
    out['force_n'] = []
    x0, y0 = plan['strokes'][0]['start_xy']
    robot.movel([x0, y0, travel_z(x0, y0, m), *o], m['vel'], m['acc'])
    robot.movel([x0, y0, zero + m['above_mm'], *o], m['mid_vel'], m['mid_vel'])
    rest = watch.rest()
    for k, s in enumerate(plan['strokes'], 1):
        (x0, y0), (x1, y1), tip = s['start_xy'], s['end_xy'], s['tip_mm']
        enter = min(m['above_mm'], max(tip, s['gravel_mm'] + m['enter_gap_mm']))
        robot.movel([x0, y0, zero + m['above_mm'], *o], m['mid_vel'], m['mid_vel'])      # 블록보다 높은 곳에서 다음 시작 자리로
        peaks = {}
        out['force_n'].append(peaks)
        try:
            for name, (x, y, h), vel, limit in (('자갈 위까지 내리기', (x0, y0, enter), m['enter_vel'], f['enter_n']),
                                                ('자갈 속으로 내리기', (x0, y0, tip), m['dig_vel'], f['push_n']),
                                                ('밀기', (x1, y1, tip), m['push_vel'], f['push_n'])):
                try:
                    watch.move([x, y, zero + h, *o], vel, rest, limit, f'{k}번째 {name}')
                finally:
                    peaks[name] = round(watch.peak, 1)
        except PushAbort:
            cur = robot.current_pos()
            robot.movel([*cur[:2], zero + m['above_mm'], *o], m['slow_vel'], m['slow_vel'])
            _up(robot, cfg)
            raise
        robot.movel([x1, y1, zero + m['above_mm'], *o], m['slow_vel'], m['slow_vel'])
        out['pushed'] = k
        log.info(f"{k}번째 밀기 끝 (힘 최대 {max(peaks.values()):.1f} N)")
    _up(robot, cfg)


def run_push(robot, hand, watch, plan, cfg, log, dry_run=False, touch=False, sleep=time.sleep, out=None):
    """스크래퍼 집기 → 밀기(dry_run 이면 떠서 지나가기) → 꽂기. 밀다가 막혀도 스크래퍼는 꽂고 PushAbort. touch: 블록 윗면에 날을 대서 높이를 다시 잰다."""
    out = {} if out is None else out
    m = cfg['move']
    out.update(dry_run=dry_run, pushed=0)
    for x, y in [q for s in plan['strokes'] for q in (s['start_xy'], s['end_xy'])]:
        travel_z(x, y, m)                                   # 못 가는 자리가 있으면 스크래퍼를 집기 전에 멈춘다
    if not touch:
        zero_from_camera(plan, cfg)                         # 못 쓰는 값이면 스크래퍼를 집기 전에 멈춘다
    out['grip_width'] = round(pick(robot, hand, watch, cfg, log), 1)
    why = None
    try:
        zero = touch_top(robot, plan, cfg, log) if touch else zero_from_camera(plan, cfg)
        out['zero_z'] = round(zero, 2)
        if dry_run:
            o, h = plan['orient'], zero + m['hover_mm']
            ends = sorted((q for s in plan['strokes'] for q in (s['start_xy'], s['end_xy'])), reverse=True)
            for name, (x, y) in (('시작', ends[0]), ('끝', ends[-1])):
                if name == '시작':
                    robot.movel([x, y, travel_z(x, y, m), *o], m['vel'], m['acc'])
                    robot.movel([x, y, h, *o], m['mid_vel'], m['mid_vel'])
                else:
                    robot.movel([x, y, h, *o], m['slow_vel'], m['slow_vel'])
                log.info(f"{name} 자리, 날끝이 블록 윗면 {m['hover_mm']:.0f} mm 위. 날이 빈 자리 안에 들어가는지, 양쪽 경계석까지 간격이 비슷한지 볼 것")
                sleep(m['hover_s'])
        else:
            stroke_all(robot, watch, plan, zero, cfg, log, out)
    except PushAbort as e:                                 # 위로 올라와 있으므로 꽂고 끝낸다
        why = str(e)
        log.warn(f'{why} → 스크래퍼를 꽂고 끝냄')
    try:
        put(robot, hand, watch, cfg, log)
    except PushAbort as e:
        raise PushAbort(f'{why + " / " if why else ""}{e}', holding=True) from None
    if why:
        raise PushAbort(why)
    return out
