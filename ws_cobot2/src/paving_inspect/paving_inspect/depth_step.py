"""06-1 깊이 영상으로 이웃 블록 단차 측정 (계산). 로봇·ROS 없음. 길이 mm.

칸마다 윗면에 평면을 맞추고, 이웃한 두 평면을 **같은 줄눈 위치**에서 비교한다.
높이 기준면도 같은 영상의 블록 윗면들에서 찾으므로 (find_level) 카메라 보정의 높이·기울기 오차를 고치지 않아도 된다.
카메라 보정은 칸이 화면 어디쯤인지(XY) 정할 때만 쓴다. 그래서 이 방법으로는 절대 높이나 전체가 함께 기운 것은 알 수 없다.
"""
import copy
import math
from itertools import combinations

import cv2
import numpy as np

from .pattern_cells import cell_size

OK, OVER, MISSING, UNCERTAIN = 'OK', 'OVER', 'MISSING', 'UNCERTAIN'
HEIGHT, TILT = 'height', 'tilt'                            # OVER 의 원인: 통째로 솟거나 꺼짐 / 기울어짐


# ---- 좌표
def posx_to_matrix(p):
    """두산 posx (x, y, z, ZYZ 오일러각 deg) → 4x4."""
    a, b, c = (math.radians(v) for v in p[3:6])

    def rz(t):
        return np.array([[math.cos(t), -math.sin(t), 0], [math.sin(t), math.cos(t), 0], [0, 0, 1.0]])
    ry = np.array([[math.cos(b), 0, math.sin(b)], [0, 1.0, 0], [-math.sin(b), 0, math.cos(b)]])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = rz(a) @ ry @ rz(c), p[:3]
    return T


def camera_pose(flange_posx, tcp_len, hand_eye):
    """BASE → 카메라. hand_eye 는 플랜지에서 tcp_len 만큼 내려간 TCP 기준."""
    tcp = np.eye(4)
    tcp[2, 3] = tcp_len
    return posx_to_matrix(flange_posx) @ tcp @ hand_eye


def view_pose(target, dist, orient, hand_eye):
    """카메라 광축이 target (BASE xyz) 을 dist 거리에서 보게 하는 TCP posx. 공구 자세는 orient 그대로."""
    R = posx_to_matrix([0, 0, 0, *orient])[:3, :3]
    axis = (R @ hand_eye[:3, :3])[:, 2]
    p = np.asarray(target, float) - axis / np.linalg.norm(axis) * dist - R @ hand_eye[:3, 3]
    return [float(v) for v in p] + [float(v) for v in orient]


def moved(p0, p1):
    """두 posx 사이 (이동 mm, 회전 deg)."""
    a, b = posx_to_matrix(p0), posx_to_matrix(p1)
    c = (np.trace(a[:3, :3].T @ b[:3, :3]) - 1) / 2
    return float(np.linalg.norm(a[:3, 3] - b[:3, 3])), math.degrees(math.acos(min(1.0, max(-1.0, c))))


# ---- 칸 하나의 평면
def fit_plane(x, y, z, tol, iters=6):
    """z = a x + b y + c. 튀는 점을 빼며 반복. 반환 (계수, 평면에 맞는 점 비율). 못 맞추면 (None, 0)."""
    A = np.stack([x, y, np.ones(len(x))], 1)
    use = np.abs(z - np.median(z)) <= 3 * tol
    coef = None
    for _ in range(iters):
        if use.sum() < 10 or np.linalg.matrix_rank(A[use]) < 3:
            return None, 0.0
        coef = np.linalg.lstsq(A[use], z[use], rcond=None)[0]
        new = np.abs(A @ coef - z) <= tol
        if (new == use).all():
            break
        use = new
    return coef, float(use.mean())


def roi_points(depth, K, T, uv, half, z, frame):
    """작업 영역의 사각형 (가운데 uv, 반폭 half) 을 높이 z 로 보고 그 안의 점을 BASE 로. 화면 밖이면 None.
    반환 (3xN 점, 깊이가 있는 비율)."""
    h, w = depth.shape
    q = np.array([[*frame.to_base(uv[0] + a * half[0], uv[1] + b * half[1]), z] for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))])
    c = (q - T[:3, 3]) @ T[:3, :3]
    if c[:, 2].min() <= 0:
        return None
    px = np.stack([K[0, 0] * c[:, 0] / c[:, 2] + K[0, 2], K[1, 1] * c[:, 1] / c[:, 2] + K[1, 2]], 1)
    if px.min() < 0 or px[:, 0].max() > w - 1 or px[:, 1].max() > h - 1:
        return None
    mask = np.zeros((h, w), np.uint8)
    cv2.fillConvexPoly(mask, np.round(px).astype(np.int32), 1)
    v, u = np.nonzero(mask)
    d = depth[v, u].astype(float)
    ok = np.isfinite(d) & (d > 0)
    u, v, d = u[ok], v[ok], d[ok]
    return T[:3, :3] @ np.stack([(u - K[0, 2]) * d / K[0, 0], (v - K[1, 2]) * d / K[1, 1], d]) + T[:3, 3:4], float(ok.mean())


def _half(cell, block, edge):
    lu, lv = cell_size(cell, block)
    return lu / 2 - edge, lv / 2 - edge


def rough_height(depth, K, T, uv, half, z, frame):
    """그 자리의 높이 중앙값. 카메라 높이가 틀려도 맞는 자리를 보도록 찾은 높이로 한 번 더 잡는다. 못 재면 None."""
    for _ in range(2):
        got = roi_points(depth, K, T, uv, half, z, frame)
        if got is None or got[0].shape[1] < 50 or got[1] < 0.5:
            return None
        z = float(np.median(got[0][2]))
    return z


def _line_level(A, z, level, need, usual):
    """보이는 블록의 가운데가 한 줄이라 세 점으로 면을 못 정할 때: 폭 방향 기울기는 앞에서 넓게 찍은 사진의 것(line_slope)을 쓰고 나머지만 맞춘다.
    12-30 20:48 실제: HHHVVVVVVHHH 의 첫 줄을 빼고 그 위에서 찍으니 세로 블록 6장만 보여 두 번 모두 no_level. 못 정하면 None."""
    b = float(level['line_slope'])
    r, best = z - b * A[:, 1], None
    for i, j in combinations(range(len(z)), 2):
        if abs(A[i, 0] - A[j, 0]) < 20:
            continue
        a = (r[i] - r[j]) / (A[i, 0] - A[j, 0])
        k = np.array([a, b, r[i] - a * A[i, 0]])
        if not usual(k):
            continue
        use = np.abs(A @ k - z) <= level['inlier_mm']
        key = (int(use.sum()), float(z[use].mean()))
        if best is None or key > best[0]:
            best = (key, use)
    if best is None or best[0][0] < need:
        return None
    X, y, w = A[best[1]][:, [0, 2]], r[best[1]], np.ones(best[0][0])
    for _ in range(30):
        a, c = np.linalg.lstsq(X * w[:, None], y * w, rcond=None)[0]
        w = 1.0 / np.maximum(np.abs(X @ [a, c] - y), level['refit_mm'])
    k = np.array([a, b, c])
    return k if usual(k) else None


def find_level(depth, K, T, cells, frame, block, surface, level):
    """배치 전체 칸의 높이에서 블록 윗면 기준면 z = a x + b y + c 를 찾는다.
    반환 (계수 또는 None, 이유, 카메라 바로 밑에서 평소 블록 면과의 높이 차).
    빈 바닥이나 바닥과 블록을 비스듬히 잇는 면은, 같은 자세에서 평소 보이던 블록 면 (seen_z, seen_slope) 과 달라서 걸러진다."""
    (a0, b0), (ta, tb) = level['seen_slope'], level['slope_tol']

    def off(k):
        return float(k[0] * T[0, 3] + k[1] * T[1, 3] + k[2]) - level['seen_z']

    def usual(k):
        return abs(k[0] - a0) <= ta and abs(k[1] - b0) <= tb and abs(off(k)) <= level['seen_z_tol']
    pts = []
    for c in cells:
        z = rough_height(depth, K, T, c.center_uv, _half(c, block, surface['edge_mm']), surface['expected_top_z'], frame)
        if z is not None:
            pts.append([*frame.to_base(*c.center_uv), z])
    need = max(3, math.ceil(level['min_ratio'] * len(cells)))
    if len(pts) < need:
        return None, 'few_cells', None
    pts = np.array(pts)
    A = np.c_[pts[:, :2], np.ones(len(pts))]
    best = None
    for tri in combinations(range(len(pts)), 3):          # 12칸이면 220가지
        M = A[list(tri)]
        if abs(np.linalg.det(M)) < 100:                    # 거의 한 줄
            continue
        k = np.linalg.solve(M, pts[list(tri), 2])
        if not usual(k):
            continue
        use = np.abs(A @ k - pts[:, 2]) <= level['inlier_mm']
        key = (int(use.sum()), float(pts[use, 2].mean()))  # 수가 같으면 높은 면
        if best is None or key > best[0]:
            best = (key, use)
    if best is None or best[0][0] < need:
        k = None if level.get('line_slope') is None else _line_level(A, pts[:, 2], level, need, usual)
        return (None, 'no_level', None) if k is None else (k, None, off(k))
    # 몇 mm 솟은 칸이 섞여도 면이 끌려가지 않게, 많이 벗어난 칸일수록 무게를 줄여 다시 맞춘다
    Ai, zi, w = A[best[1]], pts[best[1], 2], np.ones(best[0][0])
    for _ in range(30):
        k = np.linalg.lstsq(Ai * w[:, None], zi * w, rcond=None)[0]
        w = 1.0 / np.maximum(np.abs(Ai @ k - zi), level['refit_mm'])
    return (k, None, off(k)) if usual(k) else (None, 'no_level', None)


def cell_plane(depth, K, T, cell, frame, block, cfg, level):
    """한 프레임에서 칸 윗면. 반환 (상태, 계수 또는 None, 기준면에서 벗어난 높이 또는 None, 이유). 계수의 x, y 는 BASE.
    많이 높아도 윗면이 평평하면 솟은 블록 (OK, 'high') 으로 재고, 평평하지 않거나 너무 높으면 가린 것 (blocked) 으로 본다."""
    x0, y0 = frame.to_base(*cell.center_uv)
    z_ref = _height(level, (x0, y0))
    half = _half(cell, block, cfg['edge_mm'])
    got = roi_points(depth, K, T, cell.center_uv, half, z_ref, frame)
    if got is None:
        return UNCERTAIN, None, None, 'out_of_view'
    p, valid = got
    if p.shape[1] < cfg['min_pixels'] or valid < cfg['min_valid']:
        return UNCERTAIN, None, None, 'no_depth'
    mid = float(np.median(p[2] - _height(level, p)))
    if mid < -cfg['missing_below']:
        return MISSING, None, mid, 'low'
    high = mid > cfg['blocked_above']
    if mid > cfg['high_max']:
        return UNCERTAIN, None, mid, 'blocked'
    if high:                                               # 높은 만큼 화면에서 밀려 보이므로 그 높이로 다시 잡는다
        got = roi_points(depth, K, T, cell.center_uv, half, z_ref + mid, frame)
        if got is None or got[0].shape[1] < cfg['min_pixels'] or got[1] < cfg['min_valid']:
            return UNCERTAIN, None, mid, 'blocked'
        p = got[0]
    coef, ratio = fit_plane(p[0] - x0, p[1] - y0, p[2], cfg['inlier_mm'])
    if coef is None or ratio < cfg['min_inlier'] or (high and math.hypot(coef[0], coef[1]) > cfg['high_max_slope']):
        return UNCERTAIN, None, mid, 'blocked' if high else 'not_flat'
    a, b, z0 = (float(q) for q in coef)
    return OK, (a, b, z0 - a * x0 - b * y0), z0 - z_ref, 'high' if high else None


# ---- 줄눈
def joints(cells, frame, block, edge, max_gap=5.0):
    """맞닿은 두 칸과 그 줄눈 위의 비교 위치 3곳 (맞닿은 구간의 가운데, 양 끝에서 edge 안쪽). BASE xy.
    칸이 가로든 세로든 변이 max_gap 안에서 마주 보고, 마주 본 길이가 edge 두 번보다 길면 이웃이다."""
    box = {}
    for c in cells:
        lu, lv = cell_size(c, block)
        box[c.cell_id] = ((c.center_uv[0] - lu / 2, c.center_uv[0] + lu / 2), (c.center_uv[1] - lv / 2, c.center_uv[1] + lv / 2))
    out = []
    for a in sorted(box):
        for axis in (0, 1):                                # 0: u 방향으로 이웃, 1: v 방향으로 이웃
            for b in sorted(box):
                gap = box[b][axis][0] - box[a][axis][1]
                lo = max(box[a][1 - axis][0], box[b][1 - axis][0])
                hi = min(box[a][1 - axis][1], box[b][1 - axis][1])
                if a == b or abs(gap) > max_gap or hi - lo <= 2 * edge:
                    continue
                m, mid, s = box[a][axis][1] + gap / 2, (lo + hi) / 2, (hi - lo) / 2 - edge
                uv = [(m, mid + k * s) if axis == 0 else (mid + k * s, m) for k in (0, -1, 1)]
                out.append((a, b, [frame.to_base(*q) for q in uv]))
    return out


def _height(plane, xy):
    return plane[0] * xy[0] + plane[1] * xy[1] + plane[2]


def measure_steps(depths, K, T, cells, frame, block, surface, joint, level, all_cells=None):
    """depths: 같은 자세에서 찍은 깊이 영상(mm) 목록. all_cells: 기준면을 찾을 배치 전체 (없으면 cells).
    반환 {'level': {...}, 'cells': [...], 'joints': [...]}. cells 의 dev_mm = 기준면에서 벗어난 높이.
    joints 의 step_mm = cell_a 높이 - cell_b 높이 (줄눈 가운데), worst_mm = 비교 위치 3곳 중 가장 큰 차이(부호 포함).
    err_mm = worst 의 판정 여유. 여유를 더해도 허용값 안이면 OK, 빼도 넘으면 OVER, 그 사이만 UNCERTAIN (near_limit).
    worst_dev_mm = worst 자리에서 a, b 가 기준면에서 벗어난 높이 (문제 칸을 고를 때 씀).
    height_mm = 두 칸 윗면 평균 높이 차 (a - b). OVER 의 cause 는 이것이 허용값을 넘으면 height, 아니면 tilt. 판정에는 쓰지 않는다."""
    if not depths:
        raise ValueError('깊이 영상이 없습니다')
    need = joint['min_frames'] * len(depths)
    ref, why_ref, diff = find_level(np.median(np.stack(depths), 0), K, T, all_cells or cells, frame, block, surface, level)
    out_level = {'status': UNCERTAIN if ref is None else OK, 'reason': why_ref, 'seen_diff_mm': None if diff is None else round(diff, 1),
                 'coef': None if ref is None else [float(q) for q in ref],
                 'slope_deg': None if ref is None else round(math.degrees(math.atan(math.hypot(ref[0], ref[1]))), 2)}
    if ref is None:                                        # 블록 면을 믿을 수 없으면 어느 칸도 판정하지 않는다
        seen = {c.cell_id: [(UNCERTAIN, None, None, why_ref)] * len(depths) for c in cells}
    else:
        seen = {c.cell_id: [cell_plane(d, K, T, c, frame, block, surface, ref) for d in depths] for c in cells}
    state, out_cells = {}, []
    for cid, rs in sorted(seen.items()):
        kinds = [r[0] for r in rs]
        top = max((OK, MISSING, UNCERTAIN), key=kinds.count)
        st, why = (top, None) if kinds.count(top) >= need else (UNCERTAIN, 'frames_disagree')
        if st in (OK, UNCERTAIN) and why is None:
            ws = [r[3] for r in rs if r[0] == st]
            why = max(set(ws), key=lambda q: (ws.count(q), str(q)))
        zs = [r[2] for r in rs if r[0] == st and r[2] is not None]
        state[cid] = st
        out_cells.append({'cell_id': cid, 'status': st, 'reason': why,
                          'dev_mm': round(float(np.median(zs)), 2) if zs else None})

    out_joints = []
    for a, b, xys in joints(cells, frame, block, surface['edge_mm']):
        res = {'cell_a': a, 'cell_b': b, 'status': UNCERTAIN, 'step_mm': None, 'worst_mm': None,
               'spread_mm': None, 'err_mm': None, 'height_mm': None, 'worst_dev_mm': None, 'cause': None, 'frames': 0, 'reason': None}
        out_joints.append(res)
        if MISSING in (state[a], state[b]):
            res.update(status=MISSING, reason='missing_cell')
            continue
        if UNCERTAIN in (state[a], state[b]):
            res['reason'] = 'uncertain_cell'
            continue
        d = np.array([[_height(p[1], xy) - _height(q[1], xy) for xy in xys]
                      for p, q in zip(seen[a], seen[b]) if p[0] == OK and q[0] == OK])
        res['frames'] = len(d)
        if len(d) < need or len(d) == 0:
            res['reason'] = 'few_frames'
            continue
        med, std = np.median(d, 0), d.std(0)
        # 중앙값의 노이즈 = 1.253 std / sqrt(장수). 그 noise_k 배에 되풀이 오차를 더해 판정 여유로 쓴다
        err = joint['noise_k'] * 1.253 * std / math.sqrt(len(d)) + joint['repeat_mm']
        w = int(np.argmax(np.abs(med)))
        dev = {c['cell_id']: c['dev_mm'] for c in out_cells}
        res['height_mm'] = round(dev[a] - dev[b], 2)
        res['worst_dev_mm'] = [round(float(np.median([_height(p[1], xys[w]) for p in seen[c] if p[0] == OK]) - _height(ref, xys[w])), 2)
                               for c in (a, b)]
        res.update(step_mm=round(float(med[0]), 2), worst_mm=round(float(med[w]), 2),
                   spread_mm=round(float(std.max()), 2), err_mm=round(float(err[w]), 2))
        if std.max() > joint['max_spread_mm']:
            res['reason'] = 'spread'                       # 장면이 바뀌었거나 깊이가 불안정함
        elif (np.abs(med) - err > joint['limit_mm']).any():
            res['status'] = OVER
            res['cause'] = HEIGHT if abs(res['height_mm']) > joint['limit_mm'] else TILT
        elif (np.abs(med) + err <= joint['limit_mm']).all():
            res['status'] = OK
        else:
            res['reason'] = 'near_limit'                   # 오차를 감안하면 합격도 불합격도 될 수 있음
    return {'level': out_level, 'cells': out_cells, 'joints': out_joints}


def find_shift(depths, K, T, cells, frame, block, ref, align):
    """블록 묶음 전체의 바깥 경계로 실제 자리를 찾는다. 반환 (du, dv) mm.
    기준면 높이인 곳과 솟은 블록을 +1, 낮은 곳을 -1, 훨씬 높은 것이나 깊이 없음을 0 으로 놓고, 묶음 안쪽은 +, 바로 바깥 띠는 - 가 가장 뚜렷한 자리."""
    half = np.array([cell_size(c, block) for c in cells]) / 2
    mid = np.array([c.center_uv for c in cells])
    lo, hi = (mid - half).min(0), (mid + half).max(0)
    s, ring = int(align['search_mm']), int(align['ring_mm'])
    pad = s + ring + 1
    d = np.stack(depths).astype(np.float32)
    d[d == 0] = np.nan
    v, u = np.nonzero(np.isfinite(d).any(0))
    if len(v) == 0:
        return 0.0, 0.0
    z = np.nanmedian(d[:, v, u], 0).astype(float)
    p = T[:3, :3] @ np.stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z]) + T[:3, 3:4]
    dev, a = p[2] - _height(ref, p), math.radians(frame.yaw_deg)
    dx, dy = p[0] - frame.origin_xy[0], p[1] - frame.origin_xy[1]
    n, m = (int(q) for q in np.ceil(hi - lo) + 2 * pad)                              # 1 mm 격자
    gu = np.floor(dx * math.cos(a) + dy * math.sin(a) - lo[0] + pad).astype(int)
    gv = np.floor(-dx * math.sin(a) + dy * math.cos(a) - lo[1] + pad).astype(int)
    k = (gu >= 0) & (gu < n) & (gv >= 0) & (gv < m)
    total, count = np.zeros((n, m)), np.zeros((n, m))
    np.add.at(total, (gu[k], gv[k]), dev[k])
    np.add.at(count, (gu[k], gv[k]), 1)
    h = total / np.maximum(count, 1)
    # 12-30 14:36 실제: 약 3 mm 솟은 1번을 벽(0)으로 봐서 묶음이 X +10 으로 밀렸고, 빈 자리 74 를 65 로 쟀음 → raised_mm 까지는 솟은 블록으로 셈
    w = np.where(count == 0, 0.0, np.where((h >= -align['same_mm']) & (h <= align['raised_mm']), 1.0, np.where(h < 0, -1.0, 0.0)))
    # 블록이 놓인 칸만으로 본(+)을 만들고 그 둘레 띠를 (-) 로. 빠진 칸 때문에 자리가 끌려가지 않는다
    form = np.zeros((n, m), np.uint8)
    for q, e in zip(mid, half):
        (a0, b0), (a1, b1) = (np.round(q - e - lo + pad).astype(int), np.round(q + e - lo + pad).astype(int))
        part = h[a0:a1, b0:b1][count[a0:a1, b0:b1] > 0]
        if len(part) and np.median(part) > -align['present_mm']:
            form[a0:a1, b0:b1] = 1
    if not form.any():
        return 0.0, 0.0
    form = cv2.morphologyEx(form, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))        # 줄눈 틈 메우기
    around = cv2.dilate(form, np.ones((2 * ring + 1, 2 * ring + 1), np.uint8)) - form
    plate = form / form.sum() - around / around.sum()
    core = plate[s:n - s, s:m - s]                                                    # 옮겨도 격자 밖으로 안 나가는 부분
    best = None
    for i in range(-s, s + 1):
        for j in range(-s, s + 1):
            score = float((w[s + i:n - s + i, s + j:m - s + j] * core).sum()) - 0.002 * math.hypot(i, j)     # 비슷하면 덜 옮김
            if best is None or score > best[0]:
                best = (score, i, j)
    return float(best[1]), float(best[2])


def measure_aligned(depths, K, T, cells, frame, block, surface, joint, level, align, all_cells=None):
    """배치 자리를 영상에 맞춘 뒤 단차를 잰다. 반환 (measure_steps 결과 + 'shift_mm', 옮긴 칸 목록)."""
    whole = all_cells or cells
    med = np.median(np.stack(depths), 0)
    shift = (0.0, 0.0)
    ref = find_level(med, K, T, whole, frame, block, surface, level)[0]
    if ref is not None:
        shift = find_shift(depths, K, T, whole, frame, block, ref, align)

    def move(cs):
        out = [copy.copy(c) for c in cs]
        for c in out:
            c.center_uv = (c.center_uv[0] + shift[0], c.center_uv[1] + shift[1])
        return out
    cells = move(cells)
    res = measure_steps(depths, K, T, cells, frame, block, surface, joint, level, move(whole))
    res['shift_mm'] = list(shift)
    if max(abs(q) for q in shift) >= int(align['search_mm']):          # 끝까지 밀렸으면 자리를 믿을 수 없다
        res['level'].update(status=UNCERTAIN, reason='position')
        for j in res['joints']:
            j.update(status=UNCERTAIN, reason='position', cause=None)
    return res, cells


CAUSE_KO = {HEIGHT: '높이', TILT: '기울기'}


def result_lines(res):
    """터미널에 보일 표."""
    lv = res['level']
    out = [] if 'shift_mm' not in res else ['블록 자리를 영상에 맞춰 X {:+.0f}, Y {:+.0f} mm 옮김'.format(*res['shift_mm'])]
    out += [f"기준면 {lv['status']}" + (f" ({lv['reason']})" if lv['reason'] else f", 카메라가 본 기울기 {lv['slope_deg']}°")
           + (f", 평소 블록 면과 높이 차 {lv['seen_diff_mm']:+.1f} mm" if lv['seen_diff_mm'] is not None else ''),
           '칸 (기준면에서 벗어난 높이 mm): ' + ', '.join(f"{c['cell_id']}={c['status']}" + (f"({c['reason']})" if c['reason'] else '')
                              + (f" {c['dev_mm']:+.1f}" if c['dev_mm'] is not None else '') for c in res['cells'])]
    for j in res['joints']:
        if j['step_mm'] is None:
            out.append(f"  {j['cell_a']:>2} - {j['cell_b']:<2} {j['status']:<9} {j['reason']}")
        else:
            hi = j['cell_a'] if j['worst_mm'] > 0 else j['cell_b']
            out.append(f"  {j['cell_a']:>2} - {j['cell_b']:<2} {j['status']:<9} 단차 {j['step_mm']:+.2f}, 최대 {j['worst_mm']:+.2f} mm "
                       f"({hi}번이 높음), 오차 여유 ±{j['err_mm']:.2f}" + (f" → {j['reason']}" if j['reason'] else '')
                       + (f" → {CAUSE_KO[j['cause']]} (높이 차 {j['height_mm']:+.2f})" if j['cause'] else ''))
    return out
