"""다짐판 끝과 경계석·벽·옆 블록 사이의 틈을 손목 카메라의 깊이 영상으로 잰다 (12-30 사용자). ROS 없음. 길이 mm.

다짐판을 쥐면 카메라는 판 가운데에서 옆으로 약 78 mm, X 로 약 -32 mm 떨어진 곳에서 내려다본다 (T_gripper2camera).
그래서 판의 네 변 중 어디가 보이는지는 판 높이에 따라 다르다 (판 바닥이 블록 윗면보다 h 위일 때, 계산):
  y_near  카메라 쪽 경계석과 판 사이     어느 높이에서나 보임 (카메라가 경계석 바로 위)
  y_far   반대쪽 경계석                  판 바로 옆은 판에 가림. 판의 카메라 쪽 X 끝 바깥에서 h 80 쯤부터 화면에 들어옴
  x_cam   카메라 쪽 X 끝 (벽·옆 블록)   높이 떠 있으면 판에 가림. h 8 에서 보임
  x_far   반대쪽 X 끝                    카메라 쪽 경계석에 붙은 좁은 띠로 높이 떠 있을 때 보임
어느 면이 보이는지는 정해 두지 않고, 찍을 때마다 네 군데를 모두 재 보고 status 로 알려 준다.

재는 법: 띠 안의 점을 BASE 로 돌려 한 축으로 0.5 mm 칸의 높이 중간값을 만들고, 바깥(경계석 윗면)에서 안쪽으로 걸어 들어간다.
  바깥 높이에서 아래로 벗어나면 경계석 끝, 그 뒤 위로 올라가면 판 끝이다. 깊이가 번지는 쪽은 모두 틈을 작게 보는 쪽으로 잡는다.
  높이는 바깥 면과 비교만 한다 (카메라 보정의 높이 오차 약 11 mm 가 들어가지 않음). 틈은 같은 사진 안의 두 선의 차라서
  카메라-로봇 차이(offset_xy)도 들어가지 않는다. 판이 깊이에 안 찍히면(가까워서) 판 끝은 TCP 와 판 치수로 계산한다.
좌표: 이 파일의 X, Y 는 카메라가 본 BASE (로봇 자리 = 카메라 자리 + offset_xy).
"""
import math

import numpy as np

OK, TOUCH, HIDDEN, NONE = 'ok', 'touch', 'hidden', 'none'
EDGES = ('y_near', 'y_far', 'x_cam', 'x_far')


def _sign(v):
    return 1.0 if v >= 0 else -1.0


def median_depth(depths):
    d = np.stack([np.asarray(q, np.float32) for q in depths])
    d[d <= 0] = np.nan
    seen = np.isfinite(d).any(0)
    out = np.zeros(d.shape[1:], np.float32)
    out[seen] = np.nanmedian(d[:, seen], 0)
    return out


def box_points(depth, K, T, box, z_range):
    """BASE 의 상자 (x0, x1, y0, y1) 안에 드는 점 (3, N). 상자를 z_range 의 두 높이로 화면에 비춰 그 안의 화소만 본다.
    화면 밖은 잘라 내고, 상자가 화면에 전혀 없으면 None."""
    x0, x1, y0, y1 = box
    corners = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in z_range], float)
    c = (corners - T[:3, 3]) @ T[:3, :3]
    if c[:, 2].min() <= 1.0:
        return None
    u = K[0, 0] * c[:, 0] / c[:, 2] + K[0, 2]
    v = K[1, 1] * c[:, 1] / c[:, 2] + K[1, 2]
    h, w = depth.shape
    a, b = max(int(math.floor(u.min())), 0), min(int(math.ceil(u.max())) + 1, w)
    e, f = max(int(math.floor(v.min())), 0), min(int(math.ceil(v.max())) + 1, h)
    if a >= b or e >= f:
        return None
    d = depth[e:f, a:b].astype(float)
    vv, uu = np.mgrid[e:f, a:b]
    ok = np.isfinite(d) & (d > 0)
    d, uu, vv = d[ok], uu[ok], vv[ok]
    p = T[:3, :3] @ np.stack([(uu - K[0, 2]) * d / K[0, 0], (vv - K[1, 2]) * d / K[1, 1], d]) + T[:3, 3:4]
    keep = (p[0] >= x0) & (p[0] <= x1) & (p[1] >= y0) & (p[1] <= y1)
    return p[:, keep]


def profile(p, axis, lo, hi, step, min_points):
    """axis (0=X, 1=Y) 를 따라 step 칸마다 높이 중간값. 점이 모자란 칸은 nan. 반환 (칸 가운데, 높이)."""
    n = max(int(math.ceil((hi - lo) / step)), 1)
    mid = lo + (np.arange(n) + 0.5) * step
    z = np.full(n, np.nan)
    if p is None or p.shape[1] == 0:
        return mid, z
    k = np.floor((p[axis] - lo) / step).astype(int)
    ok = (k >= 0) & (k < n)
    k, h = k[ok], p[2][ok]
    order = np.lexsort((h, k))
    k, h = k[order], h[order]
    bins, first, count = np.unique(k, return_index=True, return_counts=True)
    good = count >= min_points
    z[bins[good]] = (h[first[good] + (count[good] - 1) // 2] + h[first[good] + count[good] // 2]) / 2
    return mid, z


def walk(mid, z, out_sign, cfg):
    """바깥(out_sign 쪽 끝)에서 안쪽으로 걸으며 바깥 면의 끝과 판 끝을 찾는다.
    반환 dict: status, edge (바깥 면 끝), plate (판 끝, 못 보면 None), level (바깥 면 높이).
      ok: 바깥 면 → 낮은 바닥(틈)이 보임. 그 뒤 판이 보이면 plate 도 줌
      touch: 바깥 면에서 바로 판 높이로 올라감 (틈이 없거나 판이 바깥 면 위에 걸쳐 있음)
      hidden: 바깥 면과 판 사이가 안 찍힘 (판에 가려 틈을 모름)
      none: 바깥 면을 못 찾음"""
    step = float(mid[1] - mid[0]) if len(mid) > 1 else 1.0
    order = np.arange(len(mid))[::-1] if out_sign > 0 else np.arange(len(mid))
    pos, h = mid[order], z[order]
    lead = max(int(round(cfg['lead_mm'] / step)), 3)
    first = h[:lead][np.isfinite(h[:lead])]
    if len(first) < lead // 2 + 1:
        return {'status': NONE, 'why': '바깥 면이 안 찍힘'}
    level, tol, hide = float(np.median(first)), cfg['tol_mm'], max(int(round(cfg['hidden_mm'] / step)), 1)

    def bound(i):                              # i 칸과 그 바깥 칸 사이 (안쪽으로 걸으므로 i - 1 이 바깥)
        return float(pos[i] + out_sign * step / 2)

    def depart(i, want):                       # i 와 그 다음 찍힌 칸이 같은 쪽으로 벗어남
        nxt = [j for j in range(i + 1, min(i + 4, len(h))) if np.isfinite(h[j])]
        return not nxt or want(h[nxt[0]])

    last, edge, gap_from = None, None, None
    for i in range(lead, len(h)):
        if not np.isfinite(h[i]):
            continue
        if abs(h[i] - level) <= tol:
            last = i
            continue
        hole = i - (last if last is not None else lead - 1) - 1      # 바깥 면 뒤로 안 찍힌 칸 수
        if h[i] < level - tol and depart(i, lambda q: q < level - tol):
            edge, gap_from = bound(i) - out_sign * step, i       # 벗어난 칸까지 바깥 면으로 봄 (틈을 작게). 안 찍힌 곳도 바깥 면
            break
        if h[i] > level + tol and depart(i, lambda q: q > level + tol):
            if hole >= hide:
                return {'status': HIDDEN, 'level': level, 'why': f'바깥 면 뒤 {hole * step:.1f} mm 가 안 찍힘'}
            e = bound(i)
            return {'status': TOUCH, 'level': level, 'edge': e, 'plate': e}
    if edge is None:
        return {'status': NONE, 'level': level, 'why': '바깥 면 끝을 못 찾음'}
    rise, seen = None, gap_from
    for i in range(gap_from + 1, len(h)):
        if not np.isfinite(h[i]):
            continue
        if h[i] > level + tol and depart(i, lambda q: q > level + tol):
            rise = i
            break
        seen = i
    # 판 끝: 판 윗면 높이에서 plate_tol_mm 안에 드는 칸 중 바깥 면에 가장 가까운 칸의 바깥 경계 (판 옆면 점도 판으로 봄)
    low = float(np.nanmin(h[gap_from:rise if rise is not None else len(h)]))
    if rise is None:
        return {'status': OK, 'level': level, 'low': low, 'edge': edge, 'plate': None}
    top = h[rise:rise + 8]
    top = float(np.median(top[np.isfinite(top)]))
    near = rise
    for i in range(rise - 1, gap_from - 1, -1):
        if np.isfinite(h[i]) and h[i] >= top - cfg['plate_tol_mm']:
            near = i
    return {'status': OK, 'level': level, 'low': low, 'edge': edge, 'plate': bound(near), 'top': top}


def sides(T, tcp):
    """카메라가 판 가운데의 어느 쪽에 있는지 (sx, sy). tcp: 카메라 좌표의 TCP (x, y)."""
    return _sign(T[0, 3] - tcp[0]), _sign(T[1, 3] - tcp[1])


def hidden_behind(T, point, top_z, rect):
    """카메라에서 point (x, y, z) 로 가는 광선이 높이 top_z 에서 rect (x0, x1, y0, y1) 안을 지나면 True (판 윗면에 가림)."""
    c = T[:3, 3]
    if c[2] - point[2] <= 1.0 or top_z <= point[2] or top_z >= c[2]:
        return False
    f = (c[2] - top_z) / (c[2] - point[2])
    x, y = c[0] + f * (point[0] - c[0]), c[1] + f * (point[1] - c[1])
    return rect[0] < x < rect[1] and rect[2] < y < rect[3]


def measure(depths, K, T, tcp, nominal, cfg, grip=(0.0, 0.0)):
    """한 자세에서 찍은 깊이로 네 군데 틈. tcp: 카메라 좌표의 TCP (x, y, 로봇 Z). grip: 판 가운데가 TCP 에서 벗어난 양 (앞서 판을 보고 잰 값).
    nominal: 카메라 좌표의 대략 자리 {'y': (아래 경계석 안쪽, 위 경계석 안쪽), 'x': (-X 끝, +X 끝), 'walls': (인도 -X 끝, +X 끝)}.
      x 는 판이 붙을 끝 (벽이나 옆 블록), walls 는 반대쪽 경계석을 볼 띠가 인도 안인지 볼 때만 씀 (없으면 x). 끝 X 가 None 이면 그쪽은 안 봄.
    반환 {'sx', 'sy', 'y_near': {...}, ...}. 각 값의 gap 은 틈 (양수면 떨어짐), plate_seen 은 판 끝을 사진에서 봤는지."""
    d = median_depth(depths) if isinstance(depths, (list, tuple)) or np.ndim(depths) == 3 else np.asarray(depths, float)
    pl, sr, ld = cfg['plate'], cfg['search_mm'], cfg['lead_mm']
    half = (pl['size_mm'][0] / 2, pl['size_mm'][1] / 2)
    sx, sy = sides(T, tcp)
    c = (tcp[0] + grip[0], tcp[1] + grip[1])                        # 판 가운데 (계산)
    rect = (c[0] - half[0], c[0] + half[0], c[1] - half[1], c[1] + half[1])
    rise = tcp[2] - pl['below_tcp_mm'] + pl['thick_mm'] - cfg['outside_top_z']     # 판 윗면이 바깥 면보다 높은 양 (로봇 높이로 계산)
    zr = cfg['z_range']
    out = {'sx': sx, 'sy': sy}

    def one(name, axis, s, guess, band):
        if guess is None:
            return {'status': NONE, 'why': '대략 자리 없음'}
        lo, hi = (guess - sr, guess + sr + ld) if s > 0 else (guess - sr - ld, guess + sr)
        box = (*band, lo, hi) if axis == 1 else (lo, hi, *band)
        p = box_points(d, K, T, box, zr)
        if p is None:
            return {'status': NONE, 'why': '화면 밖'}
        mid, z = profile(p, axis, lo, hi, cfg['bin_mm'], cfg['min_points'])
        r = walk(mid, z, s, cfg)
        model = c[axis] + s * half[axis]
        if r['status'] == TOUCH:            # 판 끝 바로 바깥이 원래 판에 가려 안 보이는 높이면 닿았는지 모름
            q = [0.0, 0.0, r['level']]
            q[axis], q[1 - axis] = model + s * cfg['hidden_mm'], (band[0] + band[1]) / 2
            if hidden_behind(T, q, r['level'] + rise, rect):
                r = {'status': HIDDEN, 'level': r['level'], 'why': '판에 가려 바깥 면 끝이 안 보이는 높이'}
        if r['status'] in (OK, TOUCH):
            seen = r['plate'] is not None
            r['plate_seen'] = seen
            r['plate_model'] = round(model, 2)
            r['gap'] = round(s * (r['edge'] - (r['plate'] if seen else model)), 2)
            if _sign(T[axis, 3] - r['edge']) == -s:     # 카메라가 안쪽에 있어 바깥 면의 옆면이 보임: 윗면 끝이 그만큼 바깥으로 보임
                r['gap'] = round(r['gap'] - cfg['face_mm'], 2)
        return {k: (round(v, 2) if isinstance(v, float) else v) for k, v in r.items()}

    ny = nominal['y'][1] if sy > 0 else nominal['y'][0]
    fy = nominal['y'][0] if sy > 0 else nominal['y'][1]
    xs = nominal.get('x') or (None, None)
    cx_end, fx_end = (xs[1], xs[0]) if sx > 0 else (xs[0], xs[1])
    b = cfg['bands']
    out['y_near'] = one('y_near', 1, sy, ny, (c[0] - b['near_x'], c[0] + b['near_x']))
    a, e = (c[0] + sx * q for q in b['far_x'])                      # 판의 카메라 쪽 X 끝 바깥
    walls = nominal.get('walls') or xs                               # 인도 양 끝 (07 처럼 x 가 빈 자리 끝이면 따로 줌)
    inside = None in walls or (min(walls) + 3.0 <= min(a, e) and max(a, e) <= max(walls) - 3.0)
    out['y_far'] = one('y_far', 1, -sy, fy, (min(a, e), max(a, e))) if inside else {'status': NONE, 'why': '띠가 인도 밖'}
    if out['y_far']['status'] in (OK, TOUCH):                       # 반대쪽 판 끝은 카메라 쪽 판 끝 - 판 폭으로 (판이 보였으면)
        n = out['y_near']
        far_plate = (n['plate'] - sy * pl['size_mm'][1]) if n.get('plate_seen') else c[1] - sy * half[1]
        r = out['y_far']
        r.update(plate=round(far_plate, 2), plate_seen=bool(n.get('plate_seen')), gap=round(-sy * (r['edge'] - far_plate) - cfg['face_mm'], 2))
    a, e = (c[1] + sy * q for q in b['cam_y'])
    out['x_cam'] = one('x_cam', 0, sx, cx_end, (min(a, e), max(a, e)))
    a, e = (c[1] + sy * q for q in b['far_y'])
    out['x_far'] = one('x_far', 0, -sx, fx_end, (min(a, e), max(a, e)))
    if None not in (ny, fy) and out['y_near']['status'] == OK and out['y_far']['status'] == OK:
        out['width'] = round(abs(out['y_near']['edge'] - out['y_far']['edge']), 2)
    return out


def line(m):
    """기록·로그용 한 줄."""
    def one(k):
        r = m.get(k) or {}
        if r.get('status') in (OK, TOUCH):
            return f"{k} {r['gap']:+.1f}{'' if r.get('plate_seen') else '(판 계산)'}"
        return f"{k} {r.get('status', '-')}"
    return ', '.join(one(k) for k in EDGES) + (f", 폭 {m['width']:.1f}" if 'width' in m else '')
