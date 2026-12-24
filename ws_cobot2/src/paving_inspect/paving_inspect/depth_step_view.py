"""깊이 단차 결과를 위에서 본 그림으로. 오른쪽 = 로봇에서 먼 쪽 (+X), 위 = +Y.

바탕색: 블록 기준면에서 벗어난 높이 (파랑 낮음, 흰색 0, 빨강 높음, 검정 깊이 없음).
줄눈 숫자: 줄눈 가운데 단차 mm (절댓값). 초록 OK, 빨강 OVER, 노랑 UNCERTAIN, 회색 MISSING. 숫자 옆 H 뒤가 높은 칸.
OVER 중 T 는 높이 차가 아니라 기울어져서 생긴 턱이고, 이때만 가장 큰 곳의 값을 쓴다.
"""
import cv2
import numpy as np

from .depth_step import MISSING, OK, OVER, TILT, UNCERTAIN, joints
from .pattern_cells import cell_size

COLOR = {OK: (60, 150, 40), OVER: (40, 40, 210), UNCERTAIN: (0, 170, 230), MISSING: (130, 130, 130)}     # BGR
SCALE, MARGIN, RANGE = 4, 30.0, 4.0            # px/mm, 블록 바깥 여유 mm, 색 범위 ±mm


def _colors(dev):
    """기준면에서 벗어난 높이 → 파랑-흰색-빨강."""
    t = np.clip(np.nan_to_num(dev) / RANGE, -1, 1)[..., None]
    hi, lo, mid = np.array([50, 60, 215.]), np.array([200, 110, 40.]), np.array([245, 245, 245.])
    out = np.where(t >= 0, mid + (hi - mid) * t, mid - (lo - mid) * t)
    out[~np.isfinite(dev)] = 0
    return out.astype(np.uint8)


def _text(img, text, xy, size, color, thick=2, box=None):
    """xy 를 가운데로 글자를 쓴다."""
    (w, h), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, size, thick)
    x, y = int(xy[0] - w / 2), int(xy[1] + h / 2)
    if box is not None:
        cv2.rectangle(img, (x - 5, y - h - 5), (x + w + 5, y + base), box, -1)
    cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, color, thick, cv2.LINE_AA)


def shown(j):
    """줄눈에 쓸 값과 표시. 기울어진 턱은 줄눈 가운데가 0 일 수 있어 가장 큰 곳의 값을 쓴다."""
    return (j['worst_mm'], ' T') if j['cause'] == TILT else (j['step_mm'], '')


def render(depths, K, T, cells, frame, block, res, edge=5.0):
    """그림 (BGR). 기준면을 못 찾았으면 깊이 중앙값을 0 으로 칠한다."""
    boxes = {}
    for c in cells:
        u, v = c.center_uv
        a, b = (q / 2 for q in cell_size(c, block))
        boxes[c.cell_id] = np.array([frame.to_base(u + i * a, v + j * b) for i, j in ((1, 1), (1, -1), (-1, -1), (-1, 1))])
    allp = np.concatenate(list(boxes.values()))
    (x0, y0), (x1, y1) = allp.min(0) - MARGIN, allp.max(0) + MARGIN
    w, h = int((x1 - x0) * SCALE), int((y1 - y0) * SCALE)

    def px(p):
        return (float(p[0]) - x0) * SCALE, (y1 - float(p[1])) * SCALE

    # 깊이를 1 mm 격자 높이로 모은다
    d = np.stack(depths).astype(np.float32)
    d[d == 0] = np.nan
    seen = np.isfinite(d).any(0)
    v, u = np.nonzero(seen)
    z = np.nanmedian(d[:, v, u], 0).astype(float)
    p = T[:3, :3] @ np.stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z]) + T[:3, 3:4]
    gw, gh = int(np.ceil(x1 - x0)), int(np.ceil(y1 - y0))
    gx, gy = np.floor(p[0] - x0).astype(int), np.floor(y1 - p[1]).astype(int)
    k = (gx >= 0) & (gx < gw) & (gy >= 0) & (gy < gh)
    ref = res['level'].get('coef')
    dev = p[2, k] - ((ref[0] * p[0, k] + ref[1] * p[1, k] + ref[2]) if ref else (np.median(p[2, k]) if k.any() else 0.0))
    s, n = np.zeros((gh, gw)), np.zeros((gh, gw))
    np.add.at(s, (gy[k], gx[k]), dev)
    np.add.at(n, (gy[k], gx[k]), 1)
    grid = np.where(n > 0, s / np.maximum(n, 1), np.nan)
    img = cv2.resize(_colors(grid), (w, h), interpolation=cv2.INTER_NEAREST)

    info = {c['cell_id']: c for c in res['cells']}
    for cid, b in boxes.items():
        c = info[cid]
        cv2.polylines(img, [np.round([px(q) for q in b]).astype(np.int32)], True, (90, 90, 90), 1, cv2.LINE_AA)
        x, y = px(b.mean(0))
        dx, dy = (48, 0) if np.ptp(b[:, 0]) > np.ptp(b[:, 1]) else (0, 34)         # 세로 블록은 번호 아래에 높이
        _text(img, f'#{cid}', (x - dx, y - dy), 0.8, (20, 20, 20))
        _text(img, f"{c['dev_mm']:+.1f}" if c['status'] == OK else c['status'][:4 if dy else 9], (x + dx, y + dy), 0.6, (20, 20, 20), 1)
    steps = {(j['cell_a'], j['cell_b']): j for j in res['joints']}
    marks = [(steps[(a, b)], xys) for a, b, xys in joints(cells, frame, block, edge)]
    for j, xys in marks:
        a, b = (tuple(int(round(q)) for q in px(xys[i])) for i in (1, 2))
        cv2.line(img, a, b, COLOR[j['status']], 4, cv2.LINE_AA)
    for j, xys in marks:
        if j['step_mm'] is not None:
            q, mark = shown(j)
            text = f"{abs(q):.1f} H{j['cell_a'] if q > 0 else j['cell_b']}{mark}"
        else:
            text = '-'
        _text(img, text, px(xys[0]), 0.45, (255, 255, 255), 1, COLOR[j['status']])

    foot = np.full((70, w, 3), 255, np.uint8)
    bar = np.linspace(-RANGE, RANGE, 200)[None].repeat(16, 0)
    foot[12:28, 20:220] = _colors(bar)
    for t, x in ((f'-{RANGE:.0f}', 20), ('0', 120), (f'+{RANGE:.0f} mm', 220)):
        _text(foot, t, (x, 44), 0.45, (40, 40, 40), 1)
    x = 330
    for name, color in COLOR.items():
        cv2.rectangle(foot, (x, 12), (x + 16, 28), color, -1)
        cv2.putText(foot, name, (x + 22, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (40, 40, 40), 1, cv2.LINE_AA)
        x += 130
    cv2.putText(foot, 'right: +X (away from robot)   up: +Y   joint label: step mm, H = higher block, T = tilted', (330, 54),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (40, 40, 40), 1, cv2.LINE_AA)
    return np.vstack([img, foot])


def render_camera(depth, K, T, cells, frame, block, res, title, width=960):
    """카메라가 보는 방향 그대로. 화소마다 기준면에서 벗어난 높이로 칠하고 칸 번호와 줄눈 단차를 얹는다."""
    d = np.asarray(depth, float)
    h, w = d.shape
    v, u = np.mgrid[:h, :w]
    d = np.where(d > 0, d, np.nan)
    P = [T[i, 0] * (u - K[0, 2]) * d / K[0, 0] + T[i, 1] * (v - K[1, 2]) * d / K[1, 1] + T[i, 2] * d + T[i, 3] for i in range(3)]
    ref = res['level'].get('coef')
    if not ref:                                            # 기준면이 없으면 화면 중앙값을 0 으로
        ref = [0.0, 0.0, float(np.nanmedian(P[2])) if np.isfinite(d).any() else 0.0]
    s = width / w
    img = cv2.resize(_colors(P[2] - (ref[0] * P[0] + ref[1] * P[1] + ref[2])), (width, int(round(h * s))), interpolation=cv2.INTER_NEAREST)

    def px(xy):
        """블록 윗면 위의 점 → 화면. 카메라 뒤면 None."""
        c = T[:3, :3].T @ (np.array([xy[0], xy[1], ref[0] * xy[0] + ref[1] * xy[1] + ref[2]]) - T[:3, 3])
        return ((K[0, 0] * c[0] / c[2] + K[0, 2]) * s, (K[1, 1] * c[1] / c[2] + K[1, 2]) * s) if c[2] > 1 else None

    info = {c['cell_id']: c for c in res['cells']}
    for c in cells:
        uu, vv = c.center_uv
        a, b = (q / 2 for q in cell_size(c, block))
        at = ((-0.45, 0), (0.4, 0)) if a > b else ((0, 0.35), (0, -0.35))            # 번호, 높이를 쓸 곳
        q = [px(frame.to_base(uu + i * a, vv + j * b)) for i, j in ((1, 1), (1, -1), (-1, -1), (-1, 1), *at)]
        if None in q:
            continue
        cv2.polylines(img, [np.round(q[:4]).astype(np.int32)], True, (90, 90, 90), 1, cv2.LINE_AA)
        r = info[c.cell_id]
        _text(img, f'#{c.cell_id}', q[4], 0.6, (20, 20, 20))
        _text(img, f"{r['dev_mm']:+.1f}" if r['status'] == OK else r['status'][:4], q[5], 0.45, (20, 20, 20), 1)
    steps = {(j['cell_a'], j['cell_b']): j for j in res['joints']}
    for ca, cb, xys in joints(cells, frame, block, 5.0):
        j, m = steps[(ca, cb)], px(xys[0])
        if m is not None:
            _text(img, '-' if j['step_mm'] is None else '{:.1f}{}'.format(abs(shown(j)[0]), shown(j)[1]), m, 0.4, (255, 255, 255), 1, COLOR[j['status']])
    cv2.rectangle(img, (0, 0), (width, 30), (40, 40, 40), -1)
    cv2.putText(img, title, (10, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
    return img
