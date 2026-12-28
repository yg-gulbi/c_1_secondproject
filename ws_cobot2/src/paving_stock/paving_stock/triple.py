"""적재대 판 위에서 나란히 붙은 블록 묶음(보통 3장)을 자리와 각도에 상관없이 찾음. ROS 없음. 길이 mm, 자리는 BASE.

12-28 사용자: 3장씩 나란히 쌓고 3장을 한 번에 집음. "항상 여기라는 법은 없어서 openCV 똑같이 써야" -> 칸 자리(RACK_SLOTS)를 쓰지 않고 판 전체에서 찾음.
높이는 깊이로, 블록 사이 줄(어두운 틈)과 각도는 색으로 잼. 3장 묶음은 75 x 73.5 로 거의 정사각형이라 윤곽만으로는 어느 쪽이 블록 길이인지 알 수 없음.
"""
import numpy as np

from paving_stock.stock_depth import RACK_BASE_Z, points_in_base

AREA = ((170.0, 322.0), (-20.0, 245.0))      # 찾는 범위 (X, Y): 검은 판과 그 둘레. X 325 부터 레고 벽 (12-28 에 블록 한 장으로 잘못 봄), Y -25 아래는 불량 버림판
LEN, WID, BLOCK_H = 75.0, 24.5, 15.0
PX = 0.25                                    # 위에서 본 그림의 한 점 [mm]
HALF = 60.0                                  # 그 그림의 반폭 [mm]
FULL = 0.6                                   # 블록 한 장 자리에 윗면이 이만큼 보여야 있는 것
SEAM_MIN = 2.0                               # 블록 사이 줄이 둘레보다 이만큼은 어두워야 함 (LAB L). 못 넘으면 방향을 모름
MAX_GROUPS = 6


def _pixels(xy, z, K, T):
    """BASE (n, 2) 의 높이 z 인 점 -> 사진 (n, 2)."""
    c = (np.c_[xy, np.full(len(xy), z)] - T[:3, 3]) @ T[:3, :3]
    return np.c_[K[0] * c[:, 0] / c[:, 2] + K[2], K[1] * c[:, 1] / c[:, 2] + K[3]].astype(np.float32)


def _top_view(img, center, z, K, T):
    """높이 z 평면을 바로 위에서 본 그림. 열 = BASE X, 행 = BASE Y (center 에서 ±HALF)."""
    import cv2
    n = int(2 * HALF / PX)
    corners = np.array([[-HALF, -HALF], [HALF, -HALF], [HALF, HALF], [-HALF, HALF]]) + center
    M = cv2.getPerspectiveTransform(np.array([[0, 0], [n, 0], [n, n], [0, n]], np.float32), _pixels(corners, z, K, T))
    return cv2.warpPerspective(img, M, (n, n), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)


def _turned(img, deg):
    """deg 방향이 가로가 되게 가운데를 두고 돌린 그림."""
    import cv2
    n = img.shape[0]
    return cv2.warpAffine(img, cv2.getRotationMatrix2D((n / 2, n / 2), deg, 1.0), (n, n))


def _seams(dark, deg, count, off):
    """deg 가 블록 길이 방향일 때, 틈 (count - 1)개가 있어야 할 곳이 얼마나 어두운지와 묶음 가운데의 치우침 [mm]. off: 윤곽에서 본 치우침."""
    n = dark.shape[0]
    p = _turned(dark, deg)[:, int(n / 2 - 28 / PX):int(n / 2 + 28 / PX)].mean(1)
    at = (np.arange(count - 1) - (count - 2) / 2) * WID
    best = (-1.0, 0.0)
    for c in np.arange(off - 6.0, off + 6.01, PX):
        k = np.round((at + c + HALF) / PX).astype(int)
        s = float(np.min([p[max(i - 2, 0):i + 3].max() for i in k]))         # 모든 틈이 다 보여야 함
        best = max(best, (s, float(c)))
    return best


def find_groups(bgr, depth, K, T, area=AREA, base_z=RACK_BASE_Z):
    """판 위의 묶음들, 높은 것부터. K = (fx, fy, cx, cy), T = BASE -> 카메라.
    묶음마다 {x, y, angle(블록 길이 방향, 0~180), top_z, layers, count(맨 위 층 장수), blocks: [{x, y, angle, top_z}], ok, why}."""
    import cv2
    P, d32 = points_in_base(depth, K, T), np.asarray(depth, np.float32)
    ok = (depth > 0) & (abs(d32 - cv2.medianBlur(d32, 3)) < 3.0)
    (x0, x1), (y0, y1) = area
    left = ok & (P[..., 0] > x0) & (P[..., 0] < x1) & (P[..., 1] > y0) & (P[..., 1] < y1) & (P[..., 2] > base_z + 0.6 * BLOCK_H) & (P[..., 2] < 235)
    L = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)[..., 0]
    out = []
    for _ in range(MAX_GROUPS):
        z = P[..., 2][left]
        if len(z) < 1500:
            break
        top = np.percentile(z, 98)
        top = float(np.median(z[abs(z - top) < 5]))
        m = cv2.morphologyEx((left & (abs(P[..., 2] - top) < 6)).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((7, 7)))
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((9, 9)))
        n, lab, stat, _ = cv2.connectedComponentsWithStats(m)
        if n < 2:
            break
        k = 1 + int(np.argmax(stat[1:, 4]))
        q = P[(lab == k) & ok][:, :2]
        (cx, cy), _, _ = cv2.minAreaRect(q.astype(np.float32))
        g = _group(L, q, np.array([cx, cy]), top, K, T, base_z) if len(q) > 1000 else None
        if g is not None and g["layers"] == 1:                  # 한 층뿐이면 그 블록만 지움. 가운데를 빼낸 뒤 24 mm 옆에 남은 블록도 찾아야 함
            left &= cv2.dilate((lab == k).astype(np.uint8), np.ones((9, 9))) == 0
        else:                                                   # 더미는 옆면도 보이므로 둘레까지
            left &= np.hypot(P[..., 0] - cx, P[..., 1] - cy) > (60.0 if g is None or g["count"] > 1 else 42.0)
        if g is not None:
            out.append(g)
    return out


def _group(L, q, mid, top, K, T, base_z):
    """윗면 점 q (n, 2) 하나의 묶음."""
    import cv2
    a0 = cv2.minAreaRect(q.astype(np.float32))[2] % 90.0
    view = cv2.GaussianBlur(_top_view(L, mid, top, K, T), (5, 5), 0)
    dark = cv2.morphologyEx(view, cv2.MORPH_BLACKHAT, np.ones((int(6 / PX),) * 2)).astype(np.float32)      # 좁고 어두운 줄만 남김
    n = view.shape[0]
    i = np.round((q - mid + HALF) / PX).astype(int)
    i = i[((i >= 0) & (i < n)).all(1)]
    seen = np.zeros((n, n), np.uint8)
    seen[i[:, 1], i[:, 0]] = 1
    seen = cv2.morphologyEx(seen, cv2.MORPH_CLOSE, np.ones((9, 9))).astype(np.float32)

    def extent(deg):
        """deg 로 돌렸을 때 (길이, 폭, 길이 쪽 치우침, 폭 쪽 치우침)."""
        t = np.radians(deg)
        r = (q - mid) @ np.array([[np.cos(t), -np.sin(t)], [np.sin(t), np.cos(t)]])
        lo, hi = np.percentile(r, 1, 0), np.percentile(r, 99, 0)
        return *(hi - lo), *((hi + lo) / 2)
    best = None
    for base in (a0, a0 + 90.0):
        length, width, _, off = extent(base)
        count = int(round(width / WID))
        if abs(length - LEN) > 12 or not 1 <= count <= 4:
            continue
        for deg in np.arange(base - 4, base + 4.01, 0.5) if count > 1 else [base]:
            s, c = _seams(dark, deg, count, extent(deg)[3]) if count > 1 else (SEAM_MIN, off)
            if best is None or s > best[0]:
                best = (s, float(deg), count, c)
    r = {"x": float(mid[0]), "y": float(mid[1]), "top_z": top, "layers": int(round((top - base_z) / BLOCK_H)), "angle": None, "count": 0, "blocks": [], "ok": False, "why": ""}
    if best is None:
        return dict(r, why="크기가 블록 묶음과 안 맞음")
    s, deg, count, c = best
    if s < SEAM_MIN:
        return dict(r, count=count, why=f"블록 사이 줄이 안 보여 방향을 모름 ({s:.1f})")
    u, v = (np.array([np.cos(np.radians(deg + k)), np.sin(np.radians(deg + k))]) for k in (0, 90))
    along, face = extent(deg)[2], _turned(seen, deg)
    blocks = []
    for j in range(count):
        w = c + (j - (count - 1) / 2) * WID
        a, b = (int((w + HALF + e * (WID / 2 - 3)) / PX) for e in (-1, 1))
        a2, b2 = (int((along + HALF + e * (LEN / 2 - 6)) / PX) for e in (-1, 1))
        if face[a:b, a2:b2].mean() >= FULL:
            x, y = mid + along * u + w * v
            blocks.append({"x": float(x), "y": float(y), "angle": deg % 180.0, "top_z": top})
    x, y = np.mean([[b["x"], b["y"]] for b in blocks], 0) if blocks else mid
    lean = abs(top - base_z - r["layers"] * BLOCK_H)
    return dict(r, x=float(x), y=float(y), angle=deg % 180.0, count=len(blocks), blocks=blocks, seam=round(s, 1), ok=bool(blocks) and lean < 6,
                why="" if blocks and lean < 6 else "층 높이가 안 맞음" if blocks else "윗면이 덜 보임")


def find_stacks(bgr, depth, K, T, area=AREA, base_z=RACK_BASE_Z):
    """더미마다 맨 위 블록과 줄별 층수, 높은 것부터. 12-28 사용자: 맨 위에 한 장이 비면 그 줄은 9개인 것을 알아야 하고, 그때는 한두 장만 집음.
    {x, y (더미 가운데), angle, top_z, layers, blocks: [{x, y, angle, top_z, line}], lines: [1번 줄 층수, 2번, 3번] 또는 None, total}
    줄 번호는 블록 길이 방향의 직각으로 1, 2, 3. lines 가 None 이면 더미 폭이 3장과 안 맞아 줄을 모름 (total 도 None)."""
    P, valid = points_in_base(depth, K, T), depth > 0
    out = []
    for g in sorted((g for g in find_groups(bgr, depth, K, T, area, base_z) if g["ok"]), key=lambda g: -g["top_z"]):
        for s in out:
            u, v = _local(np.array([g["x"], g["y"]]), s)
            if abs(u) < 45 and abs(v) < 60:                       # 같은 더미. 더 낮은 층이면 이미 줄별 층수로 셈
                if g["layers"] == s["layers"]:
                    s["blocks"] += g["blocks"]
                break
        else:
            out.append({k: g[k] for k in ("x", "y", "angle", "top_z", "layers")} | {"blocks": list(g["blocks"])})
    for s in out:
        s["blocks"].sort(key=lambda b: _local(np.array([b["x"], b["y"]]), s)[1])
        _lines(s, P, valid, base_z)
    return out


def _local(xy, s):
    """BASE 점을 더미 기준 (길이 방향, 폭 방향) 으로."""
    t = np.radians(s["angle"])
    d = np.asarray(xy) - (s["x"], s["y"])
    return d[..., 0] * np.cos(t) + d[..., 1] * np.sin(t), -d[..., 0] * np.sin(t) + d[..., 1] * np.cos(t)


def _lines(s, P, valid, base_z):
    """더미 가운데와 줄별 층수를 채움. 한 줄의 높이는 그 줄 가운데에서 직접 잼."""
    s.update(lines=None, total=None)
    u, v = _local(P[..., :2], s)
    z = P[..., 2]
    near = valid & (abs(u) < 28) & (abs(v) < 80) & (z < s["top_z"] + 6)
    if len(s["blocks"]) == 3:
        mid = float(np.mean([_local(np.array([b["x"], b["y"]]), s)[1] for b in s["blocks"]]))
    else:
        for low in (s["top_z"] - 1.4 * BLOCK_H, base_z + 0.6 * BLOCK_H):      # 바로 아래층까지, 안 되면 바닥 위 전부
            q = v[near & (z > low)]
            lo, hi = np.percentile(q, 0.5), np.percentile(q, 99.5)
            if abs(hi - lo - 3 * WID) < 8:
                mid = float(lo + hi) / 2
                break
        else:
            return
    lines = []
    for k in (-1, 0, 1):
        q = z[near & (abs(v - mid - k * WID) < 6)]
        lines.append(int(round((float(np.median(q)) - base_z) / BLOCK_H)) if len(q) > 150 else None)
    t = np.radians(s["angle"])
    s["x"], s["y"] = float(s["x"] - mid * np.sin(t)), float(s["y"] + mid * np.cos(t))
    for b in s["blocks"]:
        b["line"] = int(np.clip(round(float(_local(np.array([b["x"], b["y"]]), s)[1]) / WID) + 2, 1, 3))
        lines[b["line"] - 1] = s["layers"]
    if None not in lines:
        s.update(lines=lines, total=sum(lines))


def draw(bgr, groups, K, T):
    """찾은 블록을 사진에 그림 (확인용)."""
    import cv2
    out = bgr.copy()
    for g in groups:
        for k, b in enumerate(g["blocks"]):
            t = np.radians(b["angle"])
            u, v = np.array([np.cos(t), np.sin(t)]) * LEN / 2, np.array([-np.sin(t), np.cos(t)]) * WID / 2
            c = _pixels(np.array([b["x"], b["y"]]) + np.array([-u - v, u - v, u + v, -u + v]), b["top_z"], K, T)
            cv2.polylines(out, [np.round(c).astype(np.int32)], True, (0, 200, 0), 3)
            cv2.putText(out, str(k + 1), tuple(int(q) for q in c.mean(0)), 0, 1.0, (0, 0, 255), 3)
    return out
