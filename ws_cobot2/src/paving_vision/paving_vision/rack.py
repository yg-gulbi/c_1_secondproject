"""적재대 칸마다 맨 위 블록의 층수와 불량(빨간 표시)을 판정한다 (ROS 의존 없음).

칸 위치를 이미 알고 있으므로 블록을 찾지 않고, 칸 좌표를 영상에 투영해 그 안만 본다.
아래에 깔린 블록은 보이지 않는다. 한 장 집을 때마다 다시 불러야 한다.
"""
import cv2
import numpy as np

RED_A = 145             # LAB a 가 이보다 크면 빨강
RED_DEFECT = 0.15       # 빨간 면적 비율이 이보다 크면 불량
RED_CLEAN = 0.05        # 이보다 작으면 정상. 그 사이는 unknown
DARK_L = 80             # 밝기 중앙값이 이보다 어두우면 검은 적재대 바닥 (실측: 바닥 36~40, 나무 174 이상, 빨간 띠 118)
LAYER_TOL = 0.35        # 층수가 정수에서 이만큼 넘게 벗어나면 unknown


def _roi(x, y, z, size, K, T):
    """BASE 수평면 위 직사각형의 영상 꼭짓점. 카메라 뒤면 None."""
    dx, dy = size[0] / 2, size[1] / 2
    p = np.array([[x + sx * dx, y + sy * dy, z] for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))])
    c = (p - T[:3, 3]) @ T[:3, :3]
    if c[:, 2].min() <= 0:
        return None
    return np.stack([K[0, 0] * c[:, 0] / c[:, 2] + K[0, 2], K[1, 1] * c[:, 1] / c[:, 2] + K[1, 2]], 1)


def inspect_slot(lab, depth, K, T, xy, base_z, layer=15.0, max_stack=6, size=(14.0, 62.0)):
    """칸 하나. size: 볼 범위 (BASE X, Y mm). 블록 24x75 보다 작게 잡아 위치 오차와 기둥을 피함.
    반환 {"status": normal|defective|empty|unknown, "count", "top_z", "red", "why"}"""
    h, w = depth.shape
    best, inside = None, False
    for n in range(max_stack + 1):              # 층마다 투영 위치가 다르므로 층을 가정하고 맞는 것을 고름
        q = _roi(*xy, base_z + n * layer, size, K, T)
        if q is None or q.min() < 0 or q[:, 0].max() >= w or q[:, 1].max() >= h:
            continue
        inside = True
        mask = np.zeros((h, w), np.uint8)
        cv2.fillConvexPoly(mask, np.round(q).astype(int), 1)
        v, u = np.nonzero(mask)
        z = depth[v, u].astype(float)
        ok = z > 0
        if ok.sum() < 0.5 * len(z):
            continue
        ray = np.stack([(u[ok] - K[0, 2]) / K[0, 0], (v[ok] - K[1, 2]) / K[1, 1], np.ones(ok.sum())])
        zs = (T[:3, :3] @ (ray * z[ok]))[2] + T[2, 3]
        top = float(np.median(zs))
        err = abs((top - base_z) / layer - n)
        if best is None or err < best[0]:
            flat = float((np.abs(zs - top) < layer / 2).mean())
            best = (err, n, top, float((lab[v, u, 1] > RED_A).mean()), flat,
                    float(np.median(lab[v, u, 0])) < DARK_L)
    out = {"status": "unknown", "count": None, "top_z": None, "red": None, "why": ""}
    if best is None:
        out["why"] = "깊이 부족" if inside else "화면 밖"
        return out
    err, n, top, red, flat, dark = best
    out.update(top_z=top, red=red)
    if err > LAYER_TOL:
        out["why"] = f"층수가 애매함 ({(top - base_z) / layer:.2f}층)"
    elif flat < 0.8:
        out["why"] = "윗면이 가려졌거나 기울어짐"
    elif dark != (n == 0):          # 높이 기준이 어긋나면 빈 칸을 블록으로 셀 수 있어 색으로 한 번 더 확인
        out["why"] = f"높이({n}층)와 색({'바닥' if dark else '블록'})이 맞지 않음"
    else:
        out["count"] = n
        if n == 0:
            out["status"] = "empty"
        elif red > RED_DEFECT:
            out["status"] = "defective"
        elif red < RED_CLEAN:
            out["status"] = "normal"
        else:
            out["why"] = f"빨간 비율이 애매함 ({red:.2f})"
    return out


def vote(results, min_ratio=0.8):
    """프레임별 결과를 합침. 같은 판정이 min_ratio 이상이 아니면 unknown (정상으로 넘기지 않음)."""
    keys = [(r["status"], r["count"]) for r in results]
    top = max(set(keys), key=keys.count)
    same = [r for r, k in zip(results, keys) if k == top]
    if len(same) < min_ratio * len(results):
        return {"status": "unknown", "count": None, "top_z": None, "red": None, "why": "프레임마다 판정이 다름"}
    out = dict(same[-1])
    for k in ("top_z", "red"):
        if out[k] is not None:
            out[k] = float(np.median([r[k] for r in same]))
    return out
