"""적재대 칸마다 맨 위 블록의 층수와 불량(빨간 표시)을 판정한다 (ROS 의존 없음).

칸 위치를 이미 알고 있으므로 블록을 찾지 않고, 칸 좌표를 영상에 투영해 그 안만 본다.
아래에 깔린 블록은 보이지 않는다. 한 장 집을 때마다 다시 불러야 한다.
"""
import cv2
import numpy as np
from paving_stock.stock_depth import measure_all

RED_A = 145             # LAB a 가 이보다 크면 빨강
RED_DEFECT = 0.15       # 빨간 면적 비율이 이보다 크면 불량
MAX_CAM_TILT = 3.0      # 카메라가 수직에서 이보다 기울면 재지 않음 [deg]. stock_depth 는 깊이 차 = 높이 차로 계산
RED_CLEAN = 0.05        # 이보다 작으면 정상. 그 사이는 unknown
DARK_L = 80             # 밝기 중앙값이 이보다 어두우면 검은 적재대 바닥 (실측: 바닥 36~40, 나무 174 이상, 빨간 띠 118)


def _roi(x, y, z, size, K, T):
    """BASE 수평면 위 직사각형의 영상 꼭짓점. 카메라 뒤면 None."""
    dx, dy = size[0] / 2, size[1] / 2
    p = np.array([[x + sx * dx, y + sy * dy, z] for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))])
    c = (p - T[:3, 3]) @ T[:3, :3]
    if c[:, 2].min() <= 0:
        return None
    return np.stack([K[0, 0] * c[:, 0] / c[:, 2] + K[0, 2], K[1, 1] * c[:, 1] / c[:, 2] + K[1, 2]], 1)


def stock_calib(slots, K, T, base_z, layer, max_stack, radius=9.0):
    """paving_stock.stock_depth 가 쓰는 기준을 지금 카메라 자세에서 만든다 (칸을 가득 쌓은 윗면 기준).
    radius: 볼 원의 반지름 [mm]. 블록 폭 24 안에 들어오게."""
    out = []
    for x, y in slots:
        p = (np.array([x, y, base_z + max_stack * layer]) - T[:3, 3]) @ T[:3, :3]
        b = (np.array([x, y, base_z]) - T[:3, 3]) @ T[:3, :3]
        out.append({"u": K[0, 0] * p[0] / p[2] + K[0, 2], "v": K[1, 1] * p[1] / p[2] + K[1, 2],
                    "r": radius * K[0, 0] / p[2], "base_depth": float(b[2]), "calib_depth": float(p[2])})
    return {"slots": out, "counts_at_calib": [max_stack] * len(out)}


def inspect_rack(depths, labs, K, T, slots, base_z, layer=15.0, max_stack=6, size=(14.0, 62.0)):
    """칸마다 층수(CHAN 의 stock_depth)와 맨 위 블록의 불량(색).
    depths, labs: 같은 자세에서 찍은 여러 장. size: 색을 볼 범위 (BASE X, Y mm).
    반환 [{"status": normal|defective|empty|unknown, "count", "layers", "red", "why"}]"""
    def unknown(why):
        return {"status": "unknown", "count": None, "layers": None, "red": None, "why": why}

    tilt = float(np.degrees(np.arccos(np.clip(-T[2, 2], -1, 1))))
    if tilt > MAX_CAM_TILT:
        return [unknown(f"카메라가 {tilt:.1f}° 기울어짐 (수직 자세에서 재야 함)")] * len(slots)
    calib = stock_calib(slots, K, T, base_z, layer, max_stack)
    h, w = depths[0].shape
    out = []
    for s, xy in zip(calib["slots"], slots):
        if not (s["r"] <= s["u"] < w - s["r"] and s["r"] <= s["v"] < h - s["r"]):   # 화면 밖이면 measure_all 이 오류를 냄
            out.append(unknown("화면 밖"))
            continue
        one = {"slots": [s], "counts_at_calib": [max_stack]}
        m = measure_all(depths, (K[0, 0], K[1, 1], K[0, 2], K[1, 2]), one, layer, max_stack)[0][0]
        out.append(_judge(m, labs, K, T, xy, base_z, layer, size))
    return out


def _judge(m, labs, K, T, xy, base_z, layer, size):
    out = {"status": "unknown", "count": None, "layers": m["layers"], "red": None, "why": m["why"]}
    if not m["ok"]:
        return out
    n = m["count"]
    q = _roi(*xy, base_z + n * layer, size, K, T)
    h, w = labs[0].shape[:2]
    if q is None or q.min() < 0 or q[:, 0].max() >= w or q[:, 1].max() >= h:
        out["why"] = "화면 밖"
        return out
    mask = np.zeros((h, w), np.uint8)
    cv2.fillConvexPoly(mask, np.round(q).astype(int), 1)
    px = np.stack([lab[mask > 0] for lab in labs])
    out["red"] = float(np.median((px[..., 1] > RED_A).mean(1)))
    dark = float(np.median(px[..., 0])) < DARK_L
    if dark != (n == 0):                # 높이 기준이 어긋나면 빈 칸을 블록으로 셀 수 있어 색으로 한 번 더 확인
        out["why"] = f"높이({n}층)와 색({'바닥' if dark else '블록'})이 맞지 않음"
        return out
    out["count"] = n
    if n == 0:
        out["status"] = "empty"
    elif out["red"] > RED_DEFECT:
        out["status"] = "defective"
    elif out["red"] < RED_CLEAN:
        out["status"] = "normal"
    else:
        out["why"] = f"빨간 비율이 애매함 ({out['red']:.2f})"
    return out
