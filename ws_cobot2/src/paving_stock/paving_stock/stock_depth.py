"""적재대 재고를 D435 깊이로 세기 (2026-12-23 chan, 노션 02-1 "RGB·깊이 영상으로 적재대별 재고 추정", 02-3 "집기 위치와 남은 수량").

1차: 4칸을 그리퍼로 하나씩 눌러서 윗면을 잼 (가상 기록 약 45 s).
2차: 손목 D435 로 적재대 위 한 자세에서 깊이를 몇 장 찍어 4칸을 한 번에 셈 (이동 + 약 1 s). 깊이만 씀.
칸 위치를 아는 경우용. 맵 없이 사진 한 장에서 기둥을 찾을 때는 stack_count.py.

알고리즘 (규칙 기반, 칸당 수 ms)
  1) 깊이 N 장(기본 5)의 픽셀별 중앙값 → 튀는 값·구멍 줄이기 (0 = 깊이 없음은 빼고)
  2) 칸 영역(ROI, 칸 윗면 가운데 원) 안의 점을 카메라 좌표로 펴서 RANSAC 평면 맞추기
     → 윗면 깊이(영역 가운데 광선이 평면과 만나는 곳), 기울기(평면 법선과 카메라 축 사이 각), 평면에 맞는 점 비율
  3) 층 = (그 칸 빈 바닥판 깊이 - 윗면 깊이) / 블록 두께 → 반올림이 개수
  4) 신뢰도: 유효 픽셀 비율, 평면에 맞는 점 비율, 층이 정수에서 떨어진 정도, 기울기, 0~최대 개수 범위
     → 하나라도 기준 밖이면 '재확인' (그 칸은 다시 찍어서 잼)
  카메라가 아래를 보고 있으므로 깊이(광축 방향 거리) 차이 = 높이 차이. hand-eye·TCP 오차는 기준 깊이(아래)에 흡수됨.

기준 (한 번, 실물에서): ~/c1_logs/stock_depth.json
  촬영 자세(TCP posx) + 칸마다 화면 위치(u, v, 반지름 px) + 빈 바닥판 깊이(mm).
  ros2 run paving_stock stock_depth_calib --ros-args -p counts:="[6,6,6,6]"
    → 적재대 4칸 가운데 위로 카메라가 오게 TCP 를 계산해서 이동 (move:=false 면 지금 자세 그대로), 깊이를 찍고
      칸 위치는 hand-eye 로 칸 윗면을 화면에 투영해서 잡고, 알려 준 개수로 바닥판 깊이를 거꾸로 계산해 저장.
  칸 화면 위치가 어긋나면 저장된 json 의 u, v 를 고치면 됨 (~/c1_logs/stock_images/ 의 컬러 사진으로 확인).

학습 데이터 (YOLO 외관 검사용): 찍을 때마다 컬러 jpg + 깊이 png(16bit mm) + 메타 json 을 ~/c1_logs/stock_images/ 에 저장.

토픽 (realsense2_camera 기본 이름 두 가지를 다 들음):
  /camera/camera/aligned_depth_to_color/image_raw, /camera/aligned_depth_to_color/image_raw (16UC1, mm)
  /camera/camera/color/image_raw, /camera/color/image_raw, .../color/camera_info
"""
import json
import math
import os
import threading
import time

import numpy as np

CALIB_PATH = os.path.expanduser("~/c1_logs/stock_depth.json")
IMAGE_DIR = os.path.expanduser("~/c1_logs/stock_images")

# 판정 기준
MIN_VALID = 0.5        # 영역 안 깊이가 있는 픽셀 비율
MIN_INLIER = 0.6       # RANSAC 평면에 맞는 점 비율
MAX_FRAC = 0.3         # 층이 정수에서 이만큼 넘게 떨어지면 애매 (15 mm 블록이면 4.5 mm)
MAX_TILT_DEG = 6.0     # 윗면이 이만큼 넘게 기울면 블록이 비뚤게 놓임
RANSAC_ITERS = 120
RANSAC_TOL_MM = 2.0


# ------------------------------------------------------------------ 자세·좌표
def zyz_to_R(rx, ry, rz):
    """두산 posx 회전 (ZYZ, deg) → 3x3."""
    a, b, c = (math.radians(v) for v in (rx, ry, rz))
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    Rz1 = np.array([[ca, -sa, 0], [sa, ca, 0], [0, 0, 1]])
    Ry = np.array([[cb, 0, sb], [0, 1, 0], [-sb, 0, cb]])
    Rz2 = np.array([[cc, -sc, 0], [sc, cc, 0], [0, 0, 1]])
    return Rz1 @ Ry @ Rz2


def posx_to_T(p):
    T = np.eye(4)
    T[:3, :3] = zyz_to_R(*p[3:6])
    T[:3, 3] = p[:3]
    return T


LIVE_HANDEYE = os.path.expanduser("~/c1_logs/handeye/T_gripper2camera_live.npy")


def load_handeye(path=None):
    """TCP(그리퍼) → 카메라 4x4 [mm].
    12-23 chan (rack-vision.md, 사용자 "카메라 보정값은 실시간으로"): 작업 시작 때 handeye.py 로 다시 맞춘 값
    (~/c1_logs/handeye/T_gripper2camera_live.npy) 이 있으면 그걸, 없으면 패키지 값 (jhk 12-23 재보정, TCP 228 mm)."""
    if path is None and os.path.exists(LIVE_HANDEYE):
        return np.load(LIVE_HANDEYE)
    if path is None:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory("paving_stock"), "config", "T_gripper2camera.npy")
    return np.load(path)


def capture_tcp(target_xy, z, ori, T_tc):
    """카메라 광학 중심이 target_xy 바로 위에 오는 TCP posx (높이 z, 자세 ori)."""
    off = zyz_to_R(*ori) @ T_tc[:3, 3]
    return [float(target_xy[0] - off[0]), float(target_xy[1] - off[1]), float(z), *map(float, ori)]


def project(p_base, tcp_pose, T_tc, K):
    """BASE 점 [mm] → 화면 (u, v) 와 깊이 [mm]."""
    T_bc = posx_to_T(tcp_pose) @ T_tc
    pc = np.linalg.inv(T_bc) @ np.array([*p_base, 1.0])
    fx, fy, cx, cy = K
    return fx * pc[0] / pc[2] + cx, fy * pc[1] / pc[2] + cy, pc[2]


# ------------------------------------------------------------------ 알고리즘
def median_depth(frames):
    """N 장의 픽셀별 중앙값 (0 = 없음은 빼고). frames: list of HxW uint16 [mm]."""
    st = np.stack(frames).astype(np.float32)
    st[st <= 0] = np.nan
    with np.errstate(all="ignore"), __import__("warnings").catch_warnings():
        __import__("warnings").simplefilter("ignore", RuntimeWarning)          # 전부 0 인 픽셀 (All-NaN) 은 0 으로
        med = np.nanmedian(st, axis=0)
    return np.nan_to_num(med, nan=0.0)


def fit_plane_ransac(P, iters=RANSAC_ITERS, tol=RANSAC_TOL_MM, rng=None):
    """P: Nx3 [mm]. 반환 (n(단위 법선), d, 인라이어 비율) — n·p + d = 0."""
    rng = rng or np.random.default_rng(0)
    N = len(P)
    if N < 3:
        return None, None, 0.0
    # 12-23: 후보 평면을 한꺼번에 (반복문 대신 행렬) → 칸당 수 ms
    idx = rng.integers(0, N, size=(iters, 3))
    a, b, c = P[idx[:, 0]], P[idx[:, 1]], P[idx[:, 2]]
    n = np.cross(b - a, c - a)
    ln = np.linalg.norm(n, axis=1)
    good = ln > 1e-6
    if not good.any():
        return None, None, 0.0
    n = n[good] / ln[good, None]
    d = -(n * a[good]).sum(axis=1)
    cnt = (np.abs(P @ n.T + d) < tol).sum(axis=0)
    k = int(cnt.argmax())
    n, d, best_cnt = n[k], d[k], int(cnt[k])
    inl = P[np.abs(P @ n + d) < tol]                      # 인라이어로 다시 맞춤 (최소제곱)
    if len(inl) >= 3:
        c0 = inl.mean(axis=0)
        _, _, vt = np.linalg.svd(inl - c0, full_matrices=False)   # 12-23: full 이면 N x N 행렬을 만들어 느림
        n = vt[2] / np.linalg.norm(vt[2])
        d = -n @ c0
    if n[2] < 0:
        n, d = -n, -d
    return n, d, best_cnt / N


def measure_slot(depth, K, u0, v0, r, base_depth, block_h, max_stack, rng=None):
    """칸 하나. 반환 dict: count, layers, top_depth, tilt, valid, inlier, ok, why."""
    h, w = depth.shape[-2:]
    fx, fy, cx, cy = K
    u0i, v0i, ri = int(round(u0)), int(round(v0)), int(round(r))
    y0, y1, x0, x1 = max(0, v0i - ri), min(h, v0i + ri + 1), max(0, u0i - ri), min(w, u0i + ri + 1)
    if depth.ndim == 3:                                   # N 장 그대로 받으면 이 영역만 중앙값 (전체 화면은 느림)
        depth_roi = median_depth(list(depth[:, y0:y1, x0:x1]))
    else:
        depth_roi = depth[y0:y1, x0:x1]
    ys, xs = np.mgrid[y0:y1, x0:x1]
    m = (xs - u0) ** 2 + (ys - v0) ** 2 <= r * r
    z = depth_roi[m] if depth_roi.size else np.zeros(0)
    xs, ys = xs[m], ys[m]
    out = {"count": None, "layers": None, "top_depth": None, "tilt": None, "valid": 0.0, "inlier": 0.0,
           "ok": False, "why": ""}
    if len(z) == 0:
        out["why"] = "칸 영역이 화면 밖"
        return out
    good = z > 0
    out["valid"] = float(good.mean())
    if out["valid"] < MIN_VALID:
        out["why"] = f"깊이 있는 픽셀 {out['valid'] * 100:.0f}% (기준 {MIN_VALID * 100:.0f}%)"
        return out
    z = z[good].astype(np.float64)
    P = np.stack([(xs[good] - cx) * z / fx, (ys[good] - cy) * z / fy, z], axis=1)
    if len(P) > 800:                                      # 속도: 점 800개면 충분
        P = P[(rng or np.random.default_rng(1)).choice(len(P), 800, replace=False)]
    n, d, inl = fit_plane_ransac(P, rng=rng)
    out["inlier"] = float(inl)
    if n is None:
        out["why"] = "평면을 못 맞춤"
        return out
    ray = np.array([(u0 - cx) / fx, (v0 - cy) / fy, 1.0])
    t = -d / (n @ ray)
    top = float(t * ray[2])
    tilt = math.degrees(math.acos(min(1.0, abs(n[2]))))
    layers = (base_depth - top) / block_h
    cnt = int(round(layers))
    out.update(top_depth=top, tilt=tilt, layers=layers, count=max(cnt, 0))
    why = []
    if inl < MIN_INLIER:
        why.append(f"평면에 맞는 점 {inl * 100:.0f}%")
    if abs(layers - cnt) > MAX_FRAC:
        why.append(f"층 {layers:.2f} (정수에서 {abs(layers - cnt):.2f})")
    if tilt > MAX_TILT_DEG:
        why.append(f"윗면 기울기 {tilt:.1f}°")
    if layers <= -0.5 or (max_stack is not None and layers >= max_stack + 0.5):
        why.append(f"층 {layers:.2f} 가 0~{max_stack or ''} 밖")
    out["ok"] = not why
    out["why"] = ", ".join(why)
    return out


def slot_pixel(s, depth, K, block_h, n_calib):
    """12-23: 칸 기둥은 위아래로 서 있어서 윗면이 낮아지면(멀어지면) 화면에서 가운데 쪽으로 들어옴 (6층→0층이면 25 px 쯤).
    기준 때 깊이 zc 에서 (u, v) 였으면 깊이 z 에서는 cx + (u - cx) * zc / z."""
    zc = s.get("calib_depth", s["base_depth"] - n_calib * block_h)
    fx, fy, cx, cy = K
    return cx + (s["u"] - cx) * zc / depth, cy + (s["v"] - cy) * zc / depth


def measure_all(frames, K, calib, block_h, max_stack):
    """반환 (칸마다 결과, 저장용 깊이 = 마지막 한 장). 중앙값은 칸 영역에서만 계산 (12-23: 전체 화면 520 ms → 수 ms).
    두 번 잼: 기준 위치에서 윗면 깊이를 대충 얻고 → 그 깊이에 맞게 칸 화면 위치를 옮겨서 다시."""
    st = np.stack(frames)
    out = []
    n_cal = calib.get("counts_at_calib") or [max_stack] * len(calib["slots"])
    for s, nc in zip(calib["slots"], n_cal):
        r = measure_slot(st, K, s["u"], s["v"], s["r"], s["base_depth"], block_h, max_stack)
        for _ in range(2):
            if r["top_depth"] is None:
                break
            u, v = slot_pixel(s, r["top_depth"], K, block_h, nc)
            r = measure_slot(st, K, u, v, s["r"], s["base_depth"], block_h, max_stack)
        out.append(r)
    return out, frames[-1]


# ------------------------------------------------------------------ 적재대 비전 (rack-vision.md, 12-23 chan)
# 기준 파일 없이 hand-eye + 촬영 자세만으로: 칸마다 맨 위 블록을 찾고 (x, y, 윗면 Z, 각도, 빨강 비율),
# 적재판 높이를 이번 사진에서 직접 재서 (사용자 "적재판이랑 높이로 생각해서") 개수 = (윗면 Z - 적재판 Z) / 15.
RACK_CAPTURE = [320.0, 15.0, 275.0, 131.15, 179.97, 131.66]      # 네 칸이 다 보이는 TCP (228 mm)
RACK_SLOTS = {1: (280.01, 152.38), 2: (280.01, 40.01), 3: (229.01, 152.38), 4: (229.01, 40.01)}
RACK_BASE_Z = 11.0             # 적재판 BASE Z (카메라로 잰 값. 1차 -38.39 는 TCP 접촉 높이라 쓰면 안 됨)
BLOCK_LEN, BLOCK_WID = (70.0, 79.0), (22.0, 28.5)
RACK_TOP_MAX = 200.0           # 더미 윗면이 이보다 높으면 집지 않음. 나르는 높이가 TCP Z 233, 쥔 블록이 그 아래로 약 12 mm (12층 = 191)
RACK_HIGH, RACK_SEE_MAX = 123.5, 235.0      # 7층 윗면 116 과 8층 131 의 사이, 더미로 볼 가장 높은 점 (쥔 블록은 250 이상)
TOP_TOL_MM = 6.0               # 윗면 Z 가 적재판 + 15 x 개수에서 이만큼 넘게 벗어나면 집지 않음
PLATE_TOL_MM = 4.0             # 이번에 잰 적재판이 11.0 에서 이만큼 넘게 다르면 hand-eye 어긋남 경고
DARK_L = (90, 110, 130, 70, 50)  # 이보다 어두우면 (LAB L) 바닥·옆면으로 보고 뺌. 크기가 맞을 때까지 차례로
                               #   올리기: 옆면 빼기 / 내리기: 불량 블록의 어두운 빨간 띠(L 약 82)가 빠져 토막 난 것 되살리기
PICK_DX = -1.7                 # 집는 위치 X 보정 (첫 블록 놓고 잰 오차 1회)


def on_plane(uv, K, T, z):
    """픽셀 시선이 BASE 수평면 Z=z 와 만나는 점. T = BASE->카메라, K = (fx, fy, cx, cy)."""
    fx, fy, cx, cy = K
    d = T[:3, :3] @ np.array([(uv[0] - cx) / fx, (uv[1] - cy) / fy, 1.0])
    return T[:3, 3] + d * (z - T[2, 3]) / d[2]


def points_in_base(depth, K, T):
    """깊이 영상 전체 -> BASE 좌표 (H, W, 3)."""
    fx, fy, cx, cy = K
    v, u = np.mgrid[0:depth.shape[0], 0:depth.shape[1]]
    ray = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones(u.shape)], -1)
    return (ray @ T[:3, :3].T) * depth[..., None] + T[:3, 3]


def rack_base_z(tops, counts, layer=15.0):
    """tops: 칸마다 맨 위 블록 윗면 Z, counts: 손으로 센 층수 → 적재판 Z (칸끼리 4 mm 넘게 다르면 오류)."""
    base = np.asarray(tops, float) - np.asarray(counts) * layer
    if np.ptp(base) > 4:
        raise ValueError(f"칸마다 바닥 높이가 너무 다름: {base.round(1)}")
    return float(np.median(base))


def plate_z(P, valid, slot_xy, expect=RACK_BASE_Z):
    """칸 둘레에서 적재판 높이를 이번 사진으로 잼 (expect ±10 mm 안 점의 중앙값). 점이 적으면 None (검은 판은 깊이가 잘 안 나옴)."""
    near = valid & (abs(P[..., 0] - slot_xy[0]) < 40) & (abs(P[..., 1] - slot_xy[1]) < 70)
    z = P[..., 2][near]
    z = z[abs(z - expect) < 10]
    return float(np.median(z)) if len(z) >= 80 else None


def find_top_block(bgr, depth, K, T, slot_xy, P=None):
    """칸 하나의 맨 위 블록 (rack-vision.md 3). 못 찾으면 None. bgr 이 None 이면 밝기 거르기 없이.
    색은 밝기(LAB L)만 씀. 빨간 조건·빨간 비율은 쓰지 않음 (12-23 chan). 불량은 defect.py 가 판정.
    크기가 블록과 안 맞으면 밝기 기준을 DARK_L 차례로 바꿔 다시 잼 (12-23 jhk: 옆면이 섞이면 폭이 29~39 mm 로 나왔음)."""
    b = None
    for dark in DARK_L if bgr is not None else DARK_L[:1]:
        r = _top_block(bgr, depth, K, T, slot_xy, P, dark)
        if r and BLOCK_LEN[0] <= r["length"] <= BLOCK_LEN[1] and BLOCK_WID[0] <= r["width"] <= BLOCK_WID[1]:
            return r
        b = b or r
    return b


def _top_block(bgr, depth, K, T, slot_xy, P, dark):
    import cv2
    P = points_in_base(depth, K, T) if P is None else P
    near = (depth > 0) & (abs(P[..., 0] - slot_xy[0]) < 26) & (abs(P[..., 1] - slot_xy[1]) < 52)
    z = P[..., 2][near]
    # 8층부터 (윗면 131~): 블록 윗면만큼 점이 모여 있을 때만 더미로 봄. 쥔 블록 (Z 250 쯤) 가장자리의 튀는 점은 드문드문함
    high = z[(z > RACK_HIGH) & (z < RACK_SEE_MAX)]
    face = 75 * 24.5 * K[0] * K[1] / max(T[2, 3] - (np.median(high) if len(high) else 0.0), 1.0) ** 2      # 윗면 하나의 점 수
    z = high if len(high) > 0.4 * face else z[z < 130]
    if len(z) < 200:
        return None
    top = np.percentile(z, 97)
    top = float(np.median(z[abs(z - top) < 5]))                                   # 윗면 높이
    d32 = np.asarray(depth, np.float32)
    smooth = abs(d32 - cv2.medianBlur(d32, 3)) < 3.0                              # 가장자리 튀는 점 빼기
    m = near & smooth & (abs(P[..., 2] - top) < 6)
    if bgr is not None:
        m &= cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)[..., 0] > dark                  # 검은 바닥이 아닌 곳 (밝기만)
    m = m.astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((7, 7)))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((9, 9)))
    contours = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    if not contours:
        return None
    big = max(contours, key=cv2.contourArea)
    box = cv2.boxPoints(cv2.minAreaRect(big))
    q = np.array([on_plane(p, K, T, top)[:2] for p in box])
    a, b = q[1] - q[0], q[2] - q[1]
    if np.linalg.norm(a) < np.linalg.norm(b):
        a, b = b, a
    x, y = q.mean(0)
    M = cv2.moments(big)
    uv = (M["m10"] / M["m00"], M["m01"] / M["m00"]) if M["m00"] else tuple(box.mean(0))
    return {"x": float(x), "y": float(y), "top_z": top, "uv": [float(uv[0]), float(uv[1])],
            "angle": float(np.degrees(np.arctan2(a[1], a[0])) % 180),             # 긴 변과 BASE X 사이 각
            "length": float(np.linalg.norm(a)), "width": float(np.linalg.norm(b))}


RECENTER_MIN, RECENTER_MAX = 1.5, 25.0   # 블록 중심이 칸 중앙에서 이만큼 [mm] 벗어나면 블록 중심으로 다시 잼 (X 칸 간격 51 의 절반까지)


def _size_ok(b):
    return b is not None and BLOCK_LEN[0] <= b["length"] <= BLOCK_LEN[1] and BLOCK_WID[0] <= b["width"] <= BLOCK_WID[1]


def recenter(b, color, depth, K, T, xy, P):
    """12-24 chan (rack-vision.md "갯수: 칸 중앙이 아니라 찾은 x, y 에서"): 더미가 칸 중앙에서 밀려 있으면
    찾는 창(±26 x ±52 mm)이 블록 끝을 잘라 크기가 틀려 보류됨 → 찾은 블록 중심으로 창을 옮겨 한 번 더.
    새 결과가 크기 맞으면 그걸, 아니면 처음 것. 로봇 동작은 안 늘어남 (같은 사진)."""
    if b is None:
        return b
    off = float(np.hypot(b["x"] - xy[0], b["y"] - xy[1]))
    if not RECENTER_MIN <= off <= RECENTER_MAX:
        return b
    b2 = find_top_block(color, depth, K, T, (b["x"], b["y"]), P)
    if b2 is not None and (_size_ok(b2) or not _size_ok(b)):
        b2["recentered"] = round(off, 1)
        return b2
    return b


# ------------------------------------------------------------------ 12-24 chan: YOLO 회전 박스(OBB)로 블록 중심·각도
# 사용자 "지금 코드에서 가운데를 못 잡는 게 보여서 정확하게 가운데를 → 회전 박스". 높이(윗면 Z·개수)는 그대로 깊이로,
# 중심 X·Y·각도만 OBB 꼭짓점을 윗면 높이 평면에 투영해서 얻음. 가중치가 없거나 칸에 맞는 박스가 없으면 깊이 결과 그대로.
OBB_MODEL = os.path.expanduser("~/c1_logs/yolo/block_obb_v4.pt")  # 12-24 chan: 4차 (실제 적재대 22장 중 21장 통과, 1차 8장). 1차는 block_obb.pt
OBB_WIN = (20.0, 45.0)          # 깊이로 찾은 중심에서 박스 중심이 이 안 [mm] (X, Y) 이어야 그 칸 블록. 칸 간격(51, 112)의 절반보다 작게 (옆 칸 박스 안 잡게)
_obb = {"det": None, "tried": False}


def obb_bundled(name="block_obb_v4.pt"):
    """패키지 models/<name> (설치본 share → 소스 순서). 12-24 chan: 기본 4차, 없으면 1차 block_obb_yolo11n.pt."""
    try:
        from ament_index_python.packages import get_package_share_directory
        base = os.path.join(get_package_share_directory("paving_stock"), "models")
    except Exception:                                        # noqa: BLE001  ROS 없이 시험할 때
        base = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "models")
    for n in (name, "block_obb_yolo11n.pt"):
        if os.path.exists(os.path.join(base, n)):
            return os.path.join(base, n)
    return None


def obb_detector():
    """OBB 가중치가 있으면 한 번만 읽어 둠 (paving_stock.defect.YoloDefect 재사용: 박스 = 꼭짓점 4개). 없으면 None."""
    if _obb["tried"]:
        return _obb["det"]
    _obb["tried"] = True
    path = os.environ.get("PAVING_RACK_OBB") or OBB_MODEL
    if not os.path.exists(path):
        path = obb_bundled()                                  # 12-24: 패키지에 넣어 둔 4차 모델 (없으면 1차)
    if not path or not os.path.exists(path):
        return None
    try:
        from paving_stock.defect import YoloDefect
        d = YoloDefect(path)
        if d.ready() and getattr(d.model, "task", "obb") == "obb":
            _obb["det"] = d
    except Exception:                                        # noqa: BLE001  ultralytics 없음 등 → 깊이만
        pass
    return _obb["det"]


def obb_pose(boxes, K, T, top_z, xy, win=OBB_WIN):
    """회전 박스들 중 이 칸 블록 하나 → {x, y, angle, length, width, conf} (윗면 높이 평면 위, BASE mm·도). 없으면 None.
    boxes: [(꼭짓점 4x2 픽셀, 클래스, 확신도)] (YoloDefect._detect 와 같음)."""
    best = None
    for poly, _c, conf in boxes or []:
        q = np.array([on_plane(p, K, T, top_z)[:2] for p in np.asarray(poly, float)])
        c = q.mean(0)
        if abs(c[0] - xy[0]) > win[0] or abs(c[1] - xy[1]) > win[1]:
            continue
        d = float(np.hypot(c[0] - xy[0], c[1] - xy[1]))
        if best is None or d < best[0]:
            best = (d, q, conf)
    if best is None:
        return None
    _, q, conf = best
    a, b = q[1] - q[0], q[2] - q[1]
    if np.linalg.norm(a) < np.linalg.norm(b):
        a, b = b, a
    x, y = q.mean(0)
    return {"x": float(x), "y": float(y), "angle": float(np.degrees(np.arctan2(a[1], a[0])) % 180),
            "length": float(np.linalg.norm(a)), "width": float(np.linalg.norm(b)), "conf": float(conf)}


def measure_rack(frames, color, K, tcp, T_tc, block_h=15.0, max_stack=None, slots=None, base_z=RACK_BASE_Z, detector="auto"):
    """기준 파일 없이 4칸을 셈. frames: 깊이 N 장 (8 장 이상 권장), tcp: 찍을 때 TCP posx.
    칸마다 {slot, count, layers, x, y, top_z, plate_z, angle, length, width, defect, pick, ok, why}
    max_stack: 칸마다 최대 개수. None 이면 제한 없음 (12-24 사용자), 대신 윗면이 RACK_TOP_MAX 보다 높으면 집지 않음.
    + 정보 {plate_z 칸별, plate_dz (이번에 잰 적재판 - 11.0), handeye_warn}."""
    T = posx_to_T(tcp) @ T_tc
    depth = median_depth(frames) if len(frames) > 1 else np.asarray(frames[0], np.float32)
    P = points_in_base(depth, K, T)
    valid = depth > 0
    slots = slots or RACK_SLOTS
    plates = {k: plate_z(P, valid, xy, base_z) for k, xy in slots.items()}
    seen = [v for v in plates.values() if v is not None]
    live = float(np.median(seen)) if seen else None                    # 이번 사진의 적재판 높이 (칸들 중앙값)
    info = {"plate_z": plates, "plate_live": live, "plate_dz": None if live is None else live - base_z,
            "handeye_warn": None}
    if live is not None and abs(live - base_z) > PLATE_TOL_MM:
        info["handeye_warn"] = (f"이번에 잰 적재판 Z {live:.1f} mm 가 기준 {base_z:.1f} 와 {live - base_z:+.1f} mm 다름 "
                                f"→ 카메라 보정(handeye) 다시")
    det = obb_detector() if detector == "auto" else detector
    boxes = det._detect(color) if det is not None and color is not None and det.ready() else None
    info["xy_from"] = "obb" if boxes is not None else "depth"
    out = []
    for k, xy in slots.items():
        r = {"slot": k, "count": None, "layers": None, "ok": False, "why": "", "defect": None, "pick": None}
        b = find_top_block(color, depth, K, T, xy, P)
        b = recenter(b, color, depth, K, T, xy, P)
        if b is not None and boxes is not None:
            o = obb_pose(boxes, K, T, b["top_z"], (b["x"], b["y"]))
            if o is not None and _size_ok(o):    # 박스가 블록 크기일 때만 중심·각도를 박스로 (높이는 깊이 그대로)
                r["depth_xy"] = [round(b["x"], 2), round(b["y"], 2), round(b["angle"], 2)]
                b = dict(b, **{k2: o[k2] for k2 in ("x", "y", "angle", "length", "width")}, xy_from="obb", obb_conf=o["conf"])
        r["xy_from"] = (b or {}).get("xy_from", "depth")
        ref = plates[k] if plates[k] is not None else (live if live is not None else base_z)   # 적재판 기준 높이
        r["plate_z"] = ref
        if b is None:
            r.update(count=0, layers=0.0, ok=plates[k] is not None,
                     why="" if plates[k] is not None else "블록도 적재판도 안 보임")
            out.append(r)
            continue
        if b["top_z"] - ref < 0.5 * block_h:
            # 윗면이 적재판에서 반 층도 안 높으면 빈 칸 (12-23 chan). 밝기 기준을 낮춰 다시 재면 적재판이 잡힐 수 있어 필요함
            r.update(count=0, layers=round((b["top_z"] - ref) / block_h, 3), ok=True, top_z=b["top_z"])
            out.append(r)
            continue
        r.update({k2: b[k2] for k2 in ("x", "y", "top_z", "angle", "length", "width")})
        layers = (b["top_z"] - ref) / block_h
        cnt = max(int(round(layers)), 0)
        r.update(layers=round(layers, 3), count=cnt)
        why = []
        if not (BLOCK_LEN[0] <= b["length"] <= BLOCK_LEN[1] and BLOCK_WID[0] <= b["width"] <= BLOCK_WID[1]):
            why.append(f"크기 {b['length']:.1f}x{b['width']:.1f} mm")
        if abs(b["top_z"] - (ref + block_h * cnt)) > TOP_TOL_MM:
            why.append(f"윗면 Z {b['top_z']:.1f} 가 {cnt}층 높이와 {b['top_z'] - ref - block_h * cnt:+.1f} mm")
        if abs(layers - cnt) > MAX_FRAC:
            why.append(f"층 {layers:.2f}")
        if cnt < 0 or (max_stack is not None and cnt > max_stack):
            why.append(f"{cnt}개 > 최대 {max_stack}")
        if b["top_z"] > RACK_TOP_MAX:
            why.append(f"더미 윗면 Z {b['top_z']:.0f} 가 너무 높음 (로봇 손이 지나가다 부딪힘, 최대 {RACK_TOP_MAX:.0f})")
        r["defect"] = None              # 12-23: 불량 판정은 YOLO/RGB 모듈 (포설 때). 여기선 개수만
        r["ok"] = not why
        r["why"] = ", ".join(why)
        if r["ok"]:
            r["pick"] = [b["x"] + PICK_DX, b["y"], b["top_z"], b["angle"]]
        out.append(r)
    return out, info


# ------------------------------------------------------------------ 기준 파일
def load_calib(path=CALIB_PATH):
    try:
        with open(path) as f:
            c = json.load(f)
        if c.get("slots") and c.get("capture"):
            return c
    except (OSError, ValueError):
        pass
    return None


def save_calib(c, path=CALIB_PATH):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(c, f, ensure_ascii=False, indent=1)
    os.replace(tmp, path)


def save_images(color, depth, meta, tag="stock"):
    """학습 데이터: 컬러 jpg + 깊이 png(16 bit mm) + 메타 json. 실패해도 작업은 계속."""
    try:
        import cv2
        os.makedirs(IMAGE_DIR, exist_ok=True)
        base = os.path.join(IMAGE_DIR, time.strftime("%Y%m%d_%H%M%S") + f"_{tag}")
        if color is not None:
            cv2.imwrite(base + "_color.jpg", color)
        if depth is not None:
            cv2.imwrite(base + "_depth.png", np.clip(depth, 0, 65535).astype(np.uint16))
        with open(base + "_meta.json", "w") as f:
            json.dump(meta, f, ensure_ascii=False, indent=1, default=float)
        return base
    except Exception:
        return None


# ------------------------------------------------------------------ 카메라 수신
DEPTH_TOPICS = ["/camera/camera/aligned_depth_to_color/image_raw", "/camera/aligned_depth_to_color/image_raw"]
COLOR_TOPICS = ["/camera/camera/color/image_raw", "/camera/color/image_raw"]
INFO_TOPICS = ["/camera/camera/color/camera_info", "/camera/color/camera_info"]


def _img_to_np(msg):
    if msg.encoding in ("16UC1", "mono16"):
        a = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]
        return a.copy()
    if msg.encoding in ("rgb8", "bgr8"):
        a = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        a = a.reshape(msg.height, msg.width, 3)
        return a[:, :, ::-1].copy() if msg.encoding == "rgb8" else a.copy()     # 저장은 BGR
    return None


class DepthGrabber:
    """자기 노드·executor 스레드로 깊이·컬러·내부 파라미터를 받음 (작업 노드의 DSR 노드와 섞이지 않게)."""

    def __init__(self, name="stock_depth_cam"):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image
        self.node = rclpy.create_node(name)
        self.lock = threading.Lock()
        self.depth, self.color, self.K, self.n_depth = [], None, None, 0
        for t in DEPTH_TOPICS:
            self.node.create_subscription(Image, t, self._on_depth, qos_profile_sensor_data)
        for t in COLOR_TOPICS:
            self.node.create_subscription(Image, t, self._on_color, qos_profile_sensor_data)
        for t in INFO_TOPICS:
            self.node.create_subscription(CameraInfo, t, self._on_info, 10)
        self.exe = SingleThreadedExecutor()
        self.exe.add_node(self.node)
        self._run = True
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        while self._run and self.node.context.ok():
            try:
                self.exe.spin_once(timeout_sec=0.1)
            except Exception:
                if not self.node.context.ok():
                    break

    def _on_depth(self, m):
        a = _img_to_np(m)
        if a is not None:
            with self.lock:
                self.depth.append(a)
                self.depth = self.depth[-10:]
                self.n_depth += 1

    def _on_color(self, m):
        a = _img_to_np(m)
        if a is not None:
            with self.lock:
                self.color = a

    def _on_info(self, m):
        self.K = (m.k[0], m.k[4], m.k[2], m.k[5])

    def alive(self, timeout=2.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.K is not None and self.n_depth > 0:
                return True
            time.sleep(0.05)
        return False

    def grab(self, n=5, timeout=3.0):
        """지금부터 새로 들어온 깊이 n 장 (로봇이 멈춘 뒤 부를 것). 반환 (frames, color, K) 또는 None."""
        with self.lock:
            start = self.n_depth
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self.lock:
                got = self.n_depth - start
                if got >= n:
                    return list(self.depth[-n:]), (None if self.color is None else self.color.copy()), self.K
            time.sleep(0.02)
        return None

    def close(self):
        self._run = False
        self.thread.join(timeout=1.0)
        try:
            self.exe.shutdown(timeout_sec=0.5)
            self.node.destroy_node()
        except Exception:
            pass


class DepthStock:
    """작업 노드에서 쓰는 묶음: 기준 파일 + 카메라. ready() 가 False 면 깊이로 셀 수 없음 (작업 노드가 처리)."""

    def __init__(self, log, block_h, max_stack):
        self.log, self.block_h, self.max_stack = log, block_h, max_stack
        self.calib = load_calib()
        self.cam = None
        self.T_tc = None
        if self.calib is None:          # 12-23 chan: 기준 파일 없으면 rack-vision 방식 (hand-eye + 적재판 높이 실측)
            try:
                self.T_tc = load_handeye()
            except Exception as e:
                log.warn(f"[재고 깊이] 기준 파일도 hand-eye 도 없음 ({e}) → 깊이로 못 셈")
                return
            log.info(f"[재고 깊이] 기준 파일 없음 → 적재판 높이 실측 방식 (hand-eye: "
                     f"{'작업 시작 때 다시 맞춘 값' if os.path.exists(LIVE_HANDEYE) else '패키지 값'})")
        try:
            self.cam = DepthGrabber()
        except Exception as e:
            log.warn(f"[재고 깊이] 카메라 수신 시작 실패: {e} → 깊이로 못 셈")

    def ready(self):
        if (self.calib is None and self.T_tc is None) or self.cam is None:
            return False
        if not self.cam.alive(2.0):
            self.log.warn("[재고 깊이] D435 깊이·camera_info 가 안 들어옴 (realsense 켜졌는지) → 깊이로 못 셈")
            return False
        return True

    def capture_pose(self):
        if self.calib is None:
            return dict(zip(("x", "y", "z", "rx", "ry", "rz"), RACK_CAPTURE))
        return self.calib["capture"]

    def measure(self, tag="stock", tcp=None):
        """반환 list[dict] (칸마다) 또는 None. tcp: 찍을 때 TCP posx (적재판 실측 방식에 필요, 없으면 촬영 자세)."""
        g = self.cam.grab(8, timeout=4.0)               # 12-23 chan: rack-vision.md "8장 이상 중앙값"
        if g is None:
            self.log.warn("[재고 깊이] 깊이 8장을 4 s 안에 못 받음 → 깊이로 못 셈")
            return None
        frames, color, K = g
        t0 = time.time()
        if self.calib is None:
            res, info = measure_rack(frames, color, K, tcp or RACK_CAPTURE, self.T_tc, self.block_h, self.max_stack)
            dt = (time.time() - t0) * 1000
            save_images(color, frames[-1], {"results": res, "info": info, "tcp": tcp or RACK_CAPTURE, "K": K,
                                            "calc_ms": dt}, tag)
            if info["handeye_warn"]:
                self.log.warn("[재고 깊이] " + info["handeye_warn"])
            for r in res:
                self.log.info(f"[재고 깊이] {r['slot']}번 칸: {r['count']}개"
                              + (f" (층 {r['layers']:.2f}, 적재판 Z {r['plate_z']:.1f})" if r["layers"] is not None else "")
                              + ("" if r["ok"] else f" → 재확인: {r['why']}"))
            self.log.info(f"[재고 깊이] 계산 {dt:.1f} ms")
            return res
        res, depth = measure_all(frames, K, self.calib, self.block_h, self.max_stack)
        dt = (time.time() - t0) * 1000
        save_images(color, depth, {"results": res, "calib": self.calib, "K": K, "calc_ms": dt}, tag)
        for i, r in enumerate(res):
            self.log.info(f"[재고 깊이] {i + 1}번 칸: " + (
                f"{r['count']}개 (층 {r['layers']:.2f}, 기울기 {r['tilt']:.1f}°, 평면 {r['inlier'] * 100:.0f}%)"
                if r["layers"] is not None else "-") + ("" if r["ok"] else f" → 재확인: {r['why']}"))
        self.log.info(f"[재고 깊이] 계산 {dt:.1f} ms")
        return res


# ------------------------------------------------------------------ 기준 찍기 (실물에서 한 번)
def calib_main(args=None):
    """적재대 4칸 가운데 위로 카메라를 보내 깊이를 찍고, 알려 준 개수로 칸별 바닥판 깊이를 저장."""
    import rclpy
    import DR_init
    rclpy.init(args=args)
    node0 = rclpy.create_node("stock_depth_calib_param")
    p = lambda n, v: node0.declare_parameter(n, v).value  # noqa: E731
    counts = list(p("counts", [6, 6, 6, 6]))
    slots = [tuple(xy) for xy in zip(p("slot_x", [280.01, 280.01, 229.01, 229.01]),
                                      p("slot_y", [152.38, 40.01, 152.38, 40.01]))]
    base_z = float(p("rack_base_z", RACK_BASE_Z))          # 12-23 chan: 카메라로 잰 적재판 Z (51.61 - 90 = TCP 접촉 높이는 안 씀)
    block_h, max_stack = float(p("block_h", 15.0)), int(p("max_stack", 6))
    cap = list(p("capture", RACK_CAPTURE))               # 12-23 chan: rack-vision.md 네 칸이 다 보이는 TCP
    radius = float(p("roi_px", 18.0))
    move = bool(p("move", True))
    node0.destroy_node()
    log = rclpy.logging.get_logger("stock_depth_calib")

    T_tc = load_handeye()
    DR_init.__dsr__id, DR_init.__dsr__model = "dsr01", "m0609"
    dnode = rclpy.create_node("stock_depth_calib", namespace="dsr01")
    DR_init.__dsr__node = dnode
    from DSR_ROBOT2 import DR_BASE, DR_MV_MOD_ABS, get_current_posx, movel, set_tcp
    from DR_common2 import posx
    set_tcp("GripperDA_v1")
    cam = DepthGrabber("stock_depth_calib_cam")
    try:
        if not cam.alive(5.0):
            log.error("D435 깊이·camera_info 가 안 들어옴. realsense 를 켜고 다시 (bringup_camera 또는 realsense2_camera_node)")
            return
        if move:
            log.info(f"촬영 자세로: TCP {['%.2f' % v for v in cap]}")
            movel(posx(*cap), vel=60, acc=60, ref=DR_BASE, mod=DR_MV_MOD_ABS)
        time.sleep(0.5)
        tcp = list(get_current_posx(ref=DR_BASE)[0])
        g = cam.grab(10, timeout=5.0)
        if g is None:
            log.error("깊이를 못 받음")
            return
        frames, color, K = g
        depth = median_depth(frames)
        out = []
        for i, ((x, y), n) in enumerate(zip(slots, counts)):
            top_z = base_z + n * block_h
            u, v, zc = project((x, y, top_z), tcp, T_tc, K)
            r = measure_slot(depth, K, u, v, radius, 0.0, block_h, 10 ** 6)
            if r["top_depth"] is None:
                log.error(f"{i + 1}번 칸: 화면 ({u:.0f}, {v:.0f}) 에서 깊이를 못 잼 ({r['why']}). 촬영 자세·roi_px 확인")
                return
            base = r["top_depth"] + n * block_h
            out.append({"u": float(u), "v": float(v), "r": radius, "base_depth": float(base),
                        "calib_depth": float(r["top_depth"])})
            log.info(f"{i + 1}번 칸: 화면 ({u:.0f}, {v:.0f}), 윗면 깊이 {r['top_depth']:.1f} mm (hand-eye 예상 {zc:.1f}), "
                     f"{n}개 → 바닥판 깊이 {base:.1f} mm, 기울기 {r['tilt']:.1f}°")
        c = {"capture": {"x": tcp[0], "y": tcp[1], "z": tcp[2], "rx": tcp[3], "ry": tcp[4], "rz": tcp[5]},
             "slots": out, "block_h": block_h, "max_stack": max_stack, "counts_at_calib": counts, "K": K,
             "created": time.strftime("%Y-%m-%d %H:%M:%S")}
        save_calib(c)
        save_images(color, depth, c, "calib")
        log.info(f"저장: {CALIB_PATH}. 컬러 사진: {IMAGE_DIR} (칸 위치가 맞는지 확인)")
    finally:
        cam.close()
        dnode.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
