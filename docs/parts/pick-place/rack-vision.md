# 적재대 비전: 블록 위치, 바닥 높이, 카메라 보정

[문서 목록](../../README.md) · [jhk 변경 기록](../../branches/jhk.md) · [작업 기록](../../branches/jhk-log.md) · [적재대 검사 코드](../../../ws_cobot2/src/paving_vision/README.md)

적재대에서 블록을 집기 전에 쓰는 계산 세 가지를 정리했습니다. 갯수는 `CHAN`의 [`stock_depth.py`](../../../ws_cobot2/src/paving_stock/paving_stock/stock_depth.py)로 셉니다.

| 순서 | 하는 일 | 결과 |
| --- | --- | --- |
| 1 | 카메라 보정값 구하기 | TCP에서 카메라까지의 변환 `T_gripper2camera.npy` |
| 2 | 적재대 바닥 높이 구하기 | BASE Z **11.0 mm** |
| 3 | 맨 위 블록 위치 찾기 | X, Y, 윗면 Z, 각도, 빨간색 비율 |

> **값은 2026-12-23 상태에서만 맞습니다.** 카메라를 건드리면 1번과 2번을, 적재대를 옮기면 2번과 칸 좌표를 다시 구하세요. TCP 길이는 [228 mm](../system/tcp-228.md) 기준입니다.

## 공통 준비

- **단위:** 길이 mm, 각도 deg. 로봇 자세는 두산 posx(ZYZ)입니다.
- **깊이 영상:** 컬러에 맞춘 깊이(`aligned_depth_to_color`), 0은 값 없음. 8장 이상 찍어 중앙값을 쓰면 안정적입니다.
- **촬영 자세:** 로봇이 완전히 멈춘 상태. 적재대는 TCP `[320, 15, 275, 131.15, 179.97, 131.66]`에서 네 칸이 모두 보입니다.

```python
import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def posx_to_matrix(p):
    """두산 posx -> 4x4 (BASE->TCP)."""
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler("ZYZ", p[3:6], degrees=True).as_matrix()
    T[:3, 3] = p[:3]
    return T


def on_plane(uv, K, T, z):
    """픽셀 시선이 BASE 수평면 Z=z 와 만나는 점. T = BASE->카메라."""
    d = T[:3, :3] @ np.array([(uv[0] - K[0, 2]) / K[0, 0], (uv[1] - K[1, 2]) / K[1, 1], 1.0])
    return T[:3, 3] + d * (z - T[2, 3]) / d[2]


def points_in_base(depth, K, T):
    """깊이 영상 전체 -> BASE 좌표 (H, W, 3)."""
    v, u = np.mgrid[0:depth.shape[0], 0:depth.shape[1]]
    ray = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(u.shape)], -1)
    return (ray @ T[:3, :3].T) * depth[..., None] + T[:3, 3]
```

카메라 위치는 항상 `T = posx_to_matrix(posx) @ T_gripper2camera`로 구합니다.

## 1. 카메라 보정값

### 현재 값

[`ws_cobot2/src/paving_vision/config/T_gripper2camera.npy`](../../../ws_cobot2/src/paving_vision/config/T_gripper2camera.npy)

```text
[[-0.99955  0.02999 -0.00141   31.165]
 [-0.03000 -0.99951  0.00927   78.485]
 [-0.00113  0.00931  0.99996 -206.821]
 [ 0        0        0          1    ]]
```

카메라를 다시 단 뒤, 움직이지 않는 벽도 그리퍼를 90° 돌리면 약 10 mm 다르게 계산됐습니다. 이전 보정값에서 카메라가 **0.35°, -0.93°, 0.13°** 돌아간 것으로 계산돼 고쳤습니다. `paving_stock/config`의 파일은 `CHAN`의 원본이며 이 값과 다릅니다.

### 구하는 방법

자세가 다른 사진에서 같은 점을 찾아, 모든 사진에서 그 점의 BASE 좌표가 같아지도록 카메라 방향을 맞춥니다.

1. 맵이 보이는 곳에서 사진을 5장쯤 찍습니다. **그리퍼를 90° 가까이 돌린 사진**과 위치를 옮긴 사진이 꼭 필요합니다.
2. 찍는 동안 맵을 움직이지 않습니다.
3. 아래 함수에 넣습니다. 높이 방향 이동은 이 방법으로 정하기 어려워 이전 값을 그대로 둡니다.

```python
def match_points(a, b, T_g2c, area):
    """두 사진에서 같은 점을 찾아 카메라 좌표로 반환. 사진 = {"gray", "depth", "K", "posx"}.
    area = (x0, x1, z0, z1): 움직이지 않는 맵만 쓰기 위한 BASE 범위."""
    sift = cv2.SIFT_create(6000, contrastThreshold=0.02)
    (ka, da), (kb, db) = (sift.detectAndCompute(s["gray"], None) for s in (a, b))
    good = [m for m, n in cv2.BFMatcher().knnMatch(da, db, k=2) if m.distance < 0.7 * n.distance]
    if len(good) < 15:
        return None

    def cam(s, pts):
        K, out = s["K"], []
        for u, v in pts:
            w = s["depth"][max(0, int(v) - 3):int(v) + 4, max(0, int(u) - 3):int(u) + 4]
            z = float(np.median(w[w > 0])) if (w > 0).any() else 0.0
            out.append([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z])
        return np.array(out)

    ca = cam(a, [ka[m.queryIdx].pt for m in good])
    cb = cam(b, [kb[m.trainIdx].pt for m in good])
    wa, wb = ((posx_to_matrix(s["posx"]) @ T_g2c @ np.c_[c, np.ones(len(c))].T)[:3].T
              for s, c in ((a, ca), (b, cb)))
    x0, x1, z0, z1 = area
    ok = ((ca[:, 2] > 0) & (cb[:, 2] > 0) & (np.linalg.norm(wa - wb, axis=1) < 30)
          & (wa[:, 0] > x0) & (wa[:, 0] < x1) & (wa[:, 2] > z0) & (wa[:, 2] < z1))
    if ok.sum() < 10:
        return None
    diff = (wa - wb)[ok]
    keep = np.nonzero(ok)[0][np.linalg.norm(diff - np.median(diff, 0), axis=1) < 4]   # 잘못 짝지은 점 제거
    return (ca[keep], cb[keep]) if len(keep) >= 10 else None


def refine_hand_eye(shots, T_g2c, area=(340, 700, 0, 45)):
    """반환 (새 보정값, 사진 쌍마다 남은 어긋남 [mm])."""
    pairs = []
    for i in range(len(shots)):
        for j in range(i + 1, len(shots)):
            m = match_points(shots[i], shots[j], T_g2c, area)
            if m:
                pairs.append((posx_to_matrix(shots[i]["posx"]), posx_to_matrix(shots[j]["posx"]), *m))
    if not pairs:
        raise RuntimeError("짝지은 점이 부족함")

    def corrected(q):                       # q = X, Y 이동 [mm], 회전 3개 [0.01 rad]
        E = np.eye(4)
        E[:3, :3] = Rotation.from_rotvec(np.array(q[2:]) * 0.01).as_matrix()
        E[:2, 3] = q[:2]
        return T_g2c @ E

    def gaps(q):
        X = corrected(q)
        return [((A @ X @ np.c_[ca, np.ones(len(ca))].T) - (B @ X @ np.c_[cb, np.ones(len(cb))].T))[:3].T
                for A, B, ca, cb in pairs]

    fit = least_squares(lambda q: np.concatenate([(g * np.sqrt(100 / len(g))).ravel() / 2 for g in gaps(q)]),
                        np.zeros(5), loss="soft_l1")
    return corrected(fit.x), [float(np.linalg.norm(np.median(g, 0))) for g in gaps(fit.x)]
```

### 확인 결과

| 확인한 것 | 고치기 전 | 고친 뒤 |
| --- | ---: | ---: |
| 사진 쌍 사이의 어긋남 | 최대 약 11 mm | 1 mm 미만 |
| 1번 칸 같은 블록의 위치 차이 (그리퍼 90° 회전) | 약 8 mm | 약 1 mm |
| 블록을 놓은 뒤 카메라로 잰 오차 (1회) | - | X 0.0, Y -1.7 mm |

남은 어긋남이 1~2 mm를 넘으면 저장하지 말고 다시 찍으세요. 사진끼리 서로 맞는지 보는 값이라, 실제 블록 한 개를 놓아 확인하는 것이 확실합니다.

## 2. 적재대 바닥 높이

**현재 값은 BASE Z 11.0 mm**입니다. `block_locator`의 `rack_base_z` 기본값도 같습니다.

층수를 아는 더미의 윗면 높이에서 `층수 × 15 mm`를 뺍니다. 검은 바닥은 깊이가 잘 안 나올 수 있어 나무 블록 윗면을 씁니다.

```python
def rack_base_z(tops, counts, layer=15.0):
    """tops: 칸마다 맨 위 블록의 윗면 Z, counts: 손으로 센 층수."""
    base = np.asarray(tops, float) - np.asarray(counts) * layer
    if np.ptp(base) > 4:
        raise ValueError(f"칸마다 바닥 높이가 너무 다름: {base.round(1)}")
    return float(np.median(base))
```

| 칸 | 윗면 Z | 층수 | 계산한 바닥 Z |
| --- | ---: | ---: | ---: |
| 1 | 41.8 | 2 | 11.8 |
| 2 | 41.2 | 2 | 11.2 |
| 3 | 86.3 | 5 | 11.3 |
| 4 | 56.2 | 3 | 11.2 |

- 1차 값 `-38.39`는 TCP로 닿은 높이라서 카메라 계산에 쓰면 안 됩니다. 빈 칸을 3층으로 잘못 센 원인이었습니다.
- 높이가 7 mm쯤 틀리면 갯수가 하나 달라질 수 있습니다.

## 3. 맨 위 블록 위치

칸 근처에서 가장 높은 면만 떼어, 그 외곽선에 기울어진 사각형을 맞춥니다. 학습 모델은 쓰지 않습니다.

```python
SLOTS = {1: (280.01, 152.38), 2: (280.01, 40.01), 3: (229.01, 152.38), 4: (229.01, 40.01)}   # BASE X, Y


def find_top_block(bgr, depth, K, T, slot_xy):
    """칸 하나의 맨 위 블록. 못 찾으면 None. T = BASE->카메라."""
    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
    P = points_in_base(depth, K, T)
    near = (depth > 0) & (abs(P[..., 0] - slot_xy[0]) < 26) & (abs(P[..., 1] - slot_xy[1]) < 52)
    z = P[..., 2][near]
    z = z[z < 130]
    if len(z) < 200:
        return None
    top = np.percentile(z, 97)
    top = float(np.median(z[abs(z - top) < 5]))                                  # 윗면 높이
    m = (near & (abs(P[..., 2] - top) < 6) & ((lab[..., 0] > 90) | (lab[..., 1] > 145))).astype(np.uint8)   # 윗면이면서 검은 바닥이 아닌 곳 (빨간 띠는 어두워도 포함)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((7, 7)))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((9, 9)))
    contours = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    if not contours:
        return None
    box = cv2.boxPoints(cv2.minAreaRect(max(contours, key=cv2.contourArea)))
    q = np.array([on_plane(p, K, T, top)[:2] for p in box])
    a, b = q[1] - q[0], q[2] - q[1]
    if np.linalg.norm(a) < np.linalg.norm(b):
        a, b = b, a
    x, y = q.mean(0)
    return {"x": float(x), "y": float(y), "top_z": top,
            "angle": float(np.degrees(np.arctan2(a[1], a[0])) % 180),            # 긴 변과 BASE X 사이 각
            "length": float(np.linalg.norm(a)), "width": float(np.linalg.norm(b)),
            "red": float((lab[..., 1][m > 0] > 145).mean())}                     # 0.15 초과면 불량
```

### 쓸 때 확인할 것

- **크기:** 길이 70~79, 폭 22~28.5 mm를 벗어나면 집지 않습니다.
- **높이:** 윗면 Z가 `11 + 15 × 갯수`에서 6 mm 넘게 벗어나면 집지 않습니다.
- **갯수:** 칸 중앙이 아니라 여기서 찾은 `x, y`에서 `stock_depth`로 잽니다. 더미가 4~5 mm 밀려 있을 때 판정이 보류되는 일이 크게 줄었습니다.
- **집는 위치:** 시험에서는 X에 `-1.7 mm`를 더했습니다. 첫 블록을 놓고 잰 오차 한 번에서 얻은 값입니다.
- **실제로 잡았는지:** 그리퍼 폭으로 따로 확인합니다.

## 아직 남은 것

- 블록 중심에서 갯수를 세는 방식은 아직 `/paving/inspect_rack` 서비스에 넣지 않았습니다. 서비스는 칸 중앙을 씁니다.
- 바닥 높이는 카메라로만 쟀습니다. 접촉으로 확인하지 않았습니다.
- 조명이 다를 때와 적재대가 옮겨졌을 때는 확인하지 않았습니다.
