"""불량 버리는 판(연보라 테이프)에서 빈 자리 찾기 (2026-12-24 chan).

사용자: "철판 마스킹해서 두는 건 어떰? opencv 써서" → 은색 구멍판을 연보라 테이프로 덮음.
  1) 컬러에서 연보라(HSV)만 남김 → 가장 큰 덩어리 = 판 (도로 위 연보라 종이 텐트는 크기·평면으로 거름)
  2) 그 픽셀들의 깊이 → BASE 좌표. 판 높이(중앙값) ±PLANE_TOL 안만 남김
     (테이프 밑 구멍이 꺼져 보이는 곳, 이미 버린 블록(15 mm 위)이 가린 곳은 저절로 빠짐)
  3) BASE 1 mm 격자에 칠하고 블록 크기 + 여유로 erode → 블록을 통째로 올려도 되는 중심 후보
  4) 후보 중 로봇에 가장 가까운(X 가 작은) 곳. 없으면 None (판이 참 → 작업자에게 비워 달라고)
블록은 긴 변이 BASE X 로 놓는다고 봄 (block_place_stock 의 RZ_PICK 자세).
"""
import numpy as np

from paving_stock.stock_depth import points_in_base

HSV_LO, HSV_HI = (108, 30, 100), (140, 120, 255)  # 연보라 (OpenCV H 0~180). 2026-12-24 실제 판: H 109~113, S 75~100, V 144~175 (전 118~165 로는 못 찾음)
PLANE_TOL = 2.5             # [mm] 판 높이에서 이만큼 안이어야 판 윗면
MIN_SIDE, MAX_SIDE = 90.0, 260.0   # [mm] 판으로 볼 덩어리 크기 (긴 변). 종이 텐트는 이보다 작음
BLOCK_L, BLOCK_W = 75.0, 24.0
MARGIN = 6.0                # [mm] 블록 둘레 여유 (판 끝·다른 블록과)


def purple_mask(bgr):
    import cv2
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv, HSV_LO, HSV_HI)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    return cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8)) > 0


def find_spot(bgr, depth, K, T, area=None, angle=0.0):
    """빈 자리 → {"x", "y", "z"(판 윗면), "free"(남은 후보 칸 수), "plate"(x0, x1, y0, y1)} 또는 None + 이유.
    K = (fx, fy, cx, cy), T = BASE→카메라, area = (x0, x1, y0, y1) BASE 범위로 덩어리를 거를 때 (없으면 크기로만).
    angle: 블록 긴 변의 BASE 각 (0 = X). 반환 (spot | None, why)."""
    import cv2
    m = purple_mask(bgr) & (np.asarray(depth) > 0)
    n, lab, st, _ = cv2.connectedComponentsWithStats(m.astype(np.uint8))
    P = points_in_base(np.asarray(depth, np.float32), K, T)
    best = None
    for k in range(1, n):
        if st[k, 4] < 400:
            continue
        pts = P[lab == k]
        z0 = float(np.median(pts[:, 2]))
        pts = pts[abs(pts[:, 2] - z0) < PLANE_TOL]
        if len(pts) < 300:
            continue
        x0, y0 = pts[:, :2].min(0)
        x1, y1 = pts[:, :2].max(0)
        side = max(x1 - x0, y1 - y0)
        if not MIN_SIDE <= side <= MAX_SIDE:
            continue
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        if area and not (area[0] <= cx <= area[1] and area[2] <= cy <= area[3]):
            continue
        if best is None or len(pts) > len(best[0]):
            best = (pts, z0)
    if best is None:
        return None, "연보라 판을 못 찾음"
    pts, z0 = best
    x0, y0 = np.floor(pts[:, :2].min(0)) - 2
    x1, y1 = np.ceil(pts[:, :2].max(0)) + 2
    W, H = int(x1 - x0) + 1, int(y1 - y0) + 1
    grid = np.zeros((H, W), np.uint8)
    ix, iy = (pts[:, 0] - x0).astype(int), (pts[:, 1] - y0).astype(int)
    grid[iy, ix] = 1
    grid = cv2.morphologyEx(grid, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))      # 깊이 점 사이 빈틈 메움
    L, Wd = int(BLOCK_L + 2 * MARGIN), int(BLOCK_W + 2 * MARGIN)
    ker = np.zeros((L + 2, L + 2), np.uint8)                                        # 블록 발자국 (돌린 직사각형)
    box = cv2.boxPoints(((L / 2 + 1, L / 2 + 1), (L, Wd), angle))
    cv2.fillConvexPoly(ker, np.round(box).astype(np.int32), 1)
    ok = cv2.erode(grid, ker, anchor=(L // 2 + 1, L // 2 + 1))
    free = int(ok.sum())
    plate = (float(x0), float(x1), float(y0), float(y1))
    if not free:
        return None, "판에 빈 자리 없음 (비워야 함)"
    yy, xx = np.nonzero(ok)
    j = int(np.lexsort((yy, xx))[0])                                                # X 가 가장 작은(로봇 쪽) 곳
    return {"x": float(x0 + xx[j]), "y": float(y0 + yy[j]), "z": z0, "free": free, "plate": plate}, ""
