"""stack_count (맵 없이 기둥 찾기) 시험 — 합성 깊이 (2026-12-23 chan)."""
import math
import time

import numpy as np

from paving_stock import stack_count as C

K = (615.0, 615.0, 320.0, 240.0)
W, H = 640, 480


def cam_pose(height=480.0, tilt=5.0, yaw=20.0):
    """BASE 에서 아래를 보는 카메라 (조금 기울이고 돌림). 바닥 z=0."""
    def R_axis(ax, deg):
        t = math.radians(deg); c, s = math.cos(t), math.sin(t)
        return {"x": np.array([[1, 0, 0], [0, c, -s], [0, s, c]]), "z": np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])}[ax]
    R = R_axis("z", yaw) @ R_axis("x", 180 + tilt)
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = [0, 0, height]
    return T


def render(T, boxes, noise=0.7, holes=0.03, seed=0):
    """boxes: [(x0, x1, y0, y1, z_top)] BASE 축 정렬 상자 (윗면만 + 옆면). 바닥 z=0."""
    rng = np.random.default_rng(seed)
    R, o = T[:3, :3], T[:3, 3]
    us, vs = np.meshgrid(np.arange(W), np.arange(H))
    dc = np.stack([(us - K[2]) / K[0], (vs - K[3]) / K[1], np.ones_like(us, float)], -1)
    dw = dc @ R.T
    best = (0 - o[2]) / dw[..., 2]                         # 바닥
    for x0, x1, y0, y1, zt in boxes:
        t = (zt - o[2]) / dw[..., 2]                       # 윗면
        p = o + dw * t[..., None]
        hit = (p[..., 0] >= x0) & (p[..., 0] <= x1) & (p[..., 1] >= y0) & (p[..., 1] <= y1) & (t < best)
        best = np.where(hit, t, best)
        for ax, val, lo in ((0, x0, (1, y0, y1)), (0, x1, (1, y0, y1)), (1, y0, (0, x0, x1)), (1, y1, (0, x0, x1))):
            t = (val - o[ax]) / dw[..., ax]                # 옆면
            p = o + dw * t[..., None]
            j, a, b = lo
            hit = (p[..., j] >= a) & (p[..., j] <= b) & (p[..., 2] >= 0) & (p[..., 2] <= zt) & (t > 0) & (t < best)
            best = np.where(hit, t, best)
    z = best * dc[..., 2]
    frames = []
    for k in range(3):
        f = z + rng.normal(0, noise, z.shape)
        f[rng.random(z.shape) < holes] = 0
        frames.append(np.clip(f, 0, 65535).astype(np.uint16))
    return frames


PLATE = 20.0
SCENE = [  # (가운데 x, y, 개수, 받침판 위?)
    (-60, -40, 6, True), (40, -40, 3, True), (-60, 50, 1, True), (40, 50, 4, True), (160, 80, 2, False)]


def scene_boxes():
    b = [(-120, 100, -100, 110, PLATE)]                    # 받침판 (넓은 판)
    for x, y, n, on in SCENE:
        z0 = PLATE if on else 0.0
        b.append((x - 37.5, x + 37.5, y - 25, y + 25, z0 + n * 15.0))
    return b


def test_finds_stacks_and_counts():
    T = cam_pose()
    stacks, info = C.count_stacks(render(T, scene_boxes()), K, T, max_stack=6)
    got = {}
    for r in stacks:
        if r["count"] and r["top_base"]:
            got[(round(r["top_base"][0] / 10), round(r["top_base"][1] / 10))] = r
    for x, y, n, on in SCENE:
        m = [r for r in stacks if r["top_base"] and abs(r["top_base"][0] - x) < 12 and abs(r["top_base"][1] - y) < 12]
        assert m, (x, y, n, [(r["top_base"], r["count"]) for r in stacks])
        assert m[0]["count"] == n and m[0]["ok"], (x, y, n, m[0])
        assert abs(m[0]["top_base"][2] - ((PLATE if on else 0) + 15 * n)) < 3


def test_plate_not_counted_as_stack():
    T = cam_pose()
    stacks, _ = C.count_stacks(render(T, scene_boxes()), K, T)
    assert all(max(r["size_mm"]) < 150 for r in stacks), [r["size_mm"] for r in stacks]


def test_ambiguous_height_flagged():
    T = cam_pose(tilt=0, yaw=0)
    frames = render(T, [(-37.5, 37.5, -25, 25, 3 * 15 + 7.0)])
    stacks, _ = C.count_stacks(frames, K, T)
    assert len(stacks) == 1 and not stacks[0]["ok"] and "층" in stacks[0]["why"]


def test_speed():
    import cv2  # noqa: F401  (첫 import 0.6 s 는 빼고 잼)
    T = cam_pose()
    frames = render(T, scene_boxes())
    t0 = time.time()
    C.count_stacks(frames, K, T)
    assert time.time() - t0 < 0.6
