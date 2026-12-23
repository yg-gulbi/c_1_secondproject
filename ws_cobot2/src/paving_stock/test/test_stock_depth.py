"""stock_depth 알고리즘 시험 (가짜 깊이 영상, 2026-12-23 chan). 카메라를 촬영 자세에 두고 적재대를 광선 추적으로 그림."""
import os
import time

import numpy as np

from paving_stock import stock_depth as S

HERE = os.path.dirname(os.path.abspath(__file__))
T_TC = np.load(os.path.join(HERE, "..", "config", "T_gripper2camera.npy"))
SLOTS = [(280.01, 152.38), (280.01, 40.01), (229.01, 152.38), (229.01, 40.01)]
TOP_FULL, BLOCK_H, MAX = 51.61, 15.0, 6
BASE_Z = TOP_FULL - MAX * BLOCK_H
K = (615.0, 615.0, 320.0, 240.0)
W, H = 640, 480
ORI = [131.15, 179.97, -138.34]
HALF = (20.0, 18.0)                 # 칸 윗면 반폭 (x, y) [mm]


def render(tcp, counts, tilt_slot=None, tilt_deg=0.0, extra_mm=None, noise=0.6, holes=0.05, seed=0):
    rng = np.random.default_rng(seed)
    T = S.posx_to_T(tcp) @ T_TC
    R, o = T[:3, :3], T[:3, 3]
    us, vs = np.meshgrid(np.arange(W), np.arange(H))
    d = np.stack([(us - K[2]) / K[0], (vs - K[3]) / K[1], np.ones_like(us, float)], -1)
    dw = d @ R.T
    depth = np.full((H, W), np.nan)
    tz = (BASE_Z - 40.0 - o[2]) / dw[..., 2]               # 적재대 밖 = 더 낮은 바닥
    depth = tz
    for i, ((x, y), n) in enumerate(zip(SLOTS, counts)):
        z = BASE_Z + n * BLOCK_H + (extra_mm or {}).get(i, 0.0)
        t = (z - o[2]) / dw[..., 2]
        p = o + dw * t[..., None]
        if tilt_slot == i:                                  # x 방향으로 기운 윗면
            t = (z + np.tan(np.radians(tilt_deg)) * (o[0] - x) - o[2]) / (dw[..., 2] + np.tan(np.radians(tilt_deg)) * dw[..., 0])
            p = o + dw * t[..., None]
        inside = (np.abs(p[..., 0] - x) < HALF[0]) & (np.abs(p[..., 1] - y) < HALF[1]) & (t < depth)
        depth = np.where(inside, t, depth)
    frames = []
    for k in range(5):
        f = depth + rng.normal(0, noise, depth.shape)
        f[rng.random(depth.shape) < holes] = 0
        frames.append(np.clip(f, 0, 65535).astype(np.uint16))
    return frames


def make_calib(tcp, counts):
    frames = render(tcp, counts, seed=1)
    depth = S.median_depth(frames)
    slots = []
    for (x, y), n in zip(SLOTS, counts):
        u, v, _ = S.project((x, y, BASE_Z + n * BLOCK_H), tcp, T_TC, K)
        r = S.measure_slot(depth, K, u, v, 18, 0.0, BLOCK_H, 10 ** 6)
        slots.append({"u": u, "v": v, "r": 18, "base_depth": r["top_depth"] + n * BLOCK_H, "calib_depth": r["top_depth"]})
    return {"capture": tcp, "slots": slots}


def test_capture_pose_centers_camera():
    c = (np.mean([s[0] for s in SLOTS]), np.mean([s[1] for s in SLOTS]))
    tcp = S.capture_tcp(c, 180.99, ORI, T_TC)
    cam = (S.posx_to_T(tcp) @ T_TC)[:3, 3]
    assert abs(cam[0] - c[0]) < 1e-6 and abs(cam[1] - c[1]) < 1e-6
    # 모든 칸이 화면 안, 6층 윗면까지 28 cm 이상
    for x, y in SLOTS:
        u, v, z = S.project((x, y, TOP_FULL), tcp, T_TC, K)
        assert 0 < u < W and 0 < v < H, (u, v)
        assert z > 280, z


def _tcp():
    c = (np.mean([s[0] for s in SLOTS]), np.mean([s[1] for s in SLOTS]))
    return S.capture_tcp(c, 180.99, ORI, T_TC)


def test_counts_after_calibration():
    tcp = _tcp()
    calib = make_calib(tcp, [6, 6, 6, 6])
    for counts in ([6, 5, 3, 0], [1, 2, 4, 6], [0, 0, 0, 1], [1, 1, 1, 1]):
        res, _ = S.measure_all(render(tcp, counts, seed=7), K, calib, BLOCK_H, MAX)
        assert [r["count"] for r in res] == counts, (counts, res)
        assert all(r["ok"] for r in res), res


def test_ambiguous_and_tilt_flagged():
    tcp = _tcp()
    calib = make_calib(tcp, [6, 6, 6, 6])
    res, _ = S.measure_all(render(tcp, [3, 3, 3, 3], extra_mm={1: 7.0}, seed=3), K, calib, BLOCK_H, MAX)
    assert res[0]["ok"] and not res[1]["ok"] and "층" in res[1]["why"]
    res, _ = S.measure_all(render(tcp, [3, 3, 3, 3], tilt_slot=2, tilt_deg=12.0, seed=4), K, calib, BLOCK_H, MAX)
    assert not res[2]["ok"] and "기울기" in res[2]["why"], res[2]


def test_holes_flagged():
    tcp = _tcp()
    calib = make_calib(tcp, [6, 6, 6, 6])
    res, _ = S.measure_all(render(tcp, [2, 2, 2, 2], holes=0.9, seed=5), K, calib, BLOCK_H, MAX)
    assert not any(r["ok"] for r in res)


def test_speed():
    tcp = _tcp()
    calib = make_calib(tcp, [6, 6, 6, 6])
    frames = render(tcp, [6, 5, 3, 0], seed=8)
    t0 = time.time()
    S.measure_all(frames, K, calib, BLOCK_H, MAX)
    assert time.time() - t0 < 0.5
