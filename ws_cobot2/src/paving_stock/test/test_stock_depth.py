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


def _render_rack(tcp, counts, plate=11.0, shift=(0.0, 0.0), seed=0):
    """12-23 chan: rack-vision 방식 시험용. 적재판(Z=plate) 위에 칸마다 75x24 블록 counts 층 (윗면만)."""
    rng = np.random.default_rng(seed)
    T = S.posx_to_T(tcp) @ T_TC
    R, o = T[:3, :3], T[:3, 3]
    us, vs = np.meshgrid(np.arange(W), np.arange(H))
    dw = np.stack([(us - K[2]) / K[0], (vs - K[3]) / K[1], np.ones_like(us, float)], -1) @ R.T
    t = (plate - o[2]) / dw[..., 2]
    for (x, y), n in zip(S.RACK_SLOTS.values(), counts):
        if n == 0:
            continue
        zt = plate + 15.0 * n
        tt = (zt - o[2]) / dw[..., 2]
        px, py = o[0] + dw[..., 0] * tt, o[1] + dw[..., 1] * tt
        hit = (abs(px - x - shift[0]) < 12.0) & (abs(py - y - shift[1]) < 37.5)      # 블록 긴 변 = BASE Y
        t = np.where(hit, tt, t)
    return (t * 1.0 + rng.normal(0, 0.5, t.shape)).clip(0, 65535).astype(np.uint16)


def test_rack_counts_with_live_plate():
    """적재판 높이를 사진에서 재서 셈. 적재판이 3 mm 높게 보여도 (hand-eye Z 어긋남) 개수는 맞음."""
    counts = [2, 2, 5, 3]
    for plate in (11.0, 14.0):
        d = _render_rack(S.RACK_CAPTURE, counts, plate=plate)
        res, info = S.measure_rack([d] * 8, None, K, S.RACK_CAPTURE, T_TC)
        assert [r["count"] for r in res] == counts, [(r["count"], r["why"]) for r in res]
        assert abs(info["plate_live"] - plate) < 1.0
        assert info["handeye_warn"] is None
    res, info = S.measure_rack([_render_rack(S.RACK_CAPTURE, counts, plate=17.0)] * 8, None, K, S.RACK_CAPTURE, T_TC)
    assert info["handeye_warn"]                          # 6 mm 차이 → 보정 다시


def test_rack_has_no_count_limit_but_a_height_limit():
    """12-24: 6개 제한 없음. 12층까지 세고, 손이 지나갈 때 부딪히는 13층부터는 이유를 말하고 안 집음."""
    for counts in ([7, 8, 6, 9], [10, 11, 12, 1], [8, 0, 7, 2]):
        res, _ = S.measure_rack([_render_rack(S.RACK_CAPTURE, counts)] * 8, None, K, S.RACK_CAPTURE, T_TC)
        assert [(r["count"], r["ok"]) for r in res] == [(n, True) for n in counts], [(r["count"], r["why"]) for r in res]
    res, _ = S.measure_rack([_render_rack(S.RACK_CAPTURE, [13, 3, 14, 3])] * 8, None, K, S.RACK_CAPTURE, T_TC)
    assert [r["ok"] for r in res] == [False, True, False, True] and "너무 높음" in res[0]["why"], [(r["count"], r["why"]) for r in res]


def test_rack_stray_points_are_not_a_tall_stack():
    """쥔 블록 가장자리의 튀는 점이 더미 위에 흩어져 있어도 층수가 안 바뀜."""
    d = _render_rack(S.RACK_CAPTURE, [3, 6, 7, 1])
    m = np.random.default_rng(3).random(d.shape) < .08
    o = S.points_in_base(d, K, S.posx_to_T(S.RACK_CAPTURE) @ T_TC)[..., 2]
    d = np.where(m, d - (170 - o), d).astype(np.uint16)         # 화면의 8 % 가 Z 170 쯤으로 튐
    res, _ = S.measure_rack([d] * 8, None, K, S.RACK_CAPTURE, T_TC)
    assert [r["count"] for r in res] == [3, 6, 7, 1], [(r["count"], r["why"]) for r in res]


def test_rack_block_position_and_pick():
    d = _render_rack(S.RACK_CAPTURE, [3, 3, 3, 3], shift=(4.0, 0.0))
    res, _ = S.measure_rack([d] * 8, None, K, S.RACK_CAPTURE, T_TC)
    for r, (x, y) in zip(res, S.RACK_SLOTS.values()):
        assert r["ok"], r["why"]
        assert abs(r["x"] - (x + 4.0)) < 2.0 and abs(r["y"] - y) < 2.0
        assert abs(r["pick"][0] - (r["x"] + S.PICK_DX)) < 1e-6
        assert 70 <= r["length"] <= 79 and 22 <= r["width"] <= 28.5


def test_rack_empty_slots_depth_only():
    """12-23 chan: 컬러 없이 빈 칸 = 0 개 (적재판을 블록으로 잡지 않음)."""
    res, _ = S.measure_rack([_render_rack(S.RACK_CAPTURE, [3, 0, 2, 0])] * 8, None, K, S.RACK_CAPTURE, T_TC)
    assert [(r["count"], r["ok"]) for r in res] == [(3, True), (0, True), (2, True), (0, True)], [r["why"] for r in res]
    assert res[1]["pick"] is None


def test_rack_recenter_on_shifted_stack():
    """12-24 chan: 더미가 칸 중앙에서 긴 변(Y)으로 22 mm 밀림 → 찾는 창이 블록 끝을 자름 → 블록 중심으로 다시 재서 통과."""
    d = _render_rack(S.RACK_CAPTURE, [3, 3, 3, 3], shift=(0.0, 22.0))
    res, _ = S.measure_rack([d] * 8, None, K, S.RACK_CAPTURE, T_TC)
    for r, (x, y) in zip(res, S.RACK_SLOTS.values()):
        assert r["ok"] and r["count"] == 3, r["why"]
        assert abs(r["y"] - (y + 22.0)) < 2.0 and 70 <= r["length"] <= 79


def test_rack_recenter_off_keeps_old_failure():
    """다시 재기를 끄면 (RECENTER_MAX=0) 같은 사진에서 보류 → 개선이 실제로 다시 재기 때문인지 확인."""
    d = _render_rack(S.RACK_CAPTURE, [3, 3, 3, 3], shift=(0.0, 22.0))
    old = S.RECENTER_MAX
    try:
        S.RECENTER_MAX = 0.0
        res, _ = S.measure_rack([d] * 8, None, K, S.RACK_CAPTURE, T_TC)
    finally:
        S.RECENTER_MAX = old
    assert not all(r["ok"] for r in res)


class _FakeObb:
    """12-24 chan: YOLO OBB 대신 — 정해 둔 BASE 블록(중심·각도)을 화면에 투영한 꼭짓점을 돌려줌."""

    def __init__(self, blocks, tcp):
        self.blocks, self.T = blocks, S.posx_to_T(tcp) @ T_TC

    def ready(self):
        return True

    def _detect(self, bgr):
        Tcb = np.linalg.inv(self.T)
        out = []
        for x, y, z, ang in self.blocks:
            a = np.radians(ang)
            u, v = np.array([np.cos(a), np.sin(a)]) * 37.5, np.array([-np.sin(a), np.cos(a)]) * 12.0
            poly = []
            for s, t in ((1, 1), (1, -1), (-1, -1), (-1, 1)):
                p = Tcb[:3, :3] @ np.array([x + s * u[0] + t * v[0], y + s * u[1] + t * v[1], z]) + Tcb[:3, 3]
                poly.append([K[0] * p[0] / p[2] + K[2], K[1] * p[1] / p[2] + K[3]])
            out.append((np.array(poly), 0, 0.9))
        return out


def test_rack_obb_sets_center_and_angle_depth_sets_count():
    """OBB 가 있으면 중심 X·Y·각도는 박스, 개수·윗면 Z 는 깊이. 박스는 깊이 결과에서 (+2, -3) mm, 93° 로 둠."""
    counts = [3, 2, 4, 1]
    d = _render_rack(S.RACK_CAPTURE, counts)
    color = np.full((H, W, 3), 230, np.uint8)
    truth = [(x + 2.0, y - 3.0, 11.0 + 15.0 * n, 93.0) for (x, y), n in zip(S.RACK_SLOTS.values(), counts)]
    res, info = S.measure_rack([d] * 8, color, K, S.RACK_CAPTURE, T_TC, detector=_FakeObb(truth, S.RACK_CAPTURE))
    assert info["xy_from"] == "obb"
    for r, (x, y, z, ang), n in zip(res, truth, counts):
        assert r["count"] == n and r["xy_from"] == "obb", (r["count"], r["why"])
        assert abs(r["x"] - x) < 0.5 and abs(r["y"] - y) < 0.5 and abs(r["angle"] - ang) < 0.5
        assert r["ok"] and abs(r["pick"][0] - (x + S.PICK_DX)) < 0.5 and abs(r["pick"][3] - ang) < 0.5


def test_rack_obb_ignored_when_far_or_missing():
    """칸에서 먼 박스는 무시 → 깊이 결과. detector=None 도 깊이."""
    d = _render_rack(S.RACK_CAPTURE, [3, 3, 3, 3])
    color = np.full((H, W, 3), 230, np.uint8)
    far = [(x + 80.0, y, 56.0, 90.0) for (x, y) in S.RACK_SLOTS.values()]
    res, _ = S.measure_rack([d] * 8, color, K, S.RACK_CAPTURE, T_TC, detector=_FakeObb(far, S.RACK_CAPTURE))
    assert all(r["xy_from"] == "depth" and r["count"] == 3 for r in res)
    res, info = S.measure_rack([d] * 8, color, K, S.RACK_CAPTURE, T_TC, detector=None)
    assert info["xy_from"] == "depth" and all(r["count"] == 3 for r in res)

