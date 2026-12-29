"""F1-1 ~ F1-4, F1-6 ~ F1-8: docs/parts/flatten/height-map.md"""
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from paving_flatten import height_map as hm
from paving_flatten import sand_sim as sim
from paving_flatten import site

PKG = Path(__file__).resolve().parents[1]
UP = site.load(PKG / "config/site.json")


def cloud(height, noise=0.5, step=0.5, seed=0):
    """BASE 점. height(x, y)."""
    rng = np.random.default_rng(seed)
    x, y = np.meshgrid(np.arange(335, 680, step), np.arange(95, 215, step), indexing="ij")
    x, y = x.ravel() + rng.uniform(-.2, .2, x.size), y.ravel() + rng.uniform(-.2, .2, x.size)
    return np.stack([x, y, height(x, y) + rng.normal(0, noise, x.size)], 1)


def build(points, area=UP):
    return hm.build(area.to_local(points), area.length, area.width)


def plan(m):
    return hm.plan_grid(m, sim.SHAPE, sim.CELL)


def error(m, f, area=UP):
    """영역 끝에서 잘리는 칸을 뺀 높이 오차."""
    U, V = np.meshgrid(m.u, m.v, indexing="ij")
    b = area.to_base(np.stack([U, V], -1))
    full = (U + m.cell / 2 <= m.area[1]) & (V + m.cell / 2 <= m.area[3])
    return np.abs(m.z - f(b[..., 0], b[..., 1]))[full]


@pytest.mark.parametrize("noise, frames, limit", [(0.0, 1, 0.05), (0.5, 10, 0.5)])
@pytest.mark.parametrize("f", [lambda x, y: np.full_like(x, 14.0), lambda x, y: 10 + 0.02 * (x - 355)])
def test_f1_1_plane_and_slope(f, noise, frames, limit):
    m = build(np.concatenate([cloud(f, noise, seed=s) for s in range(frames)]))
    assert m.valid and m.known == 1.0
    assert error(m, f).max() <= limit


def test_f1_2_missing_is_not_filled():
    p = cloud(lambda x, y: np.full_like(x, 14.0))
    p = p[~((p[:, 0] > 590) & (p[:, 0] < 610))]
    m = build(p)
    x = m.u + UP.center[0] - UP.length / 2
    gap = (x > 592) & (x < 608)
    assert m.valid and np.isnan(m.z[gap]).all() and (m.state[gap] == hm.MISSING).all()
    with pytest.raises(ValueError, match="재측정"):
        plan(m)
    m = build(cloud(lambda x, y: np.full_like(x, 14.0)))
    m.z[70, 20], m.state[70, 20] = np.nan, hm.MISSING                # 한 칸만 비면 둘레 값으로 메운다
    assert plan(m) == pytest.approx(np.full(sim.SHAPE, 14.0), abs=1.0)


@pytest.mark.parametrize("x_from, valid", [(620, True), (450, False)])
def test_f1_3_tool_blocks_plan(x_from, valid):
    m = build(cloud(lambda x, y: np.where(x > x_from, 80.0, 14.0)))
    assert (m.state[m.u + UP.center[0] - UP.length / 2 > x_from + 2] == hm.OCCLUDED).all()
    assert m.valid == valid
    with pytest.raises(ValueError):
        plan(m)


def test_f1_3_empty_cloud():
    with pytest.raises(ValueError):
        plan(build(np.empty((0, 3))))


def test_f1_4_sideways_height_is_kept():
    p = np.concatenate([cloud(lambda x, y: np.where(y > UP.center[1], 16.0, 12.0), seed=k) for k in range(10)])
    g = plan(build(p))
    assert g.shape == sim.SHAPE
    assert np.abs(g[:, :19] - 12).max() <= 0.5 and np.abs(g[:, 21:] - 16).max() <= 0.5


def test_f1_6_rotated_bed_has_no_wall():
    real = replace(UP, center=(509.65, 151.05), yaw=1.3)            # 2차 카메라 측정과 비슷한 배치

    def scene(x, y):
        q = real.to_local(np.stack([x, y, np.zeros_like(x)], 1))
        inside = (q[:, 0] > 0) & (q[:, 0] < real.length) & (q[:, 1] > 0) & (q[:, 1] < real.width)
        return np.where(inside, 14.0, 22.0)

    p = np.concatenate([cloud(scene, seed=s) for s in range(10)])
    c, half = real.center, (real.length / 2, real.width / 2)
    found = {"x0": c[0] - half[0], "x1": c[0] + half[0], "y0": c[1] - half[1], "y1": c[1] + half[1], "yaw": 1.3}
    placed = site.register(UP, found)
    good = build(p, placed)
    assert good.known == 1.0 and np.abs(good.z - 14.0).max() <= 0.5
    assert np.nanmax(np.abs(build(p, UP).z - 14.0)) > 0.5            # 위치를 맞추지 않으면 벽이 섞여 기준을 넘는다


def test_f1_7_register():
    found = {"x0": 358.8, "x1": 660.5, "y0": 110.8, "y1": 191.3, "yaw": 1.3}   # jhk 2026-12-23 측정
    a = site.register(UP, found)
    assert (a.length, a.width) == (UP.length, UP.width) == (304.79, 80.21)
    assert a.center == pytest.approx((509.65, 151.05)) and a.yaw == 1.3
    pts = np.array([[400.0, 120.0, 9.0], [600.0, 180.0, 7.0]])
    assert a.to_base(a.to_local(pts)[:, :2]) == pytest.approx(pts[:, :2])
    for bad in ({**found, "x1": 650.0}, {**found, "y0": float("nan")}):
        with pytest.raises(ValueError, match="작업자 확인"):
            site.register(UP, bad)


@pytest.mark.parametrize("moved", [(0, 0, 0), (3, -2, 0), (-4, 3, 0), (0, 0, 1.0)])
def test_f1_8_bed_moved(moved):
    real = replace(UP, center=(UP.center[0] + moved[0], UP.center[1] + moved[1]), yaw=moved[2])
    p = cloud(lambda x, y: np.where(np.logical_and.reduce([(q := real.to_local(np.column_stack([x, y, x])))[:, 0] > 0, q[:, 0] < real.length, q[:, 1] > 0, q[:, 1] < real.width]), 21 + 2 * np.sin(x / 20), 30.0))
    wide = hm.build(UP.to_local(p) + [30, 30, 0], UP.length + 60, UP.width + 60, margin=0, cell=1.0)
    turn = np.radians(moved[2]) * UP.length / 4                                       # 기울면 두 절반이 반대로 어긋난다
    assert hm.bed_shift(wide, 30, UP.length, UP.width) == pytest.approx([moved[0], moved[1] - turn, moved[1] + turn], abs=0.6)
    flat = hm.build(UP.to_local(cloud(lambda x, y: np.full_like(x, 30.0))) + [30, 30, 0], UP.length + 60, UP.width + 60, margin=0, cell=1.0)
    assert np.isnan(hm.bed_shift(flat, 30, UP.length, UP.width)).all()                # 벽과 자갈 높이가 같으면 모른다고 한다


def spot(u, v, du, dv, z):
    """인도 좌표 (u, v) 를 가운데로 하는 du x dv 네모, 높이 z 의 점들."""
    a, b = np.meshgrid(np.arange(u - du / 2, u + du / 2, 0.4), np.arange(v - dv / 2, v + dv / 2, 0.4))
    return np.column_stack([a.ravel(), b.ravel(), np.full(a.size, z)])


@pytest.mark.parametrize("extra, ok", [
    (spot(169, 62, 6, 6, 251.0), True),             # 허공에 작게 뜬 점 (12-29 실제): 버리고 잰다
    (spot(169, 62, 30, 20, 251.0), False),          # 손만 한 것
    (spot(169, 40, 6, 90, 251.0), False),           # 가로질러 지나가는 줄
    (spot(169, 4, 6, 6, 251.0), False),             # 가장자리로 들어온 손끝
    (spot(169, 62, 6, 6, 80.0), False),             # 자갈 위에 놓인 작은 물건
])
def test_ghost_points(extra, ok):
    flat = UP.to_local(cloud(lambda x, y: np.full_like(x, 14.0)))
    m = hm.build(np.concatenate([flat, extra]), UP.length, UP.width)
    if ok:
        assert np.allclose(plan(m), plan(hm.build(flat, UP.length, UP.width)))       # 점이 없을 때와 같은 지도
    else:
        with pytest.raises(ValueError):
            plan(m)


def test_gaps_between_blocks_do_not_reject():
    """12-29: 놓인 블록 틈은 못 재는 칸이 있어도 피할 블록 안이면 넘어가고, 밖이거나 가린 것이면 전처럼 거절."""
    from paving_flatten import height_map as H
    from paving_flatten.site import Area
    hm = H.HeightMap(np.full((40, 30), 22.0), np.zeros((40, 30), int), (0.0, 80.0, 0.0, 60.0), 2.0, 0.8)
    hm.z[8:12, 8:12], hm.state[8:12, 8:12] = np.nan, H.MISSING
    area = Area(80.0, 60.0, (0.0, 0.0), 0.0)
    near, far = [H.under(hm, area, [Area(40.0, 60.0, (x, 0.0), 0.0)]) for x in (-20.0, 20.0)]
    assert np.isfinite(H.plan_grid(hm, (40, 30), 2.0, near)).all()
    for skip in (None, far):
        with pytest.raises(ValueError, match="재측정"):
            H.plan_grid(hm, (40, 30), 2.0, skip)
    hm.state[8:12, 8:12] = H.OCCLUDED                             # 64 mm²: 허깨비 점
    assert np.isfinite(H.plan_grid(hm, (40, 30), 2.0, near)).all()
    hm.z[6:14, 6:14], hm.state[6:14, 6:14] = np.nan, H.OCCLUDED      # 256 mm²: 손
    with pytest.raises(ValueError, match="재측정"):
        H.plan_grid(hm, (40, 30), 2.0, near)
