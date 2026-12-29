"""V2-13, V2-15, V2-16: docs/parts/flatten/design-v2.md. 실제 지도로도 확인하려면 MAPS=real.npz 를 준다."""
import itertools
import os
import time

import numpy as np
import pytest

from paving_flatten import flow, planner, region, repair, sand_sim as sim
from paving_flatten.site import Area
from test_region import BED, SHAPE, U, V, at


def maps():
    if "MAPS" in os.environ:
        m = np.load(os.environ["MAPS"])
        return [m[k] for k in m.files[:: max(len(m.files) // 3, 1)][:3]]
    return [planner.rough(sim.terrain(np.random.default_rng(s), 22.5), 3.0 + 2 * s) for s in range(3)]


def test_v2_13_same_as_1d():
    for z in maps():
        t = region.task(BED, BED, target=float(z.mean()))
        s = time.perf_counter()
        f = flow.plan(z, t)
        assert time.perf_counter() - s < 1.0
        one = np.cumsum((z - f.level).sum(1))[3::4][: f.u.shape[0]] * region.ML      # 1차원 토량 곡선: 앞쪽 단면까지 남는 양의 합
        assert np.abs(f.u.sum(1) - one).max() < 0.01
        fine = flow.solve(z, t, f.level, big=1)
        assert f.work == pytest.approx(fine[2], rel=0.05) and f.short == f.extra == 0


def test_v2_13_around_blocks():
    z = 22.5 + 4 * np.sin(U / 25)
    t = region.task(BED, at(190, 40.1, 220, 80.2), [at(150, 30, 60, 60, 15), at(20, 40, 40, 80)], 22.5)
    f = flow.plan(z, t)
    shut = flow.total(~t.ground, flow.BIG) == flow.BIG ** 2            # 전부 블록인 8 mm 칸
    assert shut.any()
    for way, g in ((0, f.u), (1, f.v)):
        a = [slice(None)] * 2
        a[way] = slice(None, -1)
        b = [slice(None)] * 2
        b[way] = slice(1, None)
        cover = flow.total(t.lanes[way], flow.BIG) >= flow.BIG ** 2 / 2
        assert np.abs(g[shut[tuple(a)] | shut[tuple(b)]]).max(initial=0) == 0      # 블록으로, 블록에서 흐르지 않는다
        assert np.abs(g[~cover[tuple(a)] | ~cover[tuple(b)]]).max(initial=0) == 0  # 그 방향의 날이 못 가는 칸도 마찬가지


def test_v2_13_short_and_extra():
    for off in (-3.0, 3.0):                                            # 인도 전체가 목표보다 3 mm 낮거나 높다: 허용되는 작업 높이 ±1 mm 까지 2 mm 만큼 모자라거나 남는다
        t = region.task(BED, BED, target=22.5)
        f = flow.plan(np.full(SHAPE, 22.5 + off), t)
        want = 2.0 * 304 * 80 / 1000
        assert (f.short, f.extra) == (pytest.approx(want if off < 0 else 0, rel=0.01, abs=1e-6), pytest.approx(want if off > 0 else 0, rel=0.01, abs=1e-6))
        assert f.level == pytest.approx(22.5 + off, abs=0.01)          # 할 수 있는 높이

    t = region.task(BED, at(150, 40.1, 60, 80.2), target=22.5)         # 깊이 4 mm 로 꺼진 길이 60 mm. 둘레 80 mm 는 목표 높이
    f = flow.plan(np.where(t.region, 18.5, 22.5), t)
    give = 1.5 * t.near().sum() * region.ML
    need = 3.0 * t.region.sum() * region.ML
    assert f.short == pytest.approx(max(need - give, 0), rel=0.01, abs=1e-3)


def reach(long, side=120.36 + 80.21 / 2):
    """폭 전체가 길이 long 까지 닿는 옮겨 다니는 로봇. side: 베이스에서 인도의 먼 변까지 폭 방향 거리."""
    return region.Robot(near=0.0, far=float(np.hypot(side, long / 2)), moves=True)


def test_v2_15_zones():
    z = planner.rough(sim.terrain(np.random.default_rng(3), 22.5), 6.0)
    bed = Area(304.79, 80.21, (508.19, -120.36), 0.0)
    fixed = region.task(bed, bed, target=float(z.mean()))
    f = flow.plan(z, fixed)
    assert flow.zones(f, fixed) == [(0.0, 304.0)]
    for long in (150, 110, 90):
        t = region.task(bed, bed, target=float(z.mean()), robot=reach(long))
        got, span = flow.zones(f, t), flow.span(t)
        assert long - 4 <= span <= long + 8                            # 먼 변 대신 마지막 칸의 가운데로 세어 조금 길다
        order = sorted(got)
        most, least = int(span // 8), 10                               # 8 mm 칸으로 센 가장 긴 구역과 가장 짧은 구역 (날 79.8 mm)
        k = int(np.ceil(38 / most))
        assert len(got) == k and order[0][0] == 0 and order[-1][1] == 304 and all(b - a <= span + 1e-6 for a, b in got)
        over = np.abs(f.u).sum(1)
        cuts = [c for c in itertools.combinations(range(1, 38), k - 1) if all(least <= b - a <= most for a, b in zip((0, *c), (*c, 38)))]
        if cuts:                                                       # 나눌 수 있으면 넘는 양의 합이 모든 나누기 가운데 가장 작다
            assert all(a[1] == b[0] for a, b in zip(order, order[1:]))
            assert sum(over[int(b // 8) - 1] for _, b in order[:-1]) == pytest.approx(min(sum(over[c - 1] for c in q) for q in cuts))
        else:                                                          # 아니면 겹친다
            assert any(a[1] > b[0] for a, b in zip(order, order[1:]))
        assert got in (order, order[::-1])
    with pytest.raises(ValueError):
        flow.zones(f, region.task(bed, bed, target=float(z.mean()), robot=reach(60)))


def test_v2_15_push_surplus_forward():
    """남는 자갈이 앞으로 가도록 나아가는 쪽을 고른다."""
    bed = Area(304.79, 80.21, (508.19, -120.36), 0.0)
    for sign in (1, -1):
        z = 22.5 + sign * (152 - U) / 152 * 3                          # sign 1: u 가 작은 쪽이 높다
        t = region.task(bed, bed, target=22.5, robot=reach(150))
        z0 = flow.zones(flow.plan(z, t), t)
        assert (z0[0][0] < z0[-1][0]) == (sign > 0)


def test_v2_16_from_mound_to_pit():
    for way, z, axis in ((region.LENGTH, 22.5 + 4 * (np.exp(-((U - 90) / 20) ** 2) - np.exp(-((U - 210) / 20) ** 2)), 0),
                         (region.WIDTH, 22.5 + 4 * np.where(np.abs(U - 150) < 40, np.exp(-((V - 20) / 10) ** 2) - np.exp(-((V - 60) / 10) ** 2), 0), 1)):
        t = region.task(BED, BED, target=float(z.mean()))
        p = t.robot.params()
        a = flow.strokes(flow.plan(z, t), t, p, t.robot.push)
        a = a[a[:, 4] == way]
        assert len(a) and (a[:, axis + 2] > a[:, axis]).mean() > 0.6
        b = a[np.argmax(np.abs(a[:, axis + 2] - a[:, axis]))]
        assert (b[axis] < 110 and b[axis + 2] > 190) if axis == 0 else (b[1] < 35 and b[3] > 45)


def test_v2_16_push_limit():
    z = 22.5 + 9 * np.exp(-((U - 90) / 35) ** 2) - 9 * np.exp(-((U - 220) / 35) ** 2)      # 한 번에 미는 양을 넘게 옮겨야 하는 둔덕
    t = region.task(BED, BED, target=float(z.mean()))
    p, f, push = t.robot.params(), flow.plan(z, t), t.robot.push
    assert f.u.sum(1).max() > 2 * push
    a = np.concatenate([repair.straight(q, way, SHAPE, p) for way in (region.LENGTH, region.WIDTH) for q in [flow.strokes(f, t, p, push)] for q in [q[q[:, 4] == way]]])
    assert (sim.sweep(z, a, p)[1] > push).any()                        # 그대로 밀면 넘는다
    b = repair.lift(z, a, p, push)
    assert (sim.sweep(z, b, p)[1] <= 1.05 * push).all() and (b[:, 5] >= a[:, 5] - 1e-9).all()      # 날을 올리는 계산은 어림이다. 조금이라도 넘는 후보는 search 가 버린다
