"""F2-1 ~ F2-4, F2-6 ~ F2-9, F3-1 ~ F3-3, F3-6, F4-1, F4-5, F6-1, F12-4, F12-5: docs/parts/flatten/sand-sim.md"""
import numpy as np
import pytest

from paving_flatten import planner, sand_sim as sim

FLAT = np.full(sim.SHAPE, 14.0)
SIZE = np.array(sim.SHAPE) * sim.CELL
DIG = sim.Params().dig
U, V = np.meshgrid(*((np.arange(n) + 0.5) * sim.CELL for n in sim.SHAPE), indexing="ij")


def acts(seed, n):
    return planner.candidates(np.random.default_rng(seed), 14.0, n)


def test_f2_1_volume():
    for seed in range(5):
        z = sim.terrain(np.random.default_rng(seed))
        out, peak = sim.sweep(z, acts(seed, 100))
        assert np.abs(out.sum((1, 2)) / z.sum() - 1).max() <= 1e-4 and (peak >= 0).all()
        assert abs(sim.relax(out[3]).sum() / z.sum() - 1) <= 1e-4


def test_f2_2_flat_stays():
    a = acts(0, 200)
    a[:, 5:7], a[:, 7] = 14.0 + DIG, 0.0
    assert np.abs(sim.sweep(FLAT, a)[0] - 14.0).max() < 1e-9


@pytest.mark.parametrize("u0, u1", [(20, 280), (280, 20)])
def test_f2_3_yaw_moves_sideways(u0, u1):
    z = FLAT.copy()
    z[60:90, 5:35] += 2.0
    v = np.arange(40) - 19.5
    side = lambda q: ((q - 14.0).sum(0) * v).sum()
    a, b, c = (sim.step(z, (u0, 40, u1, 40, yaw, 14, 14, 0))[0] for yaw in (20, -20, 0))
    way = np.sign(u1 - u0)
    assert way * side(a) < -1 and way * side(b) > 1 and abs(side(c)) < 1e-6
    assert a == pytest.approx(b[:, ::-1])


def test_f2_4_tilt():
    out = sim.sweep(FLAT, (20, 40, 280, 40, 0, 12, 12, 1))[0][0]
    v = (np.arange(40) + 0.5) * sim.CELL
    slope = np.degrees(np.arctan(np.polyfit(v[2:-2], out[60, 2:-2], 1)[0]))
    assert slope == pytest.approx(1.0, abs=0.1)


def test_f2_6_no_gap_in_any_direction():
    a = acts(1, 300)
    a[:, 5:7], a[:, 7] = 13.0, 0.0
    out = sim.sweep(FLAT, a)[0]
    a = sim.limit(a)
    c = np.stack(np.meshgrid(*((np.arange(n) + 0.5) * sim.CELL for n in sim.SHAPE), indexing="ij"), -1)
    checked = 0
    for x, z in zip(a, out):
        d = x[2:4] - x[:2]
        t = np.array([np.sin(np.radians(x[4])), np.cos(np.radians(x[4]))])
        M = np.column_stack([d, t])
        if abs(np.linalg.det(M)) < 10:                                 # 날 길이 방향으로 미끄러지는 쓸기
            continue
        f, s = np.moveaxis((c - x[:2]) @ np.linalg.inv(M).T, -1, 0)
        e = 3 / (abs(np.linalg.det(M)) / np.linalg.norm(d))            # 날이 지나간 띠의 가장자리 3 mm 제외
        g = 3 / abs(np.linalg.det(M))
        inside = (f > g) & (f < 1 - g) & (np.abs(s) < sim.Params().blade / 2 - e)
        checked += inside.sum()
        assert (z[inside] <= 13.0 + 1e-9).all()
    assert checked > 50000


def test_f2_7_swapped_axes():
    z = sim.terrain(np.random.default_rng(3))
    a = acts(2, 100)
    b = a[:, [1, 0, 3, 2, 4, 5, 6, 7]]
    b[:, 4] = 90 - b[:, 4]
    x, y = sim.sweep(z, a)[0], sim.sweep(z.T, b)[0].transpose(0, 2, 1)
    keep = a[:, 4] >= 0                                                # yaw < 0 이면 tilt 의 + 쪽 끝이 서로 반대
    x, y = np.where(keep[:, None, None], x, 0), np.where(keep[:, None, None], y, 0)
    assert keep.sum() > 30 and np.abs(x - y).max() <= 1e-9


def test_f2_8_continuous_at_45_deg():
    z = sim.terrain(np.random.default_rng(4))
    x, y = (sim.step(z, (60, 40, 240, 45, yaw, 14 + DIG, 14 + DIG, 0))[0] for yaw in (44.9, 45.1))
    assert np.sqrt(((x - y) ** 2).mean()) <= 0.3 and np.abs(x - z).max() > 1


def test_f2_9_blade_stays_inside():
    a, p = acts(5, 1000), sim.Params()
    y = np.radians(a[:, 4])
    t, n = np.column_stack([np.sin(y), np.cos(y)]), np.column_stack([np.cos(y), -np.sin(y)])
    for xy in (a[:, :2], a[:, 2:4]):
        for i in (-1, 1):
            for k in (-1, 1):
                q = xy + i * p.blade / 2 * t + k * p.half_thick * n
                assert (q >= p.clear - 1e-9).all() and (q <= SIZE - p.clear + 1e-9).all()


def test_f3_1_high_middle_stays():
    hill = np.maximum(30 - 0.5 * np.hypot((U - 152) * 0.6, V - 40), 14.0)     # 벽 21 mm 보다 9 mm 높은 가운데 더미
    bed = sim.Bed(hill, [21.0] * 4)
    assert np.abs(sim.relax(bed.map, floor=bed.floor) - bed.map).max() <= 0.02
    far = bed.push((20, 40, 60, 40, 0, 14 + DIG, 14 + DIG, 0))                # 더미에 닿지 않는 쓸기
    assert np.abs(far.z - hill).max() <= 0.02 and far.amount() == pytest.approx((0, 0), abs=1e-9)


def test_f3_2_volume_with_walls():
    p = sim.Params(repose=20)                                                 # 잘 무너지는 자갈로 벽을 넘게 한다
    for seed in range(3):
        bed = sim.Bed(sim.terrain(np.random.default_rng(seed)), [16.0, 17.0, 15.0, 16.0], p)
        total, z = bed.map.sum(), bed.z.sum()
        for a in acts(seed, 4):
            bed = bed.push(a)
        assert abs(bed.map.sum() - total) / z <= 1e-4 and min(bed.amount()) >= 0
    assert bed.amount()[0] > 0


@pytest.mark.parametrize("height, falls", [(26, False), (60, True)])
def test_f3_3_only_steep_gravel_passes_the_wall(height, falls):
    bed = sim.Bed(np.where((V < 14) & (np.abs(U - 152) < 40), height, 14.0), [21.0] * 4)
    bed.map = sim.relax(bed.map, iters=3000, floor=bed.floor)
    on_wall, lost = bed.amount()
    assert on_wall > 0.1 and (lost > 0.1) == falls
    assert (bed.z[:, 0] > 21).any()                                           # 벽보다 높은 자갈이 안쪽에 남아 있다


def test_f3_6_block_sized_hole_is_not_flat():
    z = FLAT.copy()
    z[70:82, 20:32] = 8.0                                                     # 24 x 24 mm, 깊이 6 mm
    assert (np.abs(z - z.mean()) <= 1).mean() > 0.95 and not planner.flat(z)


@pytest.mark.parametrize("off, ok", [(1.4, True), (-1.4, True), (1.6, False), (-1.6, False)])
def test_f6_1_one_block_width_may_be_1_5_mm_off(off, ok):
    z = FLAT.copy()
    z[70:82, 20:32] += off                                                    # 24 x 24 mm
    assert planner.flat(z) == ok


def test_f6_1_grains_are_not_outliers():
    z = FLAT + np.random.default_rng(0).normal(0, 0.9, sim.SHAPE)
    assert np.abs(z - z.mean()).max() > 3 and planner.flat(z)


def test_f4_1_no_fixed_height():
    z, walls = sim.terrain(np.random.default_rng(3)), np.array([20.6, 22.3, 21.4, 21.9])
    a, b = (np.array(planner.plan(sim.Bed(z + up, walls + up), np.random.default_rng(0), max_strokes=2)[0]) for up in (0, 10))
    b[:, 5:7] -= 10
    assert len(a) == 2 and a == pytest.approx(b, abs=1e-6)
    assert planner.flat(FLAT) and planner.flat(FLAT + 10)
    assert not planner.flat(FLAT + np.linspace(-2, 2, sim.SHAPE[0])[:, None])      # 기울어진 면은 평평한 것이 아니다


@pytest.mark.parametrize("dig", [0.5, 2.5])
def test_f4_5_learns_how_deep_the_blade_digs(dig):
    z, walls = sim.terrain(np.random.default_rng(5)), np.array([20.6, 22.3, 21.4, 21.9])
    bed = sim.Bed(z, walls, sim.Params(dig=dig))                              # 계획은 dig 를 모르고 Params().dig 로 시작한다
    acts, after, fitted = planner.run(bed, lambda b: b.z, walls, np.random.default_rng(0), max_strokes=2)
    assert len(acts) == 2 and fitted == pytest.approx(dig, abs=0.2)
    assert planner.cost(after.z) < planner.cost(z)


def test_f12_4_rough_terrain():
    for seed in range(1000, 1010):
        z = sim.terrain(np.random.default_rng(seed), 23.0)
        for top in (2, 7, 12):
            x = planner.rough(z, top)
            assert planner.score(x)[1] == pytest.approx(top, abs=0.1) and x.mean() == pytest.approx(23.0, abs=1e-9)


def test_f12_5_only_moved_gravel_lies_flat():
    z = np.maximum(24 - 0.55 * np.abs(U - 252), 14.0)                         # 안식각(32도)보다 완만한 29도 비탈
    a, b = (sim.Bed(x, [40.0] * 4).push((s, 40, e, 40, 0, 12 + DIG, 12 + DIG, 0)).z for x, s, e in ((z, 21.3, 120.7), (z[::-1], 282.7, 183.3)))
    assert np.abs(a - z)[100:].max() <= 0.02                                  # 쓸지 않은 비탈은 그대로
    pile = a - z > 0.5
    steep = np.degrees(np.arctan(np.abs(np.diff(a, axis=0))[pile[1:] & pile[:-1]].max() / sim.CELL))
    assert pile.sum() > 100 and steep == pytest.approx(sim.Params().moving, abs=2)
    assert a == pytest.approx(b[::-1], abs=1e-6)                              # 반대로 밀면 좌우만 바뀐 결과. 닿는 면이 칸 가운데에 정확히 놓이면 한 칸 다르다
