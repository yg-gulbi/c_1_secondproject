"""F15-1 ~ F15-4, F15-8 ~ F15-10: docs/parts/flatten/repair.md"""
import numpy as np
import pytest

from paving_flatten import planner, repair, sand_sim as sim
from paving_flatten.evaluate import WALLS

U, V = np.meshgrid(*((np.arange(n) + 0.5) * sim.CELL for n in sim.SHAPE), indexing="ij")
AREA = (100, 200, 0, 80)


def test_f15_1_no_diagonal():
    rng = np.random.default_rng(0)
    for way, still in ((repair.LENGTH, 1), (repair.WIDTH, 0)):
        a = repair.candidates(rng, way, AREA, 22.0, 500)
        assert (a[:, 4] == way).all() and (a[:, still] == a[:, still + 2]).all()
        assert np.ptp(a[:, 1 - still] - a[:, 3 - still]) > 1


@pytest.mark.parametrize("z", [22 + (V - 40) / 10, 22 + 3 * np.sin(U / 12)])
def test_f15_2_better_of_two_ways(z, monkeypatch):
    bed, both = sim.Bed(z, WALLS), repair.candidates
    score = lambda act: float(repair.cost(bed.push(act).z, AREA))
    act, why = repair.choose(bed, AREA, (), np.random.default_rng(0))
    assert why == ""
    for only in (repair.LENGTH, repair.WIDTH):                         # 한 방향만 보고 고른 것보다 나쁘지 않다
        monkeypatch.setattr(repair, "candidates", lambda rng, way, *a: both(rng, way, *a) if way == only else both(rng, way, *a)[:0])
        one, _ = repair.choose(bed, AREA, (), np.random.default_rng(0))
        assert one is None or (one[4] == only and score(act) <= score(one) * 1.1)


def test_f15_3_blocks():
    blocks = [(0, 75, 0, 80)]
    z = 22 + 2 * np.sin(U / 12) + (V - 40) / 15
    z[repair.covered(blocks)] = 37.0
    bed = repair.make(z, WALLS, blocks)
    acts, end, r = repair.run(bed, lambda b: b.z, WALLS, (76, 180, 0, 80), np.random.default_rng(0), blocks=blocks)
    assert acts and repair.clear(acts, blocks).all()
    for a in acts:
        half = 2.5 if a[4] == repair.LENGTH else 37.5
        assert min(a[0], a[2]) - half >= 75 + sim.Params().clear - 1e-9
    top = repair.covered(blocks)
    assert (end.z[top] - 37.0).sum() * sim.CELL ** 2 / 1000 <= 0.1 and end.z[top].min() >= 37.0 - 1e-9

    blocks = [(0, 100, 0, 80), (140, 304, 0, 80), (100, 140, 0, 40)]    # 40 x 40 mm 만 비어 있음
    z = np.where(repair.covered(blocks), 37.0, 22 + U / 4)
    acts, _, r = repair.run(repair.make(z, WALLS, blocks), lambda b: b.z, WALLS, (100, 140, 40, 80), np.random.default_rng(0), blocks=blocks)
    assert not acts and r["why"] == "no_room"


def test_f15_4_refuse():
    bed = sim.Bed(np.full(sim.SHAPE, 20.0), WALLS)
    acts, _, r = repair.run(bed, lambda b: b.z, WALLS, AREA, np.random.default_rng(0), height=23.0)
    assert not acts and r["why"] == "short" and r["short_mL"] == pytest.approx(3 * 304 * 80 / 1000)
    for area in ((100, 120, 0, 80), (100, 200, -5, 80), (200, 100, 0, 80), (250, 400, 0, 80)):
        with pytest.raises(ValueError):
            repair.cells(area)
    with pytest.raises(ValueError):
        repair.run(bed, lambda b: b.z, WALLS, AREA, np.random.default_rng(0), blocks=[(0, 110, 0, 80)])


def left(act, blocks, p=sim.Params()):
    """날의 네 모서리가 지나는 자리와 벽, 블록 사이의 가장 좁은 간격. 음수면 닿는다."""
    t, L = np.radians(act[4]), planner.SIZE
    k = np.array([[np.sin(t), np.cos(t)], [np.cos(t), -np.sin(t)]])
    c = np.array([[i * p.blade / 2, j * p.half_thick] for i in (-1, 1) for j in (-1, 1)]) @ k
    path = np.concatenate([c + act[:2], c + act[2:4]])
    lo, hi = path.min(0), path.max(0)
    gap = min(*lo, *(L - hi))
    for u0, u1, v0, v1 in blocks:
        gap = min(gap, max(u0 - hi[0], lo[0] - u1, v0 - hi[1], lo[1] - v1))
    return gap


def test_f15_8_adjust_before_lowering():
    rng, blocks, bare, done = np.random.default_rng(8), [(0, 75, 0, 80)], [], []
    a = np.concatenate([repair.candidates(rng, w, (76, 200, 0, 80), 22.0, 1000) for w in (repair.LENGTH, repair.WIDTH)])
    a = a[repair.clear(a, blocks)]
    assert len(a) > 500
    for act in a:
        # 숨은 어긋남: 옆 2~3 mm, 인도 각도 0.2도까지, 날 각도 1도까지. 재는 오차: 0.3 mm, 0.1도
        way, far, lean = rng.uniform(0, 2 * np.pi), rng.uniform(2, 3), np.radians(rng.uniform(-0.2, 0.2))
        off = np.array([[*(far * np.array([np.cos(way), np.sin(way)]) + lean * np.array([-q[1], q[0]])), 0] for q in (act[:2], act[2:4])])
        off[:, 2] = rng.uniform(-1, 1)
        seen = off + rng.uniform(-1, 1, (2, 3)) * [0.3 / np.sqrt(2), 0.3 / np.sqrt(2), 0.1]
        real = lambda q: q + [*off[0, :2], *off[1, :2], off[0, 2], 0, 0, 0]
        go, why = repair.adjust(act, *seen)
        assert go is not None, why
        bare.append(left(real(act), blocks))
        done.append(left(real(go), blocks))
    print(f"조정 전 닿음 {np.mean(np.array(bare) < 0):.0%}, 조정 뒤 가장 좁은 간격 {min(done):.2f} mm")
    assert np.mean(np.array(bare) < 0) > 0.2 and min(done) > 0.5


def test_f15_9_do_not_lower():
    act = (120, 40, 200, 40, 0, 22, 22, 0)
    ok = (1, 1, 0)
    for start, end in ((None, ok), (ok, (np.nan, 0, 0)), ((5, 1, 0), ok), ((0, 0, 0), (0, 0, 0.4))):
        go, why = repair.adjust(act, start, end)
        assert go is None and why
    bed = sim.Bed(22 + 3 * np.sin(U / 12), WALLS)
    acts, end, r = repair.run(bed, lambda b: b.z, WALLS, AREA, np.random.default_rng(0), measure=lambda a: ((9, 0, 0), ok))
    assert not acts and r["why"] == "align" and r["note"] and end is bed

    class World:                                                       # 날이 늘 (1, -2) mm 어긋나 내려앉는 로봇
        def __init__(self, bed): self.bed, self.z = bed, bed.z
        def push(self, a): return World(self.bed.push(np.add(a, [1, -2, 1, -2, 0, 0, 0, 0])))
    kw = dict(area=AREA, rng=np.random.default_rng(0))
    a, one, _ = repair.run(World(bed), lambda b: b.z, WALLS, **kw, measure=lambda a: ((1, -2, 0), (1, -2, 0)))
    kw["rng"] = np.random.default_rng(0)
    b, two, _ = repair.run(bed, lambda b: b.z, WALLS, **kw)
    assert np.allclose(a, b) and np.abs(one.z - two.z).max() < 1e-6     # 조정하면 어긋나지 않은 로봇과 같다


def test_f15_10_ridge_beside_wall():
    z = np.full(sim.SHAPE, 22.0)
    z[60:80, :3] += 1.2                                                # 벽 옆 폭 6 mm 둔덕
    assert np.abs(repair.windows(repair.off(z, AREA))).max() < 0.5 and repair.worst(z, AREA) > 1
    assert repair.worst(z, (100, 200, 10, 80)) < 0.1                   # 그 벽에 닿지 않은 영역
    for k, cut in enumerate((np.s_[:3, :], np.s_[-3:, :], np.s_[:, :3], np.s_[:, -3:])):
        for d in (0.9, 1.1):
            q = np.full(sim.SHAPE, 22.0)
            q[cut] -= d
            assert (repair.worst(q, (0, 304, 0, 80), 22.0) > 1) == (d > 1)
    many = np.stack([z, z + 1])
    assert repair.worst(many, AREA) == pytest.approx([repair.worst(z, AREA)] * 2)
