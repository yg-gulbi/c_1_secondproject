"""F15-1 ~ F15-4: docs/parts/flatten/repair.md"""
import numpy as np
import pytest

from paving_flatten import repair, sand_sim as sim
from paving_flatten.evaluate import WALLS

U, V = np.meshgrid(*((np.arange(n) + 0.5) * sim.CELL for n in sim.SHAPE), indexing="ij")
AREA = (100, 200, 0, 80)


def test_f15_1_no_diagonal():
    rng = np.random.default_rng(0)
    for way, still in ((repair.LENGTH, 1), (repair.WIDTH, 0)):
        a = repair.candidates(rng, way, AREA, 22.0, 500)
        assert (a[:, 4] == way).all() and (a[:, still] == a[:, still + 2]).all()
        assert np.ptp(a[:, 1 - still] - a[:, 3 - still]) > 1


@pytest.mark.parametrize("z, first", [(22 + (V - 40) / 10, repair.WIDTH), (22 + 3 * np.sin(U / 12), repair.LENGTH)])
def test_f15_2_sideways_first(z, first):
    act, why = repair.choose(sim.Bed(z, WALLS), AREA, (), np.random.default_rng(0))
    assert why == "" and act[4] == first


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
