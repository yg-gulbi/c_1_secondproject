"""합성 높이로 인도 경계와 블록 자리를 확인한다."""
import numpy as np
import pytest
from paving_vision.bed import PATTERNS, find_bed, layout


def cloud(x0=358.0, x1=660.0, y0=114.0, y1=195.0, depth=8.0, noise=0.7, slope=0.015):
    rng = np.random.default_rng(0)
    x, y = rng.uniform(320, 700, 250000), rng.uniform(80, 230, 250000)
    z = np.full(x.shape, 20.0)                                        # 바깥 (도로·책상)
    z[(x > x0 - 24) & (x < x1 + 24) & (y > y0 - 12) & (y < y1 + 25)] = 30.0
    inside = (x > x0) & (x < x1) & (y > y0) & (y < y1)
    z[inside] = 30.0 - depth
    return np.stack([x, y, z + slope * (x - 500) + rng.normal(0, noise, x.shape)], 1)


@pytest.mark.parametrize("true", [(358, 660, 114, 195), (352, 655, 118, 190)])
def test_edges(true):
    b = find_bed(cloud(*map(float, true)))
    assert all(abs(b[k] - t) < 1.0 for k, t in zip(("x0", "x1", "y0", "y1"), true))


def test_rotated_bed():
    P = cloud(355.0, 659.0, 115.0, 194.0)
    a, c = np.radians(1.2), np.array([507.0, 154.5])
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    P[:, :2] = (P[:, :2] - c) @ R.T + c
    b = find_bed(P)
    assert abs(b["yaw"] - 1.2) < 0.2
    first = layout(b)[0]
    want = R @ (np.array([355 + 0.7 + 12, 154.5]) - c) + c
    assert np.hypot(first["x"] - want[0], first["y"] - want[1]) < 1.0


def test_flat_ground_is_refused():
    with pytest.raises(ValueError):
        find_bed(cloud(depth=0.5))


@pytest.mark.parametrize("name", PATTERNS)
def test_layout_does_not_overlap_and_stays_inside(name):
    bed = {"x0": 355.0, "x1": 659.0, "y0": 115.0, "y1": 194.0}
    B = layout(bed, PATTERNS[name])
    assert len(B) == 12
    box = [(b["x"] - w / 2, b["x"] + w / 2, b["y"] - h / 2, b["y"] + h / 2)
           for b in B for w, h in [(24, 75) if b["angle"] == 90 else (75, 24)]]
    for i, a in enumerate(box):
        assert a[0] >= 355 and a[1] <= 659 and a[2] >= 115 and a[3] <= 194
        for c in box[i + 1:]:
            assert a[1] <= c[0] or c[1] <= a[0] or a[3] <= c[2] or c[3] <= a[2]
    with pytest.raises(ValueError):
        layout(dict(bed, x1=640.0), PATTERNS[name])
