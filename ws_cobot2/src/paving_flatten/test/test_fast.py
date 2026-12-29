"""V2-23 담금질의 빠른 계산: GPU(torch), C, numpy 가 sand_sim.sweep 과 repair.Score 와 같은 답을 낸다. docs/parts/flatten/design-v2.md"""
import numpy as np
import pytest

from paving_flatten import fast, flow, region, repair, route, sand_sim as sim
from test_route import scene


def acts(rng, n):
    a = np.zeros((n, 8))
    for k in range(n):
        way = region.LENGTH if k % 2 else region.WIDTH
        go = 0 if way == region.LENGTH else 1
        a[k, go], a[k, go + 2] = sorted(rng.uniform(10, 300 if go == 0 else 78, 2))[::rng.choice((1, -1))]
        a[k, 1 - go] = a[k, 3 - go] = rng.uniform(5, 300 if go == 1 else 78)
        a[k, 4], a[k, 5:7], a[k, 7] = way, 22 + rng.uniform(-1, 3, 2), rng.uniform(-1.5, 1.5)
    return a


def engines(t, bed):
    level = flow.plan(bed.z, t).level
    out = {d: fast.Engine(t, level, bed.p, route.CASES, d) for d in ("numpy", "c")}
    torch = pytest.importorskip("torch")
    out["torch_cpu"] = fast.Engine(t, level, bed.p, route.CASES, "torch_cpu")
    if torch.cuda.is_available():
        out["cuda"] = fast.Engine(t, level, bed.p, route.CASES, "cuda")
    return out


def test_v2_23_same_sweep_and_score_everywhere():
    t, bed = scene()
    rng = np.random.default_rng(0)
    e = engines(t, bed)
    a = acts(rng, 6)
    got = {}
    for d, g in e.items():
        Z = g.cat([g.start(bed.z)] * len(a))
        Z, peak = g.step(Z, a)
        Z, peak2 = g.step(Z, a[::-1].copy())
        num = Z.cpu().numpy() if g.tdev else Z
        got[d] = num, peak, peak2, g.cost(Z, np.arange(len(a)), route.MISS, route.COST)
    for k, (dd, m, s) in enumerate(route.CASES):                       # numpy 는 조건마다 sand_sim.sweep 과 같다
        p = repair.replace(bed.p, dig=bed.p.dig + dd, moving=m, shift=s)
        one = sim.sweep(sim.sweep(bed.z, a, p)[0], a[::-1], p)[0]
        assert np.allclose(got["numpy"][0][:, k], one, atol=1e-9)
    ref = got["numpy"]
    for d, (Z, p1, p2, c) in got.items():
        tol = 1e-9 if d == "c" else 1e-6
        assert np.abs(Z - ref[0]).max() <= tol and np.abs(p1 - ref[1]).max() <= tol and np.abs(p2 - ref[2]).max() <= tol, d
        assert np.abs(c - ref[3]).max() <= tol, d
    planner = route.Planner(bed, t, flow.plan(bed.z, t).level, 3)
    flat = ref[0].reshape(-1, *bed.z.shape)
    assert np.allclose(ref[3], np.array([planner.rate(x) for x in flat]).reshape(len(a), -1).mean(1) + route.COST * np.arange(len(a)))


def test_v2_23_pick_device():
    assert fast.pick("numpy") == "numpy" and fast.pick("auto") in ("cuda", "c", "numpy")
    with pytest.raises(ValueError):
        fast.pick("gpu")


def test_v2_24_chains_keep_their_own_beds(monkeypatch):
    """함께 돌린 담금질마다 남긴 점수가 그 경로를 처음부터 다시 쓴 점수와 같고, 처음 경로보다 나쁘지 않다."""
    pytest.importorskip("torch")
    from paving_flatten import repair
    monkeypatch.setattr(route, "CHAINS", 4)
    monkeypatch.setattr(route, "BATCH_GPU", 16)
    t, bed = scene()
    level, rng = flow.plan(bed.z, t).level, np.random.default_rng(0)
    pool = np.concatenate([repair.candidates(rng, way, t, level + bed.p.dig, bed.p, 40) for way in (region.LENGTH, region.WIDTH)])
    f = route.Fast(t, level, bed.p, bed.z, 3, pool, (), "torch_cpu")
    best, stats = route._chains((f, [], 0, 6.0))
    start = float(f.cost(f.z0, [0])[0])
    assert len(best) == stats["chains"] == 4 and stats["accepted"] > 4 and stats["rounds"] > route.SHARE
    for c, acts in best:
        assert c <= start and len(acts) <= 3 and c == pytest.approx(float(f.cost(f.states(acts)[-1], [len(acts)])[0]), abs=1e-6)
    assert min(c for c, _ in best) < start


@pytest.mark.parametrize("device", ["c", "torch_cpu"])
def test_v2_23_anneal_on_each_device(device):
    if device == "torch_cpu":
        pytest.importorskip("torch")
    t, bed = scene()
    acts_, note, _ = route.plan(bed, t, flow.plan(bed.z, t), np.random.default_rng(0), left=3, method="anneal", seconds=2.0, device=device)
    assert note["device"] == device and note["evaluated"] > 0 and len(acts_) <= 3 and note["score"][1] < note["score"][0]
