"""F12-2: docs/parts/flatten/sand-sim.md. PyTorch 가 없는 PC 에서는 건너뛰고, GPU 가 있으면 GPU 에서도 확인한다."""
import numpy as np
import pytest

from paving_flatten import planner, sand_sim as sim


@pytest.mark.parametrize("dtype, tol, dev", [("float64", 1e-6, "cpu"), ("float32", 0.1, "cpu"), ("float32", 0.1, "cuda")])
def test_f12_2_same_as_numpy(dtype, tol, dev):
    torch = pytest.importorskip("torch")                                       # 파일 맨 위에서 건너뛰면 ROS 시험 도구가 폴더 전체를 건너뛴다
    from paving_flatten import sand_torch as st
    if dev == "cuda" and not torch.cuda.is_available():
        pytest.skip("GPU 를 쓸 수 없음")
    num = lambda x: x.cpu().numpy()
    dtype, rng, B = getattr(torch, dtype), np.random.default_rng(0), 24
    z = np.stack([planner.rough(sim.terrain(np.random.default_rng(k), rng.uniform(19, 27)), rng.uniform(2, 12)) for k in range(B)])
    ps = [sim.Params(dig=rng.uniform(0.5, 3.5), repose=rng.uniform(26, 38), moving=rng.uniform(12, 38), shift=rng.uniform(0, 3), clear=rng.uniform(1, 5)) for _ in z]
    walls = z.mean((1, 2))[:, None] + rng.uniform(-3, 8, (B, 4))               # 낮은 벽은 자갈이 넘어간다
    acts = np.stack([planner.candidates(rng, x.mean() + p.dig, 1)[0] for x, p in zip(z, ps)])
    beds = st.Beds(torch.tensor(z, dtype=dtype, device=dev), walls, ps)
    a = torch.tensor(acts, dtype=dtype, device=dev)

    fast, peak = st.sweep(beds.z, a, beds.p)
    want = [sim.sweep(x, y, p) for x, y, p in zip(z, acts, ps)]
    assert np.abs(num(fast) - np.stack([w[0][0] for w in want])).max() <= tol
    assert np.abs(num(peak) - np.array([w[1][0] for w in want])).max() <= tol
    assert (num(st.fits(a, beds.p)) == [sim.fits(y[None], p=p)[0] for y, p in zip(acts, ps)]).all()

    new, want = beds.push(a), [sim.Bed(x, w, p).push(y) for x, w, p, y in zip(z, walls, ps, acts)]
    assert np.abs(num(new.map) - np.stack([w.map for w in want])).max() <= tol
    amount = np.array([w.amount() for w in want])
    assert amount.min(0) == pytest.approx(0, abs=1e-9) and (amount.max(0) > 1).all()
    assert np.abs(num(torch.stack(new.amount(), 1)) - amount).max() <= tol
    for x, y in zip(st.score(new.z), zip(*(planner.score(w.z) for w in want))):
        assert np.abs(num(x) - y).max() <= tol
