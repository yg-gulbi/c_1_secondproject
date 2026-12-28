"""F14-1~F14-5: docs/parts/flatten/learning.md. PyTorch 가 없는 PC 에서는 건너뛴다. 정책의 성적은 보지 않는다."""
import sys

import numpy as np
import pytest

from paving_flatten import planner, sand_sim as sim
from paving_flatten.evaluate import WALLS


def parts():
    torch = pytest.importorskip("torch")                                       # 파일 맨 위에서 건너뛰면 ROS 시험 도구가 폴더 전체를 건너뛴다
    from paving_flatten import ppo, sand_torch as st
    torch.manual_seed(0)
    return torch, ppo, st


def codes(torch, ppo, n, dtype=None):
    """무작위 정책 출력. 25 mm 이상인 것만."""
    s, e = torch.randint(ppo.GRID[0] * ppo.GRID[1], (2, 4 * n))
    ok = (ppo.middle(s) - ppo.middle(e)).norm(dim=1) >= ppo.SHORT
    return s[ok][:n], e[ok][:n], torch.randn(n, 4, dtype=dtype).clamp(-2.9, 2.9)


def left(z):
    """learn.left 대신 쓰는 함수. 합격한 지도는 0, 나머지는 1 이상."""
    import torch
    from paving_flatten import sand_torch as st
    worst = st.score(z)[1]
    return torch.where(worst <= planner.STOP, 0.0, 1 + worst)


def test_f14_1_code():
    torch, ppo, st = parts()
    code, height = codes(torch, ppo, 200, torch.float64), torch.full((200,), 25.0, dtype=torch.float64)
    acts = ppo.decode(code, height)
    assert acts[:, 4].abs().max() <= 90 and len(acts) == 200
    for x, y in zip(code, ppo.encode(acts, height)):
        assert (x - y).abs().max() <= 1e-4

    z = torch.tensor(np.stack([sim.terrain(np.random.default_rng(k), 24.0) for k in range(10)])).repeat(20, 1, 1)
    p = st.Gravel(sim.Params(), 200, dtype=torch.float64)
    want, a = st.sweep(z, acts, p)[0], st.limit(acts, p)
    assert (want - z).abs().amax((1, 2)).median() > 1                          # 지형이 실제로 바뀐 쓸기
    steps = (a[:, 2:4] - a[:, :2]).norm(dim=1) / sim.STEP
    use = (steps - steps.round()).abs() > 1e-6                                 # 정확한 배수면 반올림에 따라 계산 걸음이 하나 달라진다
    assert use.sum() >= 150
    for axis in (0, 1):
        z2, code2 = ppo.flip(z, code, axis)
        assert (st.sweep(z2, ppo.decode(code2, height), p)[0].flip(axis + 1) - want)[use].abs().max() <= 0.01


def test_f14_2_limits():
    torch, ppo, st = parts()
    B, rng = 60, np.random.default_rng(0)
    z = torch.tensor(np.stack([planner.rough(sim.terrain(np.random.default_rng(k), rng.uniform(19, 28)), rng.uniform(2, 12)) for k in range(B)]), dtype=torch.float32)
    beds = st.Beds(z, WALLS, [sim.Params(dig=rng.uniform(0.5, 3.5)) for _ in range(B)])
    acts = ppo.decode(codes(torch, ppo, B), z.mean((1, 2)) + beds.p.dig - torch.linspace(-2, 8, B))    # 뒤로 갈수록 깊은 쓸기

    def values(a):
        calm = beds[:]
        calm.map = st.relax(beds.map, beds.p, floor=beds.floor, old=beds.map)
        low = a[:, 5:7].amin(1) - st.D.blade / 2 * torch.tan(torch.deg2rad(a[:, 7].abs()))
        return low, st.sweep(beds.z, a, beds.p)[1], beds.push(a).amount()[1] - calm.amount()[1]

    first, new = st.limit(acts, beds.p), ppo.safe(beds, acts)
    low, push, lost = values(first)
    fine = (low >= 17) & (push <= 15) & (lost <= 0.1)
    assert (low < 17).any() and (push > 15).any() and (lost > 0.1).any() and 5 <= fine.sum() <= B - 5  # 세 한도를 넘는 쓸기와 넘지 않는 쓸기가 모두 있음
    assert (new[fine] == first[fine]).all() and (new[~fine, 5:7] > first[~fine, 5:7]).all()
    assert (new[:, [0, 1, 2, 3, 4, 7]] == first[:, [0, 1, 2, 3, 4, 7]]).all()                           # 높이만 바꾼다
    low, push, lost = values(new)
    assert low.min() >= 17 - 1e-4 and push.max() <= 15 and lost.max() <= 0.1
    assert st.fits(new, beds.p).all() and (st.limit(new, beds.p) - new).abs().max() <= 1e-4


def test_f14_3_env():
    torch, ppo, _ = parts()
    env = ppo.Env(np.stack([ppo.ground(1_000_000 + k) for k in range(3)]), 3, left, "cpu")
    first, real = env.togo.clone(), [sim.Params(**{k: float(getattr(env.beds.p, k)[i]) for k in env.beds.p.keys}) for i in range(3)]
    total, ends = torch.zeros(3), {}
    for t in range(1, ppo.LAST + 1):
        if t == 3:
            env.beds.map[0, env.beds.r:-env.beds.r, env.beds.r:-env.beds.r] = 24.0                      # 0번 지형은 평평하게 만들어 합격시킨다
        code = codes(torch, ppo, 3)
        if t == 3:
            code[2][0, 1:3] = 20.0                                             # 자갈에 닿지 않는 쓸기
        before = env.beds.map.numpy().astype(float)
        r, done, flat = env.step(code)
        for i in range(3):
            if i not in ends:
                bed = sim.Bed(before[i][env.beds.r:-env.beds.r, env.beds.r:-env.beds.r], WALLS, real[i])
                bed.map = np.maximum(before[i], bed.floor)                     # 32비트로 저장된 벽 높이가 1e-6 mm 낮을 수 있다
                assert np.abs(bed.push(env.acts[i].numpy()).map - env.beds.map[i].numpy()).max() <= 0.1
                total[i] += r[i]
                if done[i]:
                    ends[i] = t, bool(flat[i]), float(env.togo[i]), float(env.lost[i])
    assert ends[0][:3] == (3, True, 0.0) and {ends[1][:2], ends[2][:2]} == {(15, False)}
    for i, (n, flat, togo, lost) in ends.items():
        assert float(total[i]) == pytest.approx(float(first[i]) - n - 10 * lost - (0 if flat else 10 + togo), abs=1e-3)
    env.new(torch.tensor([1]))
    assert env.n.tolist() == [15, 0, 15] and env.lost[1] == 0 and float(env.dig[1]) == pytest.approx(sim.Params().dig)


def test_f14_4_probability():
    torch, ppo, _ = parts()
    net, z, n = ppo.Policy(), 3 * torch.randn(300, *sim.SHAPE), torch.randint(15, (300,)).float()
    with torch.no_grad():
        code, logp, spread, value = net(z, n)
        same, again, _, _ = net(z, n, code)
        best = net(z, n, greedy=True)[0]
    assert all((x == y).all() for x, y in zip(code, same)) and (logp - again).abs().max() <= 1e-4
    assert spread.shape == value.shape == (300,) and torch.isfinite(spread).all()
    for s, e, _ in (code, best):
        assert (ppo.middle(s) - ppo.middle(e)).norm(dim=1).min() >= 25


def test_f14_5_runs_to_the_end(tmp_path, monkeypatch):
    torch, ppo, st = parts()
    from paving_flatten import learn
    rng = np.random.default_rng(0)
    (tmp_path / "data").mkdir()
    for k in range(12):                                                        # learn play 의 기록과 같은 모양. 값은 무작위
        z = np.stack([sim.terrain(rng, 0.0) for _ in range(3)])
        np.savez(tmp_path / "data" / f"{k}.npz", z=z.astype(np.float16), mean=np.full(3, 24.0), amount=np.zeros((3, 2)), acts=planner.candidates(rng, 26.0, 2), flat=k != 1, real=[2.0, 32, 14, 2.5])

    def run(*args, what=ppo):
        monkeypatch.setattr(sys, "argv", [what.__name__, *map(str, args)])
        what.main()

    run("fit", "--out", tmp_path / "left", "--data", tmp_path / "data", "--epochs", 1, what=learn)
    run("imitate", "--out", tmp_path / "a", "--data", tmp_path / "data", "--epochs", 1)
    run("train", "--out", tmp_path / "b", "--start", tmp_path / "a/imitate.pt", "--left", tmp_path / "left/net.pt", "--strokes", 8, "--beds", 4, "--steps", 2, "--pool", 4, "--check", 2, "--jobs", 1)
    old, new = (torch.load(tmp_path / f, weights_only=True) for f in ("a/imitate.pt", "b/last.pt"))
    assert any((old[k] != new[k]).any() for k in old) and all(torch.isfinite(v).all() for v in new.values())

    acts, _, _ = planner.run(sim.Bed(planner.rough(sim.terrain(rng, 24.0), 8.0), WALLS), lambda b: b.z + rng.normal(0, 0.3, sim.SHAPE), WALLS, rng, 2, pick=ppo.picker(tmp_path / "b/ppo.pt", WALLS))
    a = np.array(acts)
    assert a.shape == (2, 8) and (a[:, 5:7].min(1) - 37.5 * np.tan(np.radians(np.abs(a[:, 7]))) >= 17 - 1e-4).all() and np.abs(sim.limit(a) - a).max() <= 1e-4
