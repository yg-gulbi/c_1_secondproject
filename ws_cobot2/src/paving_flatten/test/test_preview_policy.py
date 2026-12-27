"""F16-1, F16-4 상주 정책과 선계획. 로봇 없이 시험한다."""
import json
import sys

import numpy as np
import pytest

from paving_flatten import choose, planner, sand_sim as sim
from paving_flatten.evaluate import WALLS


@pytest.fixture
def policy(tmp_path):
    torch = pytest.importorskip("torch")
    from paving_flatten import ppo, preview_policy
    torch.manual_seed(1)
    path = tmp_path / "test.pt"
    torch.save(ppo.Policy().state_dict(), path)
    return path, preview_policy


def test_f16_1_reuse_and_flip(policy, monkeypatch, capsys):
    """벽이 서로 다른 네 방향 모두 기존 choose와 똑같다. 가중치는 한 번만 읽는다."""
    path, module = policy
    monkeypatch.setattr(module.torch.cuda, "is_available", lambda: False)
    z, p = sim.terrain(np.random.default_rng(7), 19.), sim.Params(clear=2.4, dig=2.2)
    data = path.with_suffix(".npz")
    monkeypatch.setattr(sys, "argv", ["choose", str(path), str(data)])
    expected = []
    for flip in range(4):
        np.savez(data, z=z, n=3, clear=p.clear, dig=p.dig, flip=flip)
        choose.main()
        expected.append(json.loads(capsys.readouterr().out))

    session = module.PolicySession(path)
    assert session.device == "cpu"
    path.unlink()
    session.warmup(z, 3, p)
    for flip, want in enumerate(expected):
        np.testing.assert_array_equal(session.pick(z, 3, p, flip), want)


def test_f16_4_recheck_each_wall_and_depth(policy, monkeypatch):
    """선계획을 새 지도에서 다시 검사하고 0.02 mm 보정은 중복하지 않는다."""
    path, module = policy
    session = module.PolicySession(path, "cpu")
    z, p = sim.terrain(np.random.default_rng(1), 18.), sim.Params(dig=1.3)
    act = [90., 40., 118., 40., 0., 27.02, 27.02, 1.]
    safe, observed = module.ppo.safe, []

    def checked(beds, acts):
        r, floor = beds.r, beds.floor[0]
        walls = floor[[1, -2, r, r], [r, r, 1, -2]].tolist()
        observed.append((walls, beds.z[0].numpy(), beds.p.dig.item()))
        return safe(beds, acts)

    monkeypatch.setattr(module.ppo, "safe", checked)
    for flip, indices in enumerate(([0, 1, 2, 3], [1, 0, 2, 3], [0, 1, 3, 2], [1, 0, 3, 2])):
        checked_act = session.verify(z, 1, p, flip, act)
        np.testing.assert_allclose(checked_act, act, rtol=0, atol=1e-6)
        walls, actual, dig = observed[flip]
        np.testing.assert_allclose(walls, WALLS[indices])
        np.testing.assert_allclose(actual, z[::(-1 if flip & 1 else 1), ::(-1 if flip & 2 else 1)])
        assert dig == pytest.approx(p.dig)
    low = [*act[:5], 9., 9., 0.]
    raised = session.verify(z, 1, p, 3, low)
    assert raised[5:7].min() >= module.ppo.LOWEST + 0.02
    assert low[5:7] == [9., 9.]


@pytest.mark.parametrize("device", ["cpu", "cuda"])
def test_f16_4_preview_and_fit(policy, device):
    path, module = policy
    if device == "cuda" and not module.torch.cuda.is_available():
        pytest.skip("CUDA가 없음")
    session = module.PolicySession(path, device)
    z, p = sim.terrain(np.random.default_rng(2), 19.), sim.Params(clear=2.4, dig=2.4)
    preview = session.preview(z, 3, p)
    json.dumps(preview, allow_nan=False)
    order, acts, scores = (preview[k] for k in ("order", "acts", "scores"))
    assert np.shape(acts) == (4, 8) and len(scores) == 4
    assert sorted(order) == ([0] if device == "cpu" else [0, 1, 2, 3])
    assert order == sorted((i for i in range(4) if scores[i] is not None), key=scores.__getitem__)
    bed = sim.Bed(z, WALLS, p)
    for i in order:
        actual = bed.push(acts[i]).z
        assert scores[i] == pytest.approx(planner.score(actual)[1], abs=0.01)
    act = np.array([95., 40., 131., 40., 0., 20., 20., 0.])
    assert session.fit(z, bed.push(act).z, act, p) == pytest.approx(p.dig)


def test_f16_4_bad_input(policy):
    path, module = policy
    session = module.PolicySession(path, "cpu")
    z, p = np.full(sim.SHAPE, 21.), sim.Params()
    with pytest.raises(ValueError):
        session.pick(z, 0, p, -1)
    with pytest.raises(ValueError):
        session.verify(z, 0, p, 0, [np.nan] * 8)
    with pytest.raises(ValueError):
        session.verify(z, 0, p, 0, [90., 40., 118., 40., 0., 22., 22., 90.])
    with pytest.raises(ValueError):
        session.verify(z, 0, p, 0, [90., 40., 118., 40., 0., 1e45, 22., 0.])
    with pytest.raises(ValueError):
        session.preview(z[:, :-1], 0, p)
    z[0, 0] = np.inf
    with pytest.raises(ValueError):
        session.preview(z, 0, p)
