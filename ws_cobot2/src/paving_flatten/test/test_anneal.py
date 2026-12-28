"""F23-2. 제안의 경계와 채택, 거부, 중단 후의 상태를 따로 검증한다."""
from types import SimpleNamespace

import numpy as np
import pytest

from paving_flatten import anneal, sand_sim as sim

P = sim.Params(clear=2.4, half_thick=3.4)
A = np.array([90., 35., 175., 45., 60., 24., 26., 0.])
B = np.array([100., 40., 140., 40., 0., 24., 24., 0.])


class Draw:
    def __init__(self, op, *indices):
        self.op, self.indices = op, iter(indices)

    def random(self):
        return self.op

    def integers(self, n):
        i = next(self.indices)
        assert 0 <= i < n
        return i

    def choice(self, values):
        return values[0]


def state(*actions, cost=1.):
    return SimpleNamespace(actions=actions, cost=lambda: cost,
                           beds=(SimpleNamespace(z=np.full((2, 2), 20.)),))


@pytest.mark.parametrize("op,indices,changed", [
    (0., (0, 0, 0, 0), [0]), (.2, (0, 0, 1, 1), [3]),
    (.3, (0, 1, 0), [0, 2]), (.4999, (0, 2), [4]),
    (.50, (0, 0), [5, 6]), (.55, (0, 1, 0), [5]),
    (.6, (0, 1, 1), [6]), (.6499, (0, 2), [7])])
def test_changes(op, indices, changed):
    original = A.copy()
    i, tail = anneal.propose([state(), state(A), state(A, B)], 2, Draw(op, *indices), P, None)
    assert i == 0 and tail[1] is B
    assert list(np.flatnonzero(tail[0] != A)) == changed
    np.testing.assert_array_equal(A, original)


def test_count_limits_and_insertion_position():
    history = [state(), state(A), state(A, B)]
    assert anneal.propose(history, 2, Draw(.65, 1), P, None) == (1, ())
    assert anneal.propose(history[:2], 2, Draw(.79), P, None) is None
    assert anneal.propose(history, 2, Draw(.8), P, None) is None
    i, tail = anneal.propose(history, 3, Draw(.8, 1), P, lambda path, rng: path.actions[0])
    assert i == 1 and tail[0] is A and tail[1] is B


def test_range_guards():
    a = A.copy()
    a[4] = -89.
    assert anneal.propose([state(), state(a)], 1, Draw(.1, 0, 2), P, None) is None
    a[7] = -2.5
    assert anneal.propose([state(), state(a)], 1, Draw(.6, 0, 2), P, None) is None
    a[5:8] = [17., 18., 0.]
    assert anneal.propose([state(), state(a)], 1, Draw(.6, 0, 1, 0), P, None) is None


def test_best_prefix_and_uphill(monkeypatch):
    # 1→0.8 채택, 0.8→1 거부, 0.8→0.85 확률 채택. 마지막 상태보다 좋은 0.8을 반환한다.
    first = state(A)
    seen = []
    changes = iter([.8, 1., .85, None])

    def propose(history, *_):
        seen.append(history[-1].cost())
        return 1, (next(changes),)

    def advance(path, value):
        assert path is first
        return None if value is None else state(A, B, cost=value)

    monkeypatch.setattr(anneal, "propose", propose)
    best, stats = anneal.search([state(), first, state(A, B)], 2, Draw(.5), P, None, advance, 4, 60)
    assert seen == [1., .8, .8, .85]
    assert best.cost() == .8 and stats["best_at"] == 1
    assert (stats["attempts"], stats["evaluated"], stats["accepted"], stats["uphill"]) == (4, 3, 2, 1)


def test_cooling(monkeypatch):
    assert anneal.temperature(0, 60) == .1
    assert anneal.temperature(60, 60) == pytest.approx(.002)
    times = iter([5., 5., 35.])
    monkeypatch.setattr(anneal, "time", SimpleNamespace(monotonic=lambda: next(times)))
    monkeypatch.setattr(anneal, "propose", lambda *_: None)
    _, stats = anneal.search([state(), state(A)], 1, None, P, None, None, 2, 60)
    assert stats["attempts"] == 2
    assert stats["temperature"] == pytest.approx(.1 * (.002 / .1) ** .5)


def test_timeout_during_replay(monkeypatch):
    times = iter([0., 0., 1., 61.])
    monkeypatch.setattr(anneal, "time", SimpleNamespace(monotonic=lambda: next(times)))
    monkeypatch.setattr(anneal, "propose", lambda *_: (0, (B, A)))
    old = state(A, B)
    best, stats = anneal.search([state(), state(A), old], 2, Draw(0.), P, None,
                                lambda *_: state(B, cost=.1), 100, 60)
    assert best is old and stats["timed_out"] and stats["evaluated"] == 0


def test_clip_translation():
    a = sim.limit(np.array([8., 0., 110., 0., 0., 24., 24., 0.]), p=P)[0]
    # 이미 닿은 벽 쪽으로 평행 이동은 무효. X 방향은 양끝 모두 2.2 mm만 움직인다.
    assert anneal.propose([state(), state(a)], 1, Draw(.2, 0, 1, 1), P, None) is None
    _, (moved,) = anneal.propose([state(), state(a)], 1, Draw(.2, 0, 1, 0), P, None)
    np.testing.assert_allclose(moved[:4] - a[:4], [-2.2, 0, -2.2, 0])


def test_lower_cost_shorter_seed():
    short = state(A, cost=.8)
    best, stats = anneal.search([state(), short, state(A, B)], 2, None, P, None, None, 0, 60)
    assert best is short and stats["initial_J"] == 1.
