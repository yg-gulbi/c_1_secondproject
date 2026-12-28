"""F22-1. 한 장으로 정한 동작열을 모든 자갈 조건에서 같은 순서로 검증한다."""
from dataclasses import replace

import numpy as np
import pytest

from paving_flatten import robust, sand_sim as sim
from paving_flatten.evaluate import WALLS

P = sim.Params(clear=2.4)
A = np.array([80., 40., 110., 40., 0., 24., 24., 0.])
B = np.array([100., 40., 140., 40., 0., 24., 24., 0.])


def hill(delta=3.):
    z = np.full(sim.SHAPE, 20. - delta)
    z[:len(z) // 2] += 2 * delta
    return z


def allow(*_):
    return True


def test_f22_1_flat():
    path, rows = robust.plan(hill(0), P, 15, lambda *_: pytest.fail("평지에 쓸기 요청"))
    assert not path.actions and not rows


@pytest.mark.parametrize("z,p,n", [
    (hill().T, P, 1), (hill() * np.nan, P, 1), (hill(), replace(P, clear=-1), 1),
    (hill(), replace(P, dig=np.inf), 1), (hill(), P, 0), (hill(), P, 16)])
def test_f22_1_invalid(z, p, n):
    with pytest.raises(ValueError):
        robust.plan(z, p, n, lambda *_: pytest.fail("잘못된 입력으로 쓸기 요청"))


def test_f22_1_repeatable():
    path, rows = robust.plan(hill(), P, 1, allow, seed=7)
    again, history = robust.plan(hill(), P, 1, allow, seed=7)
    assert rows and rows == history and all(len(r["actions"]) == 1 for r in rows)
    np.testing.assert_array_equal(path.actions, again.actions)


def test_f22_1_worst_case(monkeypatch):
    # A는 기준에서 0.2 mm, 깊게 파면 2.5 mm. B는 항상 1.0 mm.
    def push(bed, act):
        err = (2.5 if bed.p.dig > P.dig else 0.2) if act[0] == A[0] else 1.
        return sim.Bed(hill(err), WALLS, bed.p)

    monkeypatch.setattr(robust, "_options", lambda *_: [A, B])
    monkeypatch.setattr(sim.Bed, "push", push)
    path, rows = robust.plan(hill(), P, 1, allow)
    assert len(rows) == 2 and rows[0]["cases"][0]["worst_mm"] < rows[1]["cases"][0]["worst_mm"]
    np.testing.assert_array_equal(path.actions, [B])


def test_f22_1_reject_one_case(monkeypatch):
    monkeypatch.setattr(robust, "_options", lambda *_: [A])
    path, rows = robust.plan(hill(), P, 1, lambda z, a, p: p.dig <= P.dig)
    assert not path.actions and not rows


def test_f22_1_accumulated_loss(monkeypatch):
    def push(bed, act):
        new = sim.Bed(20. + (bed.z - 20.) * 0.7, WALLS, bed.p)
        # 깊은 조건만 매회 0.06 mL 유실. 두 번째 누적량 0.12 mL는 한도 초과.
        new.map[0, 0] = bed.map[0, 0] + (15. if bed.p.dig > P.dig else 0.)
        return new

    monkeypatch.setattr(robust, "_options", lambda *_: [A])
    monkeypatch.setattr(sim.Bed, "push", push)
    path, rows = robust.plan(hill(), P, 2, allow)
    assert len(rows) == len(path.actions) == 1
    assert max(r["lost_mL"] for r in path.metrics()) == pytest.approx(0.06)


def test_f22_1_replay_two_strokes(monkeypatch):
    steps = iter(([A], [B]))
    monkeypatch.setattr(robust, "_options", lambda *_: next(steps))
    _, rows = robust.plan(hill(), P, 2, allow)
    assert rows[-1]["actions"] == [A.tolist(), B.tolist()]
    assert rows[-1]["travel_mm"] == pytest.approx(80.)  # 30 쓸기 + 10 이동 + 40 쓸기
    assert len(rows[-1]["cases"]) == len(robust.CASES)
    for (d, angle), row in zip(robust.CASES, rows[-1]["cases"]):
        p = replace(P, dig=P.dig + d, repose=angle)
        bed = sim.Bed(hill(), WALLS, p).push(A).push(B)
        rim, lost = bed.amount()
        assert row == pytest.approx(dict(dig_mm=p.dig, repose_deg=angle,
                                         worst_mm=robust.planner.score(bed.z)[1], rim_mL=rim, lost_mL=lost))
