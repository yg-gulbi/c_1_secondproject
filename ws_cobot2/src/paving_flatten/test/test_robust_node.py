"""F22-2·3. 모의 로봇에서 일괄 쓸기 순서, 촬영 횟수와 중단을 확인한다."""
import io
import json

import numpy as np
import pytest

from test_flatten_node import Robot, STRAIGHT, VIEW, grips, run, sent
from paving_flatten import flatten_node, robust, stroke_node


def fixed_plan(monkeypatch, count=2):
    """실행 시험에서만 계획 길이를 고정한다. 실제 지도는 시험용 카메라로 받는다."""
    limits = []

    def plan(z, p, limit, check, *, seed=0):
        limits.append(limit)
        actions = (STRAIGHT, STRAIGHT[[2, 3, 0, 1, 4, 6, 5, 7]])[:min(limit, count)]
        bed = robust.sim.Bed(z, robust.WALLS, p)
        for act in actions:
            bed = bed.push(act)
        return robust.Path((bed,), actions), {}

    monkeypatch.setattr(robust, "plan", plan)
    return limits


@pytest.mark.parametrize("case", ["plan", "run", "deny", "force"])
def test_f22_2_batch(tmp_path, monkeypatch, case):
    limits = fixed_plan(monkeypatch)
    monkeypatch.setattr("sys.stdin", io.StringIO("n\n"))
    more = dict(mode="robust", go="false" if case == "plan" else "true")
    code, w, log = run(tmp_path, monkeypatch, acts=None, last=2, each=case == "deny",
                       more=more, hit=21. if case == "force" else 0.)
    assert limits == [2], log
    folder = next((tmp_path / "out").glob("*/robot.csv")).parent
    plan = json.loads((folder / "robust_0.json").read_text())
    assert len(plan["actions"]) == len(plan["gripper_poses"]) == 2
    maps = {d.name for d in folder.glob("map_*") if d.is_dir()}
    if case == "run":
        assert code == 0 and maps == {"map_0", "map_2"}, log
        assert sent(w) == [pose for pair in plan["gripper_poses"] for pose in pair]
        assert grips(w) == ["450", "c", "450"] and np.allclose(w.pose, VIEW, atol=.01)
    elif case == "force":
        assert code == 1 and "힘이 21.0 N" in log and w.calls[-1] == ("stop", 1), log
        assert grips(w) == ["450", "c"] and sent(w) == plan["gripper_poses"][0]
    else:
        assert code == 0 and not w.calls and maps == {"map_0"}, log
        if case == "deny":
            assert "승인 답 'n'" in log


def test_f22_2_remaining_budget(tmp_path, monkeypatch):
    limits = fixed_plan(monkeypatch, count=1)
    code, w, log = run(tmp_path, monkeypatch, acts=None, last=2, more=dict(mode="robust"))
    assert code == 0 and limits == [2, 1] and len(sent(w)) == 4, log
    assert grips(w) == ["450", "c", "450"]


@pytest.mark.parametrize("move", [False, True])
def test_f22_2_planner(tmp_path, monkeypatch, move):
    """경사진 모의 작업대를 촬영해 실제 계획기를 호출한다. 정책 파일은 필요 없다."""
    monkeypatch.setattr(robust, "ITERS", 2)

    class Slope(Robot):
        def __init__(self, z):
            super().__init__(np.broadcast_to(np.linspace(26., 19., len(z))[:, None], z.shape).copy())

    monkeypatch.setattr("sys.stdin", io.StringIO("y\ny\n"))
    code, w, log = run(tmp_path, monkeypatch, kind=Slope, acts=None, last=2, each=True,
                       more=dict(mode="robust", go=str(move).lower()))
    assert code == 0, log
    folder = next((tmp_path / "out").glob("*/robust_0.json")).parent
    plan = json.loads((folder / "robust_0.json").read_text())
    assert len(plan["cases"]) == len(robust.CASES) == 12
    assert plan["search"]["attempts"] == 2
    assert plan["score"] == pytest.approx(np.mean([r["cost"] for r in plan["cases"]]))
    assert plan["score"] < plan["search"]["empty_J"]
    with np.load(folder / "robust_0.npz") as maps:
        assert maps["predictions"].shape == (12, *maps["before"].shape)
        for z, row in zip(maps["predictions"], plan["cases"]):
            assert np.std(z[1:-1, 1:-1]) == pytest.approx(row["sigma_mm"])
    assert 1 <= len(plan["actions"]) == len(plan["gripper_poses"]) <= 2
    if move:
        planned = [pose for pair in plan["gripper_poses"] for pose in pair]
        assert sent(w)[:len(planned)] == planned and log.count("승인 답 'y'") == len(sent(w)) // 2
        assert (folder / f"map_{len(plan['actions'])}").is_dir()
        if len(plan["actions"]) == 2:
            assert not (folder / "map_1").exists()
    else:
        assert not w.calls, log


def test_f22_3_unreachable(tmp_path, monkeypatch):
    limits = fixed_plan(monkeypatch)
    go = flatten_node.Flatten.go

    def unreachable(self, pose):
        if pose[1] > -190:
            raise stroke_node.Late("시험용 도달 불가")
        return go(self, pose)

    monkeypatch.setattr(flatten_node.Flatten, "go", unreachable)
    code, w, log = run(tmp_path, monkeypatch, acts=None, more=dict(mode="robust"))
    assert code == 1 and limits == [2] and not sent(w) and "시험용 도달 불가" in log, log


def test_f22_3_no_valid_action(tmp_path, monkeypatch):
    limits = fixed_plan(monkeypatch, count=0)
    code, w, log = run(tmp_path, monkeypatch, acts=None, more=dict(mode="robust"))
    assert code == 1 and limits == [2] and not w.calls, log


@pytest.mark.parametrize("more,why", [(dict(mode="unknown"), "mode"),
                                      (dict(mode="robust", pipeline="true"), "pipeline"),
                                      (dict(mode="robust", clear=-1.), "clear"),
                                      (dict(mode="robust", blade_side="[12.0, 0.0]"), "blade_side")])
def test_f22_3_invalid_mode(tmp_path, monkeypatch, more, why):
    code, w, log = run(tmp_path, monkeypatch, more=more)
    assert code == 1 and not w.calls and why in log, log
