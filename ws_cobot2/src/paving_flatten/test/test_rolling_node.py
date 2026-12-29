"""F24-3. 격리된 ROS 모의 로봇에서 부분 관측, 전체 촬영, 정지 조건을 확인한다."""
import json
from types import SimpleNamespace

import numpy as np
import pytest

from test_flatten_node import Robot, VIEW, grips, run, sent
from paving_flatten import flatten_node, planner, rolling, sand_sim as sim


@pytest.mark.parametrize("missing", [False, True])
def test_f24_2_ten_strokes(tmp_path, monkeypatch, missing):
    """10회 동안 5회 단위로 정지 측정하고, 추가 촬영해도 횟수를 초기화하지 않는다."""
    seen, planned, logs = [], [], []
    z0 = np.full(sim.SHAPE, 24.)
    act = np.array([20., 40., 260., 40., 0., 25., 25., 0.])
    middle, _ = rolling.track(act)
    node = SimpleNamespace(max_strokes=10, clear=2.4, view=VIEW, out=tmp_path, log=logs.append,
                           go=lambda _, speed: None, note=lambda fn, *a, **k: fn(*a, **k),
                           spilled=lambda *args: None, reference=None)

    def look(name, last=None):
        seen.append(name)
        node.measured = z0.copy()
        return None, z0.copy(), {}, 0, name

    def one(n, z, area, p):
        planned.append((n, p.dig, z.copy()))
        obs = z0.copy()
        if n < 2:
            obs[middle] = 21.6
        obs[0] = np.nan
        node.live = SimpleNamespace(finish=lambda: None if missing and n == 1 else obs, messages=[], frames=1,
                                    prediction=z0 + .5, timeline=[])
        return act

    node.look, node.one = look, one
    monkeypatch.setattr(planner, "flat", lambda *args: False)
    monkeypatch.setattr(rolling, "stopped", lambda *args: SimpleNamespace(z=z0[2:-2,2:-2]))
    flatten_node.Flatten.rolling_loop(node)
    assert seen == (["map_0", "map_2", "map_5", "map_10"] if missing else ["map_0", "map_5", "map_10"])
    assert [n for n, _, _ in planned] == list(range(10))
    assert [dig for _, dig, _ in planned] == pytest.approx([2.9] + [3.4] * 9)
    assert np.all(planned[1][2][middle] == 21.6) and np.all(planned[1][2][0] == 24.5)
    with np.load(tmp_path / "rolling_2.npz") as result:
        assert np.isnan(result["before"][0]).all() and np.isnan(result["estimated"])
    assert np.array_equal(planned[5][2], z0)


def test_f24_3_camera_after_lift(tmp_path, monkeypatch):
    """모의 카메라가 공장 보정에 해당하는 단위 변환을 보낸다. 실제 점군 콜백을 거친다."""
    see = flatten_node.Flatten.see
    def photo(self, name):
        area, z, info, got = see(self, name)
        info["T_color_cloud_from"] = "카메라 공장 보정값"
        return area, z, info, got

    monkeypatch.setattr(flatten_node.Flatten, "see", photo)
    class SpeedRobot(Robot):
        def on_line(self, q, r):
            self.calls.append(("speed", list(q.pos), q.vel[0], q.acc[0]))
            super().on_line(q, r)

    code, robot, log = run(tmp_path, monkeypatch, kind=SpeedRobot, more=dict(mode="rolling", max_strokes=2))
    assert code == 0, log
    folder = next((tmp_path / "out").glob("*/robot.csv")).parent
    # F24-5. 실제 전달한 위치별 속도와 가속도를 검사한다.
    moves = [c[1:] for c in robot.calls if c[0] == "speed"]
    (folder / "speeds.json").write_text(json.dumps(moves))
    for step in (1, 2):
        start, end = json.loads((folder / f"plan_{step}.json").read_text())["gripper_poses"]
        i = next(j for j, move in enumerate(moves) if move[0] == start)
        assert moves[i+1][0] == end
        assert [move[1] for move in moves[i-2:i+3]] == [200., 200., 10., 30., 200.]
        assert [move[2] for move in moves[i-2:i+3]] == [400., 400., 20., 60., 400.]
    assert next(m[1] for m in moves[i+3:] if np.allclose(m[0], VIEW)) == 200.
    with np.load(folder / "rolling_1.npz") as data:
        assert not data["full"] and np.isfinite(data["observed"]).sum() > 150, log
        assert len(data["progress"]) > 2 and (np.diff(data["progress"][:,1]) > 0).all()
        assert np.isnan(data["observed"][:2]).all()
        assert np.isfinite(data["next_map"]).all()
    assert not (folder / "map_1").exists() and (folder / "map_2").is_dir()
    assert list((folder / "live_1").glob("cloud_*.npz"))


def test_f24_3_two_strokes_with_one_intermediate_observation(tmp_path, monkeypatch):
    """첫 쓸기 후 전체 촬영 없이 관측값으로 두 번째 동작을 계획하고 종료 시 전체를 본다."""
    observed = []

    def finish(self):
        grid = self.z.copy()
        grid[80:90, 16:24] -= .2
        observed.append(grid.copy())
        return grid

    monkeypatch.setattr(rolling.RollingSweep, "start", lambda self: None)
    monkeypatch.setattr(rolling.RollingSweep, "finish", finish)
    monkeypatch.setattr(planner, "flat", lambda *a, **kw: False)
    code, robot, log = run(tmp_path, monkeypatch, more=dict(mode="rolling", max_strokes=2))
    assert code == 0 and observed, log
    folder = next((tmp_path / "out").glob("*/robot.csv")).parent
    assert {p.name for p in folder.glob("map_*") if p.is_dir()} == {"map_0", "map_2"}, log
    assert all((folder / f"rolling_{i}.npz").is_file() for i in (1, 2))
    with np.load(folder / "plan_2.npz") as plan:
        np.testing.assert_allclose(plan["before"][80:90, 16:24], observed[0][80:90, 16:24], atol=1e-5)
    plans = [json.loads((folder / f"plan_{i}.json").read_text()) for i in (1, 2)]
    assert sent(robot) == [pose for plan in plans for pose in plan["gripper_poses"]]
    assert grips(robot) == ["450", "c", "450"] and np.allclose(robot.pose, VIEW, atol=.01)


@pytest.mark.parametrize("case", ["plan", "force", "limit"])
def test_f24_3_motion_guards(tmp_path, monkeypatch, case):
    """계획 전용과 10회 초과 설정은 무동작, 힘 초과는 반납 없이 제자리 정지."""
    more = dict(mode="rolling", go="false" if case == "plan" else "true",
                max_strokes=11 if case == "limit" else 2)
    code, robot, log = run(tmp_path, monkeypatch, last=15, more=more, hit=21. if case == "force" else 0.)
    folder = next((tmp_path / "out").glob("*/robot.csv")).parent
    assert not (folder / "plan_2.json").exists()
    if case == "plan":
        assert code == 0 and not robot.calls and (folder / "plan_1.json").is_file(), log
    elif case == "limit":
        assert code == 1 and not robot.calls and "max_strokes" in log, log
    else:
        assert code == 1 and "힘이 21.0 N" in log and robot.calls[-1] == ("stop", 1), log
        assert grips(robot) == ["450", "c"] and not (folder / "map_1").exists()
