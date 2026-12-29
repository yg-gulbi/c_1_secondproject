"""F16-5. 장비와 분리된 F15 로봇에서 상주 정책, 정지 촬영, 기록, 중단 순서를 확인한다."""
import json
import time
from types import SimpleNamespace

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("dsr_msgs2.srv")
pytest.importorskip("onrobot_rg_msgs.srv")
from test_flatten_node import EDGE, STRAIGHT, VIEW, Z, Robot, grips, mock_overview, run
from world import AREA, HANDEYE, World
from paving_flatten import flatten_node as node, lookahead, sand_sim as sim


class Worker:
    enabled, device, ready_time = True, "cuda", 0.0

    def __init__(self, *args):
        self.calls = []

    def call(self, op, z, n, p, *args, **kwargs):
        self.calls.append(op)
        if op == "map":
            return Z.copy()
        if op == "preview":
            return dict(order=[0], scores=[1., None, None, None], acts=[EDGE[n].tolist()] * 4)
        if op == "verify":
            assert np.allclose(args[1], EDGE[n])
        return EDGE[n].copy()

    def fit(self, before, after, act, p):
        return p.dig

    def close(self):
        self.calls.append("close")


def pipeline(tmp_path, monkeypatch, **kw):
    worker = Worker()
    monkeypatch.setattr(node, "Accelerator", lambda *a: worker)
    path = tmp_path / "fake.pt"
    path.touch()
    more = dict(policy=str(path), pipeline="true", **kw.pop("more", {}))
    code, robot, log = run(tmp_path, monkeypatch, acts=None, more=more, **kw)
    assert worker.calls[-1] == "close"
    return code, robot, log, worker.calls


def test_f16_5_two_strokes_and_recording(tmp_path, monkeypatch):
    class MovingRobot(Robot):
        def on_check(self, q, r):
            # 가상 로봇은 응답 한 번에 2 mm씩 움직인다. 쓸기 중에는 보간 속도 한도 안으로 맞춘다.
            if self.goal and self.pose[2] < 80 and self.pose[1] > -190:
                time.sleep(.025)
            super().on_check(q, r)

    # 모의 카메라는 모든 위치에서 인도 전체를 본다. 첫 촬영만 전 구역과 벽을 확인시킨다.
    see = node.Flatten.see
    def photo(self, name):
        area, z, info, got = see(self, name)
        info.update(T_color_cloud_from="카메라 공장 보정값")
        if name == "map_1_end":
            info.update(bed_faces=[[.5, .5]] * 3, bed_shift=[0.] * 3)
        if name == "map_2_end":
            info.update(missing=.01)
        return area, z, info, got
    monkeypatch.setattr(node.Flatten, "see", photo)
    monkeypatch.setattr(lookahead, "covers", lambda *args: True)
    monkeypatch.setattr(lookahead, "match", lambda *args: True)
    code, robot, log, calls = pipeline(tmp_path, monkeypatch, kind=MovingRobot)
    assert code == 0 and grips(robot) == ["450", "c", "450"], log
    assert "VIEW 이동 생략" in log and "VIEW에서 측정" in log
    assert "map" in calls and calls.count("preview") == 2 and "verify" in calls and calls.count("pick") == 1
    assert np.allclose(robot.pose, VIEW, atol=.01)
    folder = next((tmp_path / "out").glob("*/robot.csv")).parent
    rankings = [json.loads(row) for row in (folder / "live_1/candidates.jsonl").read_text().splitlines()]
    assert rankings[0]["observed"] == 0 and rankings[1]["observed"] > 0
    for i in (1, 2):
        for prefix in ("result", "plan"):
            assert all((folder / f"{prefix}_{i}.{ext}").is_file() for ext in ("json", "npz", "png"))
    assert np.allclose(json.loads((folder / "result_2.json").read_text())["act"][:4], robot.act[:4], atol=.8)


def test_f16_5_interrupted_during_sweep(tmp_path, monkeypatch):
    code, robot, log, calls = pipeline(tmp_path, monkeypatch, hit=21.)
    assert code == 1 and robot.calls[-1] == ("stop", 1) and grips(robot) == ["450", "c"], log
    assert "힘이 21.0 N" in log and "verify" not in calls


def test_f18_2_absolute_pipeline(tmp_path, monkeypatch):
    """선계획·비동기 저장을 켠 경우도 VIEW로 돌아가 실측하고, 계획과 같은 명령 경로를 기록한다."""
    mock_overview(monkeypatch)
    monkeypatch.setattr(lookahead, "covers", lambda *_: pytest.fail("VIEW 복귀 생략 시도"))
    monkeypatch.setattr(Worker, "call", lambda self, op, *a, **kw: STRAIGHT.copy() if op == "pick" else Z.copy())
    code, robot, log, _ = pipeline(tmp_path, monkeypatch, last=1, more=dict(absolute="true", frames=5))
    assert code == 0 and "BASE 계획 실행 후 VIEW" in log, log
    folder = next((tmp_path / "out").glob("*/robot.csv")).parent
    plan = json.loads((folder / "plan_1.json").read_text())
    assert json.loads((folder / "result_1.json").read_text())["act"] == plan["act"]
    assert plan["gripper_poses"] == [c[1] for c in robot.calls if c[0] == "line" and c[1][1] > -190 and c[1][2] < 80]
    assert (folder / "map_1/wall_view.npz").is_file() and np.allclose(robot.pose, VIEW, atol=.01)


def test_f16_5_planning_does_not_move(tmp_path, monkeypatch):
    code, robot, log, calls = pipeline(tmp_path, monkeypatch, more=dict(go="false"))
    assert code == 0 and calls == ["pick", "close"] and not robot.calls, log


def test_f16_5_bad_preview_uses_new_measurement(tmp_path):
    def call(op, z, n, p, *args):
        assert z is Z
        if op == "verify":
            return np.full(8, np.nan)
        return EDGE[0]
    path = tmp_path / "fake.pt"
    path.touch()
    stub = SimpleNamespace(policy=path, out=tmp_path, worker=SimpleNamespace(enabled=True, call=call),
                           options={0: EDGE[1]}, log=lambda msg: None)
    assert np.array_equal(node.Flatten.choose(stub, Z, 1, sim.Params()), EDGE[0])


def test_f16_3_camera_receives_cloud_on_separate_executor(tmp_path):
    """가상 점군의 시각에 해당하는 자세로 변환한다. 서비스 호출은 없다."""
    rclpy.init(args=[])
    world = World(Z)
    he = tmp_path / "handeye.npy"
    np.save(he, HANDEYE)
    info = dict(handeye=str(he), T_color_cloud=np.eye(4), T_color_cloud_from="카메라 공장 보정값",
                z_max=45., cloud_frame="f5_depth")
    live = lookahead.LiveSweep(Worker(), tmp_path, 1, AREA, info, Z, EDGE[0], sim.Params(), World.points, False)
    try:
        live.start()
        end = time.monotonic() + 5
        while time.monotonic() < end and not list(live.folder.glob("cloud_*.npz")):
            live.history.append((time.time(), VIEW))
            rclpy.spin_once(world, timeout_sec=.01)
    finally:
        live.close()
        world.destroy_node()
        rclpy.shutdown()
    assert live.frames > 0 and not live.messages, list(live.messages)
    with np.load(live.folder / "cloud_0001.npz") as d:
        assert np.allclose(d["T_base_cloud"], lookahead.posx_to_matrix(VIEW) @ HANDEYE)
        assert len(d["points"]) > 100


def test_f16_5_incomplete_view_falls_back_without_waiting(monkeypatch):
    def missing(name):
        raise stroke.PartialMap("모서리 결측")
    stroke = node.stroke_node
    stub = SimpleNamespace(see=missing)
    monkeypatch.setattr(node.time, "sleep", lambda seconds: None)
    assert node.Flatten.shoot(stub, "edge", None, at_end=True) is None


def test_f16_5_new_pose_during_warmup_never_starts():
    poses = iter([VIEW, [VIEW[0] + 2, *VIEW[1:]]])
    stub = SimpleNamespace(holding=False, start=True, find=False, each=False, pipeline=True, batch=1,
                           joints=np.array(VIEW), check=lambda *a, **k: next(poses),
                           prepare=lambda: None, log=lambda _: None,
                           declare_parameter=lambda _, value: SimpleNamespace(value=value))
    with pytest.raises(RuntimeError, match="준비 중"):
        node.Flatten.run(stub)
