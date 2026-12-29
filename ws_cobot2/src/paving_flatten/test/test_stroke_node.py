"""F5-1 ~ F5-6, F5-10 ~ F5-12, F5-14 ~ F5-16: docs/parts/flatten/one-stroke.md"""
import csv
import json
import os
import signal
import threading

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("dsr_msgs2.srv")
pytest.importorskip("onrobot_rg_msgs.srv")
from rclpy.executors import SingleThreadedExecutor

from paving_flatten import gripper, sand_sim as sim, stroke_node
from paving_flatten.site import Area
from test_height_map import PKG
from world import AREA, BED, HANDEYE, VIEW, World

Z = sim.terrain(np.random.default_rng(3), 22.5)
ACT = [60.0, 40.0, 200.0, 42.0, 40.0, 23.0, 23.5, 0.5]                  # 날을 비스듬히 두고 길이 방향으로


def run(tmp_path, monkeypatch, act=None, bed=BED, way="", **world):
    """노드를 처음부터 끝까지 실행한다. 반환 (종료 코드, 시험용 세계, 저장 폴더)."""
    np.save(tmp_path / "he.npy", HANDEYE)
    (tmp_path / "bed.json").write_text(json.dumps(bed))
    args = ["robot:=" + World.robot, "gripper:=" + World.hand, "topic:=" + World.points, "color_frame:=f5_color", "extrinsics:=/f5/extrinsics", f"handeye:={tmp_path}/he.npy", "area:=lower",
            f"site:={PKG}/config/site.json", f"out:={tmp_path}/out", *([f"bed:={tmp_path}/bed.json"] if bed else []), *([f"act:={act}"] if act else []), *([f"way:={way}"] if way else [])]
    rclpy.init(args=["--ros-args", *(x for a in args for x in ("-p", a))])
    monkeypatch.setattr(stroke_node.rclpy, "init", lambda **_: None)
    monkeypatch.setattr(stroke_node.rclpy, "try_shutdown", lambda: None)
    w, ex = World(Z, **world), SingleThreadedExecutor()
    ex.add_node(w)
    spin = threading.Thread(target=ex.spin)
    spin.start()
    try:
        code = stroke_node.main()
    finally:
        ex.shutdown()
        spin.join()
        w.destroy_node()
        monkeypatch.undo()
        rclpy.shutdown()
    return code, w, next((tmp_path / "out").iterdir())


def lines(w):
    return [np.array(c[1]) for c in w.calls if c[0] == "line"]


def test_f5_1_plan_only(tmp_path, monkeypatch):
    code, w, out = run(tmp_path, monkeypatch)
    assert code == 0 and not w.calls
    act = np.array(json.loads((out / "plan.json").read_text())["act"])
    assert sim.fits(act[None], p=sim.Params(clear=stroke_node.CLEAR))[0]
    assert {"plan.png", "plan.npz", "run.log", "before"} <= {p.name for p in out.iterdir()} and "act:=" in (out / "run.log").read_text()


def test_f5_2_whole_run(tmp_path, monkeypatch):
    code, w, out = run(tmp_path, monkeypatch, ACT, real=sim.Params(dig=2.2))
    assert code == 0, (out / "run.log").read_text()
    assert np.abs(w.act - ACT)[:4].max() <= 0.05 and np.abs(w.act - ACT)[4:].max() <= 0.05                   # 날끝이 실제로 지나간 길
    path = np.array(w.path)
    side = np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1) > 0.05
    low = side & (path[1:, 2] < stroke_node.TRAVEL - 0.01)
    assert low.sum() and (np.diff(np.flatnonzero(low)) == 1).all()                                           # 낮은 곳에서 옆으로 움직인 구간은 쓸기 하나뿐
    assert [c[1] for c in w.calls if c[0] == "grip"] == ["450", "c", "450"] and np.allclose(w.pose, VIEW, atol=0.01)
    result = json.loads((out / "result.json").read_text())
    assert abs(result["dig"] - 2.2) <= 0.3 and result["error_fitted"] < result["error_expected"] < result["error_unchanged"]
    rows = list(csv.DictReader(open(out / "robot.csv")))
    assert {"집기", "쓸기", "반납", "복귀"} <= {r["stage"] for r in rows} and "external_torque6" in rows[0]


def test_f5_3_force_stop(tmp_path, monkeypatch):
    code, w, out = run(tmp_path, monkeypatch, ACT, hit=31.0)
    assert code == 1 and w.calls[-1] == ("stop", 1) and "힘이 31.0 N" in (out / "run.log").read_text()
    assert lines(w)[-1][2] < 100                                                                              # 쓸기 자세에서 멈춤


@pytest.mark.parametrize("why, act, kw", [
    ("228 mm 가 아님", ACT, dict(length=280.0)), ("GripperDA_v1", ACT, dict(tcp="F1_V5_TCP")), ("대기 상태가 아님", ACT, dict(mode=0)),
    ("쥐고 있는 폭", ACT, dict(width=19.6)), ("좁음", [60.0, 40.1, 200.0, 40.1, 0.0, 23.0, 23.0, 0.0], {}),
    ("낮음", [*ACT[:5], 17.2, 18.0, 1.0], {}), ("경계를 카메라로 확인하지 않음", ACT, dict(bed=None))])
def test_f5_4_refuses(tmp_path, monkeypatch, why, act, kw):
    code, w, out = run(tmp_path, monkeypatch, act, **kw)
    assert code == 1 and not w.calls and why in (out / "run.log").read_text()


def test_f5_5_bad_grip(tmp_path, monkeypatch):
    code, w, out = run(tmp_path, monkeypatch, ACT, held=23.6)
    assert code == 1 and "제대로 잡지 못함" in (out / "run.log").read_text()
    assert np.allclose(lines(w)[-1], stroke_node.PICK) and w.calls[-1][0] == "stop"


def test_f5_6_old_picture(tmp_path, monkeypatch):
    code, w, out = run(tmp_path, monkeypatch, ACT, frozen=True)
    assert code == 1 and "멈추기 전에 찍힌" in (out / "run.log").read_text() and not (out / "result.json").exists()


def test_f5_10_interrupt(tmp_path, monkeypatch):
    move = World.on_line

    def on_line(w, q, r):                                    # 네 번째 이동을 받는 순간 Ctrl+C
        move(w, q, r)
        if len(lines(w)) == 4:
            os.kill(os.getpid(), signal.SIGINT)
    monkeypatch.setattr(World, "on_line", on_line)
    before = signal.signal(signal.SIGINT, signal.SIG_IGN)    # 뒤에서 실행한 프로그램은 이 신호를 무시하는 채로 시작한다
    try:
        code, w, out = run(tmp_path, monkeypatch, ACT)
    finally:
        signal.signal(signal.SIGINT, before)
    assert code == 1 and w.calls[-1] == ("stop", 1) and len(lines(w)) == 4
    assert "정지 명령을 보냄" in (out / "run.log").read_text()


@pytest.mark.parametrize("way", ["length", "diagonal", "width"])
def test_f5_11_way(tmp_path, monkeypatch, way):
    code, w, out = run(tmp_path, monkeypatch, way=way)
    a = np.array(json.loads((out / "plan.json").read_text())["act"])
    turn = np.degrees(np.arctan2(abs(a[3] - a[1]), abs(a[2] - a[0])))
    assert code == 0 and not w.calls and stroke_node.WAYS[way][0] - 0.1 <= turn <= stroke_node.WAYS[way][1] + 0.1
    assert sim.fits(a[None], p=sim.Params(clear=stroke_node.CLEAR))[0] and np.hypot(a[2] - a[0], a[3] - a[1]) >= 25


def test_f5_12_bed_moved(tmp_path, monkeypatch):
    (tmp_path / "a").mkdir(), (tmp_path / "b").mkdir()
    code, w, out = run(tmp_path / "a", monkeypatch, ACT, bed={**BED, "x0": BED["x0"] - 2, "x1": BED["x1"] - 2, "y0": BED["y0"] + 3, "y1": BED["y1"] + 3, "yaw": 1.6})
    assert code == 1 and not w.calls and "bed 파일의 자리와" in (out / "run.log").read_text()
    found = json.loads((out / "bed_found.json").read_text())
    assert found == pytest.approx(BED, abs=0.5)                                                               # 새로 저장한 자리가 실제 자리와 같고
    code, w, _ = run(tmp_path / "b", monkeypatch, bed=found)
    assert code == 0 and not w.calls                                                                          # 그것으로 다시 실행하면 통과한다


def test_f5_14_fast_only_in_the_air():
    """날끝이 2.2 mm 낮고 옆으로 3 mm 틀려도, 빠르게 내리는 동안에는 자갈에 닿지 않는다."""
    rng, p, saved = np.random.default_rng(14), sim.Params(clear=stroke_node.CLEAR), []
    for _ in range(100):
        z = sim.terrain(rng, rng.uniform(19, 27)) + rng.normal(0, 0.3, sim.SHAPE)
        while True:
            act = np.array([rng.uniform(5, 299), rng.uniform(5, 75), 0, 0, rng.uniform(-90, 90), 0, 0, rng.uniform(-3, 3)])
            act[2:4] = act[:2]
            if sim.fits(act[None], p=p)[0]:
                break
        act = sim.limit(act, p=p)[0]
        act[5:7] = max(z.mean() - 1, stroke_node.LOWEST + 2)
        near, turn, side = stroke_node.above(z, act), rng.uniform(0, 2 * np.pi), np.radians(act[4])
        s = np.linspace(-37.5, 37.5, 151)
        u, v = (act[i] + 3 * f(turn) + s * f2(side) for i, f, f2 in ((0, np.cos, np.sin), (1, np.sin, np.cos)))
        i, j = np.floor(u / sim.CELL).astype(int), np.floor(v / sim.CELL).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < sim.SHAPE[0]) & (j < sim.SHAPE[1])
        assert (near - 2.2 + s * np.tan(np.radians(act[7])) - z[i.clip(0, sim.SHAPE[0] - 1), j.clip(0, sim.SHAPE[1] - 1)])[ok].min() > 0
        saved.append(near)
    assert np.median(saved) < 35                                                                             # 대부분 벽 높이 아래까지 빠르게 내린다


def test_f5_15_reach():
    """벽과 1 mm 인 자리에서 시작하고 끝내도 팔을 REACH 보다 멀리 뻗지 않고, 옆으로 움직이는 높이에서 날끝이 벽 돌기보다 높다."""
    rng, p, far, low = np.random.default_rng(15), sim.Params(clear=1.0), [], 0
    wrist = lambda q: np.hypot(np.hypot(q[0], q[1]), q[2] + 228 + 121 - 135)                                  # 어깨에서 손목까지. M0609 의 두 팔은 411, 368
    assert abs(wrist(VIEW) - np.sqrt(411 ** 2 + 368 ** 2 + 2 * 411 * 368 * np.cos(np.radians(26.924)))) < 2   # 찍는 자세의 3번 축 각도로 구한 값과 같다
    for area in (AREA, Area(304.79, 80.21, (507.0, 153.85), 0.0)):
        for k in range(400):
            act = np.array([rng.uniform(-5, 310), rng.uniform(-5, 85), rng.uniform(-5, 310), rng.uniform(-5, 85), rng.choice([0, 90, rng.uniform(-90, 90)]), 22, 22, 0.0])
            act = sim.limit(act, p=p)[0]
            for a in gripper.from_stroke([*act[:5], stroke_node.UP, stroke_node.UP, 0.0], area):
                high = stroke_node.top(a)
                far += [wrist(a), wrist([*a[:2], high])]
                low += high < stroke_node.TRAVEL - 1
                assert high > a[2] and high - gripper.BLADE + gripper.CAMERA_HIGH >= 35 + 9
    assert max(far) <= stroke_node.REACH + 1e-6 and low > 50 and stroke_node.top(stroke_node.PICK) == stroke_node.TRAVEL


@pytest.mark.parametrize("name", ["move", "arrive"])
def test_f5_16_near_is_not_a_force(name):
    """도착 허용 거리(near, mm)와 멈추는 힘(stop, N)은 이름으로만 준다. 자리로 주면 둘이 섞여 5 N 정지가 조용히 사라진다."""
    import inspect
    sig = inspect.signature(getattr(stroke_node.OneStroke, name)).parameters
    assert sig["near"].kind is sig["stop"].kind is inspect.Parameter.KEYWORD_ONLY
