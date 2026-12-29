"""V2-7 의 요청 읽기와 거절, 시험용 로봇으로 영역 고르기: docs/parts/flatten/design-v2.md"""
import json
import threading

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("dsr_msgs2.srv")
pytest.importorskip("onrobot_rg_msgs.srv")
from rclpy.executors import SingleThreadedExecutor

from paving_flatten import flatten_node, region, region_node, repair, route, sand_sim as sim, stroke_node
from test_flatten_node import Robot, grips, low
from test_height_map import PKG
from world import AREA, BED, HANDEYE, VIEW, World

U, V = region.grid(sim.SHAPE)
Z = 22.4 + 2.5 * np.sin(U / 25) + 1.0 * np.cos(V / 20)


def at(u, v, long, wide, yaw=0.0):
    x, y = AREA.to_base([u, v])
    return dict(center=[float(x), float(y)], length=long, width=wide, yaw=AREA.yaw + yaw)


def run(tmp_path, monkeypatch, ask, z=Z, last=2, go=True, method="greedy", **world):
    """요청을 주고 노드를 처음부터 끝까지 실행한다. 반환 (종료 코드, 시험용 세계, 답, 기록)."""
    np.save(tmp_path / "he.npy", HANDEYE)
    (tmp_path / "bed.json").write_text(json.dumps(BED))
    (tmp_path / "ask.json").write_text(json.dumps(ask))
    args = dict(robot=World.robot, gripper=World.hand, topic=World.points, color_frame="f5_color", extrinsics="/f5/extrinsics", handeye=tmp_path / "he.npy", area="lower", site=PKG / "config/site.json", out=tmp_path / "out",
                bed=tmp_path / "bed.json", image=Robot.image, info=Robot.info, frames=2, go=str(go).lower(), each="false", request=tmp_path / "ask.json", machine=PKG / "config/robot.json", method=method)
    rclpy.init(args=["--ros-args", *(x for k, v in args.items() for x in ("-p", f"{k}:={v}"))])
    monkeypatch.setattr(stroke_node.rclpy, "init", lambda **_: None)
    monkeypatch.setattr(stroke_node.rclpy, "try_shutdown", lambda: None)
    monkeypatch.setattr(repair, "LAST", last)
    monkeypatch.setattr(flatten_node, "FIXED", {})
    monkeypatch.setattr(route, "CASES", route.CASES[::4])              # 시험 시간을 줄인다. 12조건 계산은 test_route 에서 본다
    monkeypatch.setattr(route, "LOOK", 3)
    monkeypatch.setattr(route, "SECONDS", 3.0)
    w, ex = Robot(z, **world), SingleThreadedExecutor()
    ex.add_node(w)
    spin = threading.Thread(target=ex.spin)
    spin.start()
    try:
        code = region_node.main()
    finally:
        ex.shutdown()
        spin.join()
        w.destroy_node()
        monkeypatch.undo()
        rclpy.shutdown()
    folder = next((tmp_path / "out").glob("*/robot.csv")).parent
    return code, w, json.loads((folder / "answer.json").read_text()), (folder / "run.log").read_text()


def plans(tmp_path):
    return [np.array(json.loads(f.read_text())["act"]) for f in sorted((tmp_path / "out").glob("*/plan_*.json"))]


def test_region_with_a_block(tmp_path, monkeypatch):
    """블록 옆 영역만 두 번 쓴다. 스크래퍼는 한 번 집고 한 번 놓고, 블록에는 다가가지 않는다."""
    monkeypatch.setattr(repair, "PASS", 1.5)                           # 두 번으로는 합격하지 않는 기준
    ask = dict(kind="fix", region=at(150, 40, 140, 80), exclude=[at(37, 40, 74, 80)], d=7.5)
    code, w, got, log = run(tmp_path, monkeypatch, ask)
    assert code == 0, log
    assert grips(w) == ["450", "c", "450"] and np.allclose(w.pose, VIEW, atol=0.01) and low(w) < 70
    assert got["state"] == "failed" and got["reason"] == region_node.SAID["limit"] and got["strokes"] == 2 and not got["pass"], log
    assert got["curb_z"] == pytest.approx(30.0, abs=0.1) and got["target_z"] == pytest.approx(22.5, abs=0.1)
    acts = plans(tmp_path)
    assert len(acts) == 2 and all(np.abs(np.subtract(a[:4], b)).max() > 0 for a, b in zip(acts[:1], [acts[1][:4]]))
    for a in (*acts, w.act):                                           # 계획한 쓸기와 로봇이 마지막에 실제로 지나간 쓸기
        half = 2.5 if abs(a[4]) < 45 else 37.5
        assert min(a[0], a[2]) - half > 74 + flatten_node.NEAR - 0.6 and max(a[0], a[2]) < 220 + 80 + 1


def test_region_stroke_limit(tmp_path, monkeypatch):
    """V2-19, V2-22. 지형이 그대로면 5번까지 이어 쓴 뒤에만 찍고, 15번 쓴 뒤 실패를 알리고 반납한다."""
    look = region_node.FlattenRegion.look
    frames = []

    def unchanged(self, name, last=None):
        area, z, info, got, folder = look(self, name, last)
        frames.append(name)
        assert len(frames) <= repair.LAST + 1
        return area, Z.copy(), info, got, folder

    monkeypatch.setattr(region_node.FlattenRegion, "look", unchanged)
    code, w, got, log = run(tmp_path, monkeypatch, dict(kind="fix", region=at(150, 40, 140, 80)), last=repair.LAST)
    assert code == 0 and got["state"] == "failed" and got["reason"] == region_node.SAID["limit"], log
    assert not got["pass"] and got["strokes"] == len(plans(tmp_path)) == repair.LAST == 10
    assert frames[0] == "map_0" and frames[-1] == f"map_{repair.LAST}" and 2 <= len(frames) <= repair.LAST + 1 and grips(w) == ["450", "c", "450"]
    shots = [int(f[4:]) for f in frames]
    assert max(np.diff(shots)) <= repair.EVERY and f"다음에는 {repair.FINE:.1f} mm 로 봄" in log
    assert shots == sorted(set(shots)) and log.count("(예상, 찍지 않음)") == repair.LAST - (len(shots) - 1)


def test_region_check_only_looks(tmp_path, monkeypatch):
    code, w, got, log = run(tmp_path, monkeypatch, dict(kind="check", region=at(150, 40, 140, 80)))
    assert code == 0 and got["state"] == "done" and not got["pass"] and got["d"] is None and got["target_from"] == "region_mean" and got["spots"], log
    assert got["target_z"] == pytest.approx(float(Z[(U > 80) & (U < 220)].mean()), abs=0.15)
    assert [c for c in w.calls if c[0] in ("line", "joint", "grip")] == []


def test_region_plans_without_go(tmp_path, monkeypatch):
    code, w, got, log = run(tmp_path, monkeypatch, dict(region=at(150, 40, 140, 80)), go=False)
    assert code == 0 and got["state"] == "running" and got["strokes"] == 0 and len(plans(tmp_path)) == 1 and w.calls == [], log


@pytest.mark.parametrize("ask, why", [
    (dict(region=at(150, 40, 140, 80), d=25), "mm 밖"), (dict(kind="now", region=at(150, 40, 140, 80)), "kind"), (dict(), "영역(region)이 없음"),
    (dict(region=at(150, 400, 140, 80)), "인도 밖"), (dict(region=at(150, 40, 140, 80), exclude=[at(150, 40, 200, 90)]), "모두 덮음")])
def test_region_rejects(tmp_path, monkeypatch, ask, why):
    code, w, got, log = run(tmp_path, monkeypatch, ask)
    assert code == 0 and got["state"] == "rejected" and why in got["reason"], log
    assert [c for c in w.calls if c[0] in ("line", "joint", "grip")] == []


def test_region_tells_how_much_is_missing(tmp_path, monkeypatch):
    code, w, got, log = run(tmp_path, monkeypatch, dict(region=at(152, 40, 304, 80), d=4.0))      # 목표 26 mm, 자갈 평균 22.4 mm
    assert code == 0 and got["state"] == "done" and got["reason"] == region_node.SAID["short"] and not got["pass"], log
    mean = Z.mean()
    assert got["short_mL"] == pytest.approx((25.0 - mean) * 304 * 80 / 1000, rel=0.05) and grips(w) == []


def test_region_takes_another_stroke(tmp_path, monkeypatch):
    """로봇이 할 수 없는 쓸기는 빼고 다시 고른다."""
    real, seen = flatten_node.Flatten.measure, []

    def measure(self):
        seen.append(1)
        if len(seen) == 1:
            raise flatten_node.Refused("시험")
        return real(self)
    monkeypatch.setattr(flatten_node.Flatten, "measure", measure)
    tried, take = [], repair.Job.next
    monkeypatch.setattr(repair.Job, "next", lambda self, z, p, avoid=(): (tried.append(list(avoid)), take(self, z, p, avoid))[1])
    code, w, got, log = run(tmp_path, monkeypatch, dict(region=at(150, 40, 140, 80)), last=1)
    assert code == 0 and "이 쓸기는 하지 않음: 시험" in log and got["strokes"] == 1 and grips(w) == ["450", "c", "450"], log
    assert [len(a) for a in tried] == [0, 1, 0]
    first, second = tried[1][0], plans(tmp_path)[0]
    assert np.abs(first[:5] - second[:5]).max() > repair.SAME - 1


def test_v2_22_anneal_on_the_robot(tmp_path, monkeypatch):
    """경로 전체를 고르고 이어 쓴 뒤 찍는다. 목표는 처음 지도에서 정한 값 그대로다 (V2-21)."""
    plan, goals = route.plan, []
    monkeypatch.setattr(route, "plan", lambda *a, **k: (goals.append(a[1].target), plan(*a, **k))[1])
    code, w, got, log = run(tmp_path, monkeypatch, dict(kind="fix", region=at(150, 40, 140, 80)), method="anneal", last=3)
    assert code == 0 and got["method"] == "anneal" and grips(w) == ["450", "c", "450"], log
    acts = plans(tmp_path)
    assert len(acts) == got["strokes"] >= 1 and all(a[4] in (region.LENGTH, region.WIDTH) for a in acts)
    assert len(set(goals)) == 1 and got["target_z"] == round(goals[0], 2)
    assert len(list((tmp_path / "out").glob("*/map_*"))) == len(goals) + 1 and "담금질 경로 1/" in log


def test_unknown_method_is_refused(tmp_path, monkeypatch):
    with pytest.raises((ValueError, StopIteration)):
        run(tmp_path, monkeypatch, dict(kind="check", region=at(150, 40, 140, 80)), method="other")
