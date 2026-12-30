"""V2-7, V2-24 HMI 요청 대기 노드: 받기, 중복, 거절, 정지, 답의 순서. docs/parts/flatten/design-v2.md"""
import json
import threading
import time

import numpy as np
import pytest
import test_flatten_node
import world

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("dsr_msgs2.srv")
pytest.importorskip("onrobot_rg_msgs.srv")
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from paving_flatten import flatten_node, repair, route, serve_node
from test_flatten_node import Robot, grips
from test_height_map import PKG
from test_region_node import HOME, Z, at, both
from world import BED, HANDEYE, VIEW, World

ASK = dict(kind="fix", region=at(150, 40, 140, 80))


def serve(tmp_path, monkeypatch, script, go=True, last=2, more=None, **how):
    """노드를 띄우고 script(보내기, 기다리기, 로봇) 를 한다. 반환 (받은 답들, 로봇)."""
    np.save(tmp_path / "he.npy", HANDEYE)
    (tmp_path / "bed.json").write_text(json.dumps(BED))
    args = dict(robot=World.robot, gripper=World.hand, topic=World.points, color_frame="f5_color", extrinsics="/f5/extrinsics", handeye=tmp_path / "he.npy", area="lower", site=PKG / "config/site.json", out=tmp_path / "out",
                bed=tmp_path / "bed.json", image=Robot.image, info=Robot.info, frames=2, go=str(go).lower(), machine=PKG / "config/robot.json")
    if more:
        del args["bed"], args["area"]
        args |= more
    rclpy.init(args=["--ros-args", *(x for k, v in args.items() for x in ("-p", f"{k}:={v}"))])
    monkeypatch.setattr(repair, "LAST", last)
    monkeypatch.setattr(flatten_node, "FIXED", {})
    monkeypatch.setattr(route, "CASES", route.CASES[::4])
    monkeypatch.setattr(route, "LOOK", 3)
    w, node, ex, got = Robot(Z, **how), serve_node.Serve(), SingleThreadedExecutor(), []
    w.create_subscription(String, "/paving/flat_result", lambda m: got.append((json.loads(m.data), w.width, list(w.pose))), QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    out = w.create_publisher(String, "/paving/flat_request", 10)
    ear = SingleThreadedExecutor()
    ex.add_node(w)
    ear.add_node(node)
    spins = [threading.Thread(target=e.spin) for e in (ex, ear)]
    [t.start() for t in spins]
    failed, stop = [], threading.Event()

    def send(d):
        out.publish(String(data=d if isinstance(d, str) else json.dumps(d)))

    def wait(ok, limit=150):
        end = time.monotonic() + limit
        while time.monotonic() < end:
            if hit := [g for g in got if ok(g[0])]:
                return hit[-1]
            time.sleep(0.02)
        raise AssertionError(f"기다린 답이 오지 않음: {[g[0] for g in got]}")

    def play():
        try:
            end = time.monotonic() + 10
            while (not out.get_subscription_count() or not w.count_publishers("/paving/flat_result")) and time.monotonic() < end:
                time.sleep(0.05)
            script(send, wait, w)
        except BaseException as e:
            failed.append(e)
        finally:
            stop.set()
    actor = threading.Thread(target=play)
    actor.start()
    try:
        while not stop.is_set():
            if not node.todo.empty():
                node.work(node.todo.get())
            time.sleep(0.02)
    finally:
        actor.join()
        for e in (ex, ear):
            e.shutdown()
        [t.join() for t in spins]
        w.destroy_node()
        node.destroy_node()
        monkeypatch.undo()
        rclpy.shutdown()
    if failed:
        raise failed[0]
    return got, w


def test_v2_24_one_request_once(tmp_path, monkeypatch):
    """accepted, running, done 순서로 답하고, done 은 반납과 복귀 뒤에 온다. 같은 요청은 다시 실행하지 않고, 실행 중의 다른 요청은 거절한다. 다음 요청은 새 폴더에서 한다."""
    def script(send, wait, w):
        send(dict(ASK, req_id="a"))
        wait(lambda m: m["req_id"] == "a" and m["state"] == "running")
        send(dict(ASK, req_id="b"))
        wait(lambda m: m["req_id"] == "b" and m["state"] == "rejected" and "실행 중" in m["reason"], 20)
        end = wait(lambda m: m["req_id"] == "a" and m["state"] in serve_node.ENDED)
        assert end[1] > 30 and np.allclose(end[2], VIEW, atol=0.5) and not end[0]["holding"]
        n = len(w.calls)
        send(dict(ASK, req_id="a"))
        wait(lambda m: m["req_id"] == "a" and m["state"] in serve_node.ENDED and m["seq"] > end[0]["seq"], 10)
        assert len(w.calls) == n
        send(dict(ASK, kind="check", req_id="c"))
        assert wait(lambda m: m["req_id"] == "c" and m["state"] in serve_node.ENDED)[0]["state"] == "done"
    got, w = serve(tmp_path, monkeypatch, script)
    mine = [g[0] for g in got if g[0]["req_id"] == "a"]
    assert [m["state"] for m in mine][:2] == ["accepted", "running"] and {"strokes", "pass", "worst_mm", "spots"} <= set(mine[-1]) and mine[-1]["strokes"] >= 1
    seq = [g[0]["seq"] for g in got]
    assert seq == sorted(set(seq)) and grips(w) == ["450", "c", "450"] and len(list((tmp_path / "out").iterdir())) >= 2


def test_v2_24_stop_in_place(tmp_path, monkeypatch):
    """쥔 채 정지하면 그 자리에서 멈추고 반납하러 가지 않는다. 그 뒤의 요청은 사람이 확인할 때까지 거절한다."""
    def script(send, wait, w):
        send(dict(ASK, req_id="a"))
        end = time.monotonic() + 120
        while grips(w) != ["450", "c"] and time.monotonic() < end:
            time.sleep(0.01)
        time.sleep(1.5)
        send(dict(kind="stop", req_id="s"))
        m = wait(lambda m: m["req_id"] == "a" and m["state"] in serve_node.ENDED, 20)[0]
        assert m["state"] == "failed" and "정지" in m["reason"]
        send(dict(ASK, req_id="b"))
        assert "다시 켤 것" in wait(lambda m: m["req_id"] == "b", 10)[0]["reason"]
    _, w = serve(tmp_path, monkeypatch, script)
    assert grips(w) == ["450", "c"] and w.calls[-1] == ("stop", 1)


def test_v2_24_bad_requests(tmp_path, monkeypatch):
    """읽을 수 없는 요청과 맞지 않는 요청은 이유와 함께 거절하고 로봇은 움직이지 않는다. 그 뒤에도 요청을 받는다."""
    def script(send, wait, w):
        send("{")
        wait(lambda m: m["req_id"] is None and m["state"] == "rejected", 10)
        send(dict(kind="stop", req_id="s"))
        wait(lambda m: m["req_id"] == "s" and "없음" in m["reason"], 10)
        send(dict(req_id="a", kind="fix"))
        assert "region" in wait(lambda m: m["req_id"] == "a" and m["state"] == "rejected", 30)[0]["reason"]
        send(dict(ASK, req_id="b"))
        m = wait(lambda m: m["req_id"] == "b" and m["state"] in serve_node.ENDED)[0]
        assert m["state"] == "done" and not m["pass"] and m["strokes"] == 0                      # go 를 주지 않아 계획만 했다
    _, w = serve(tmp_path, monkeypatch, script, go=False)
    assert w.calls == []


def test_v2_25_both_sidewalks(tmp_path, monkeypatch):
    """area both: 아래쪽을 끝내고 반납한 뒤 위쪽을 이어서 한다. 마지막 답은 한 번이고 인도마다의 결과가 들어 있다."""
    more = both(tmp_path, monkeypatch, "lower") | dict(method="v2")
    moved = []

    def script(send, wait, w):
        send(dict(kind="fix", area="both", req_id="a"))
        wait(lambda m: m.get("area") == "upper", 400)
        moved.append(grips(w))                                         # 위쪽을 시작할 때는 아래쪽 스크래퍼를 반납한 뒤다
        for m in (world, test_flatten_node):                           # 시험용 카메라가 이제 위쪽 인도를 본다
            monkeypatch.setattr(m, "AREA", HOME["upper"][0])
        m = wait(lambda m: m["req_id"] == "a" and m["state"] in serve_node.ENDED, 400)[0]
        assert set(m["areas"]) == {"lower", "upper"} and all(v["strokes"] >= 1 for v in m["areas"].values()) and not m["holding"], m
        assert m["pass"] == all(v["pass"] for v in m["areas"].values())
    got, w = serve(tmp_path, monkeypatch, script, last=1, more=more)
    assert moved == [["450", "c", "450"]] and grips(w) == ["450", "c", "450"] * 2 and np.allclose(w.pose, HOME["upper"][1], atol=0.05)
    assert sum(g[0]["state"] in serve_node.ENDED for g in got) == 1
