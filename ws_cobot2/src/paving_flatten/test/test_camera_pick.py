"""F7-9: docs/parts/flatten/pick-test.md. 받침과 인도가 다 있는 시험용 세계에서 flatten 을 find:=true 로 실행한다."""
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("dsr_msgs2.srv")
pytest.importorskip("onrobot_rg_msgs.srv")

from paving_flatten import camera_pick, flatten_node, grasp
from paving_flatten.stroke_node import TRAVEL
from test_flatten_node import Robot, grips, run
from test_grasp import PICK
from test_pick_node import Dock, answer
from world import VIEW, World


class Bench(Dock):
    """받침과 인도가 다 있는 세계. 카메라는 그리퍼가 있는 쪽을 찍는다. after: 꽂은 뒤 스크래퍼가 앉는 자리, sag: 182 mm 에서 덜 올라가는 양."""
    on_cloud = World.on_cloud

    def __init__(self, z, after=None, sag=0.0, **k):
        self.after, self.sag, self.closed, self.hands = after, sag, [], []
        super().__init__(z=z, **k)
        self.pictures, self.infos = self.color, self.lens

    def on_color(self):
        if self.pose[1] > -190:                                                    # 인도 쪽. 찍는 자리(-206)와 받침(-222)에서는 손잡이를 그린다
            Robot.on_picture(self)
        elif self.deep.get_subscription_count():
            super().on_color()

    def on_grip(self, q, r):
        if q.command != "c" and self.width < 25:
            self.truth = self.after or self.truth                                    # 꽂은 스크래퍼는 after 에 앉는다
        super().on_grip(q, r)
        self.hands.append((q.command, list(self.pose)))
        if q.command == "c":
            self.closed.append((self.got, self.at))
        return r

    def see(self, pose):
        super().see([*pose[:2], pose[2] - self.sag * (pose[2] == TRAVEL), *pose[3:]])


def fly(tmp_path, monkeypatch, more=None, **k):
    monkeypatch.setattr(grasp.find, "__defaults__", ((0.0, 0.0, 0.0), True))       # 가상 카메라에는 기준 사진의 어긋남이 없다
    k = dict(last=1) | k
    params = dict(find="true", image=Dock.images, info=Dock.info, depth=Dock.depths, pick=PICK, timeout=60.0)
    return run(tmp_path, monkeypatch, kind=Bench, more=params | (more or {}), **k)


pictures = lambda tmp_path: sorted(p.name for p in (tmp_path / "out").glob("*/pick_*"))
lowest = lambda w: min(p[2] for p in w.path)


def test_f7_9_whole_run_and_again(tmp_path, monkeypatch):
    """틀어진 스크래퍼를 찾아 잡고 쓴다. 손 안에서 9도 돌아가도 쥔 채로 이어서 쓴다. 첫 사진에서 못 찾으면 다시 찍는다."""
    measure, look, shots, offsets = flatten_node.Flatten.measure, camera_pick.FindScraper.run, [], []
    stroke, swept = flatten_node.Flatten.sweep, []

    def turned(self):
        got, turn = measure(self), np.array([0, 0, 0, 9.0 if swept else 0.0, 0, 0])
        offsets.append(turn[3])
        return got | {"tip": got["tip"] + turn, "tips": got["tips"] + turn}

    def sweep(self, *a):
        done = stroke(self, *a)
        swept.append(1)
        return done

    def hidden(self, last=True):
        shots.append(1)
        return look(self, last) if len(shots) > 1 else {"found": False, "reason": "시험"}
    monkeypatch.setattr(flatten_node.Flatten, "measure", turned)
    monkeypatch.setattr(flatten_node.Flatten, "sweep", sweep)
    monkeypatch.setattr(camera_pick.FindScraper, "run", hidden)
    code, w, log = fly(tmp_path, monkeypatch, last=2, more=dict(descent_speed=5.0),
                       move=(3.0, -4.0, 4.0))
    assert code == 0 and 9.0 in offsets and "이 쓸기는" not in log, log
    assert [got for got, _ in w.closed] == [True] and grips(w) == ["450", "c", "450"], w.closed
    assert pictures(tmp_path) == ["pick_1_far", "pick_1_far_2", "pick_1_near"]
    grab, put = [p for c, p in w.hands if c == "c"][0], w.hands[-1][1]
    assert np.allclose(np.subtract(put, grab), [0, 0, 5, 0, 0, 0], atol=0.01) and np.allclose(w.pose, VIEW, atol=0.01)        # 잡은 자세보다 5 mm 위에 돌려놓는다
    assert not docked_low(w)
    lines = [c for c in w.calls if c[0] == "line"]
    assert [(c[2], acc) for c, acc in zip(lines, w.accels) if c[1][1] < -190 and c[1][2] == PICK[2]] == [(5., 20.)]


def test_f7_9_stroke_limit(tmp_path, monkeypatch):
    """기본 잡기 속도를 유지하고 한 번 쓴 뒤 다시 찍고 비교한 다음 반납한다."""
    code, w, log = fly(tmp_path, monkeypatch, last=2, more=dict(max_strokes=1))
    assert code == 0 and "1번 쓸어도" in log and log.count("번째 쓸기") == 1, log
    assert grips(w) == ["450", "c", "450"] and np.allclose(w.pose, VIEW, atol=.01)
    assert [c[2] for c in w.calls if c[0] == "line" and c[1][1] < -190 and c[1][2] == PICK[2]] == [10.]
    folder = next((tmp_path / "out").glob("*/robot.csv")).parent
    assert all((folder / name).is_file() for name in ("map_1/map.npz", "result_1.json", "result_1.npz", "result_1.png"))
    assert not (folder / "plan_2.json").exists()


@pytest.mark.parametrize("params", [
    dict(max_strokes=0), dict(max_strokes=16), dict(max_strokes=1.5),
    dict(descent_speed=4.9), dict(descent_speed=10.1), dict(descent_speed=5.0, find="false"),
])
def test_f7_9_settings_guard(tmp_path, monkeypatch, params):
    code, w, log = fly(tmp_path, monkeypatch, last=15, more=params, view=VIEW, start=[*VIEW[:2], 80., *VIEW[3:]])
    assert code == 1 and not w.calls and next(iter(params)) in log, log


def docked_low(w):
    """받침 둘레(Y -190 아래) 안에서 오간 이동 중 TRAVEL 보다 낮은 곳에서 옆으로 간 것. 인도로 가는 이동은 stroke_node.go 가 먼 쪽에서 낮추므로 따로 본다."""
    ends = [VIEW] + [c[1] for c in w.calls if c[0] == "line"]
    return [(a, b) for a, b in zip(ends, ends[1:]) if a[1] < -190 and b[1] < -190 and np.hypot(*np.subtract(a[:2], b[:2])) > 0.05 and min(a[2], b[2]) < TRAVEL - 0.1]


def test_f7_9_nothing(tmp_path, monkeypatch):
    """스크래퍼가 없으면 세 번 찍고 움직이지 않는다."""
    code, w, log = fly(tmp_path, monkeypatch, what=dict(scraper=False))
    assert code == 1 and not w.calls and "스크래퍼를 찾지 못해 움직이지 않음" in log and pictures(tmp_path) == ["pick_1_far", "pick_1_far_2", "pick_1_far_3"], log


@pytest.mark.parametrize("kw, why", [(dict(found=False), "가려짐"), (dict(second=(7.0, 0.0)), "7.0 mm 다름")])
def test_f7_9_second_look(tmp_path, monkeypatch, kw, why):
    monkeypatch.setattr(flatten_node.Flatten, "search", answer(**kw))
    code, w, log = fly(tmp_path, monkeypatch)
    assert code == 1 and "잡지 않고 멈춤" in log and why in log and not grips(w) and lowest(w) > TRAVEL - 0.1, log


@pytest.mark.parametrize("say, closed", [(["y", "y"], ["450", "c", "450"]), (["y", ""], [])], ids=["승인", "거절"])
def test_f7_9_asks_before_going_down(tmp_path, monkeypatch, say, closed):
    """each:=true 면 내려가기 전에 한 번 더 묻는다. 실제 로봇처럼 182 mm 에 조금 못 미쳐 멈춰도 묻는다."""
    left = list(say)
    monkeypatch.setattr(flatten_node.sys, "stdin", SimpleNamespace(readline=lambda: left.pop(0)))
    code, w, log = fly(tmp_path, monkeypatch, each=True, sag=0.4)
    assert code == 0 and not left and grips(w) == closed, log
    assert not docked_low(w)
    if not closed:
        assert lowest(w) > TRAVEL - 0.5 and np.hypot(*np.subtract(w.pose[:2], np.add(PICK[:2], w.truth[:2]))) < grasp.APART


def test_f7_9_touch(tmp_path, monkeypatch):
    """손가락이 손잡이 윗면에 닿으면 그 자리에 멈추고 그리퍼를 닫지 않는다."""
    code, w, log = fly(tmp_path, monkeypatch, block=PICK[2] + 34, more=dict(descent_speed=5.0, max_strokes=15), last=15)
    assert code == 1 and "Touch" in log and w.calls[-1] == ("stop", 1) and grips(w) == ["450"] and w.pose[2] > PICK[2] + 28, log
