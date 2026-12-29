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


def fly(tmp_path, monkeypatch, **k):
    monkeypatch.setattr(grasp.find, "__defaults__", ((0.0, 0.0, 0.0), True))       # 가상 카메라에는 기준 사진의 어긋남이 없다
    k = dict(last=1) | k
    return run(tmp_path, monkeypatch, kind=Bench, more=dict(find="true", image=Dock.images, info=Dock.info, depth=Dock.depths, pick=PICK, timeout=60.0), **k)


pictures = lambda tmp_path: sorted(p.name for p in (tmp_path / "out").glob("*/pick_*"))
lowest = lambda w: min(p[2] for p in w.path)


def test_f7_9_whole_run(tmp_path, monkeypatch):
    """틀어진 스크래퍼를 찾아 잡고 쓴다. 손 안에서 돌아가도 다시 쥐지 않는다. 첫 사진에서 못 찾으면 다시 찍는다."""
    measure, look, shots, tips = flatten_node.Flatten.measure, camera_pick.FindScraper.run, [], []

    def turned(self):
        tip, center, yaw = measure(self)
        tips.append(1)
        return tip + np.array([0, 0, 0, 9.0 if len(tips) > 1 else 0, 0, 0]), center, yaw

    def hidden(self, last=True):
        shots.append(1)
        return look(self, last) if len(shots) > 1 else {"found": False, "reason": "시험"}
    monkeypatch.setattr(flatten_node.Flatten, "measure", turned)
    monkeypatch.setattr(camera_pick.FindScraper, "run", hidden)
    code, w, log = fly(tmp_path, monkeypatch, last=2, move=(3.0, -4.0, 4.0), after=(1.0, -2.0, 1.5))
    assert code == 0 and "손 안에서 +9도 돌아감" in log and "이 쓸기는" not in log, log
    assert [got for got, _ in w.closed] == [True] and grips(w) == ["450", "c", "450"], w.closed
    assert pictures(tmp_path) == ["pick_1_far", "pick_1_far_2", "pick_1_near"]
    grab, put = [p for c, p in w.hands if c == "c"][0], w.hands[-1][1]
    assert np.allclose(np.subtract(put, grab), [0, 0, 5, 0, 0, 0], atol=0.01) and np.allclose(w.pose, VIEW, atol=0.01)        # 잡은 자세보다 5 mm 위에 돌려놓는다
    assert not docked_low(w)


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


def test_f7_9_slow_only_through_the_entrance(tmp_path, monkeypatch):
    """손잡이 입구(윗면 34 mm 위)의 앞뒤만 천천히 지나고 나머지는 빠르게 내려가 잡는다."""
    code, w, log = fly(tmp_path, monkeypatch, last=1)
    i = [k for k, c in enumerate(w.calls) if c[:2] == ("grip", "c")][0]
    down = [(c[1][2] - PICK[2], c[2]) for c in w.calls[i - 3:i]]
    assert code == 0 and np.allclose(down, [(camera_pick.NOT_YET, 50), (camera_pick.INSIDE, camera_pick.ENTER), (0, camera_pick.REST)], atol=0.01), (down, log)
    assert camera_pick.NOT_YET - 34 >= 5 and 34 - camera_pick.INSIDE >= 5


def test_f7_9_touch(tmp_path, monkeypatch):
    """손가락이 손잡이 윗면에 닿으면 그 자리에 멈추고 그리퍼를 닫지 않는다."""
    code, w, log = fly(tmp_path, monkeypatch, block=PICK[2] + 34)
    assert code == 1 and "Touch" in log and w.calls[-1] == ("stop", 1) and grips(w) == ["450"] and w.pose[2] > PICK[2] + 28, log
