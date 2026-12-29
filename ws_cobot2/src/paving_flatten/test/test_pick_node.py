"""F7-4, F7-7: docs/parts/flatten/pick-test.md. 스크래퍼를 틀어 놓은 시험용 세계에서 pick_test 를 실행한다."""
import builtins
import json
import threading

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("dsr_msgs2.srv")
pytest.importorskip("onrobot_rg_msgs.srv")
from rclpy.executors import SingleThreadedExecutor
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image

import dock_scene
from paving_flatten import grasp, pick_node, sand_sim as sim, stroke_node
from paving_flatten.height_map import posx_to_matrix
from test_grasp import HANDEYE, PICK, high
from world import P, VIEW, World


class Dock(World):
    """손잡이가 move 만큼 틀어진 받침. 홈의 여유 안에 들어가야 제대로 잡힌다."""
    name, images, depths, info = "f7_world", P + "/pick_image", P + "/pick_depth", P + "/pick_info"

    def __init__(self, move=(3.0, -4.0, 4.0), what={}, block=0.0, slip=False, z=sim.terrain(np.random.default_rng(3), 18.0), **world):
        self.truth, self.what, self.block, self.slip, self.drawn, self.painter, self.got = move, what, block, slip, None, None, False
        super().__init__(z, **world)
        self.color, self.deep, self.lens = self.create_publisher(Image, self.images, 5), self.create_publisher(Image, self.depths, 5), self.create_publisher(CameraInfo, self.info, 5)
        self.create_timer(0.2, self.on_color)

    def on_cloud(self):
        pass

    def off(self):
        """실제 홈 가운데에서 그리퍼가 벗어난 양 (공구 x, y, z mm, 도)."""
        want = posx_to_matrix([*np.add(PICK[:2], self.truth[:2]), *PICK[2:]])
        want[:3, :3] = Rotation.from_euler("z", self.truth[2], degrees=True).as_matrix() @ want[:3, :3]
        d = np.linalg.inv(want) @ posx_to_matrix(self.pose)
        return [*d[:3, 3], np.degrees(np.arctan2(d[1, 0], d[0, 0]))]

    def on_grip(self, q, r):
        super().on_grip(q, r)
        x, y, z, turn = self.off()
        if q.command == "c":
            self.at = x, y, z, turn
            self.got = max(abs(x) / 5, abs(y) / 0.5, abs(z) / 0.6, abs(turn) / 3) < 1       # 여유는 1차 V5 도면과 검사 기록. 앞뒤는 0.50 까지 들어가고 0.65 부터 걸렸다
            self.width = 19.6 if self.got else 23.6 if abs(x) < 15 and abs(y) < 20 else 0.0
        return r

    def see(self, pose):
        super().see(pose)
        if self.slip and self.width < 25 and pose[2] > PICK[2] + 20:
            self.width = 0.0

    def force(self):
        return 18.0 * bool(self.block and self.pose[2] < self.block)

    def paint(self, pose):
        images, depths = dock_scene.draw(PICK, self.truth, posx_to_matrix(pose) @ high(), what=self.what)
        self.drawn = pose, images[0].tobytes(), depths[0].tobytes()

    def on_color(self):
        with self.lock:
            pose = list(self.pose)
        if self.goal or self.painter and self.painter.is_alive():
            return
        if self.drawn is None or self.drawn[0] != pose:                                    # 그리는 데 몇 초 걸린다. 그동안에도 로봇은 대답해야 한다
            self.painter = threading.Thread(target=self.paint, args=(pose,), daemon=True)
            return self.painter.start()
        self.color.publish(Image(height=720, width=1280, encoding="bgr8", step=3840, data=self.drawn[1]))
        self.deep.publish(Image(height=720, width=1280, encoding="16UC1", step=2560, data=self.drawn[2]))
        self.lens.publish(CameraInfo(k=dock_scene.K.ravel().tolist()))


def run(tmp_path, monkeypatch, refuse="(거절하지 않음)", look=None, **world):
    """반환 (종료 코드, 세계, 기록, 물음마다 그때까지의 명령 수)."""
    monkeypatch.setattr(grasp.find, "__defaults__", ((0.0, 0.0, 0.0), True))             # 가상 카메라에는 기준 사진의 어긋남이 없다
    np.save(tmp_path / "he.npy", HANDEYE)
    args = ["robot:=" + World.robot, "gripper:=" + World.hand, "image:=" + Dock.images, "depth:=" + Dock.depths, "info:=" + Dock.info, "frames:=2", "timeout:=60.0", f"handeye:={tmp_path}/he.npy", f"pick:={PICK}", f"out:={tmp_path}/out"]
    rclpy.init(args=["--ros-args", *(x for a in args for x in ("-p", a))])
    monkeypatch.setattr(stroke_node.rclpy, "init", lambda **_: None)
    monkeypatch.setattr(stroke_node.rclpy, "try_shutdown", lambda: None)
    if look:
        monkeypatch.setattr(pick_node.PickTest, "search", look)
    w, ex, asked = Dock(**world), SingleThreadedExecutor(), []

    def human(text):
        asked.append((text, len(w.calls)))
        return "" if refuse in text else "y"
    monkeypatch.setattr(builtins, "input", human)
    ex.add_node(w)
    spin = threading.Thread(target=ex.spin)
    spin.start()
    try:
        code = pick_node.main()
    finally:
        ex.shutdown()
        spin.join()
        w.destroy_node()
        monkeypatch.undo()
        rclpy.shutdown()
    return code, w, (next((tmp_path / "out").iterdir()) / "run.log").read_text(), asked


def sideways_low(w):
    """TRAVEL 보다 낮은 곳에서 옆으로 움직인 적이 있는지."""
    path = np.array(w.path)
    return ((np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1) > 0.05) & (path[1:, 2] < stroke_node.TRAVEL - 0.1)).any()


@pytest.mark.parametrize("move", [(3.0, -4.0, 4.0), (-5.0, 5.0, -5.0)])
def test_f7_7_whole_run(tmp_path, monkeypatch, move):
    code, w, log, asked = run(tmp_path, monkeypatch, move=move)
    assert code == 0 and "잡기 통과" in log, log
    assert w.got and abs(w.at[3]) < 1 and len(asked) == 3
    assert not sideways_low(w) and [c[1] for c in w.calls if c[0] == "grip"] == ["450", "c", "450"] and np.allclose(w.pose, VIEW, atol=0.01)


@pytest.mark.parametrize("what", [dict(scraper=False), dict(scraper=False, roller=False)], ids=["롤러만", "빈 받침"])
def test_f7_7_nothing(tmp_path, monkeypatch, what):
    code, w, log, asked = run(tmp_path, monkeypatch, what=what)
    assert code == 1 and not w.calls and not asked and "스크래퍼를 찾지 못해 움직이지 않음" in log, log


def test_f7_7_not_approved(tmp_path, monkeypatch):
    code, w, log, _ = run(tmp_path, monkeypatch, refuse="바로 위로 감")
    assert code == 0 and not w.calls


def test_f7_7_not_approved_to_grab(tmp_path, monkeypatch):
    code, w, log, _ = run(tmp_path, monkeypatch, refuse="내려가 잡음")
    assert code == 0 and not [c for c in w.calls if c[0] == "grip"] and min(p[2] for p in w.path) > stroke_node.TRAVEL - 0.1


def test_f7_7_touch(tmp_path, monkeypatch):
    """손가락이 손잡이 윗면에 닿으면 바로 멈추고 그리퍼를 닫지 않는다."""
    code, w, log, _ = run(tmp_path, monkeypatch, block=PICK[2] + 34)
    assert code == 1 and "Touch" in log and w.calls[-1] == ("stop", 1) and [c[1] for c in w.calls if c[0] == "grip"] == ["450"]
    assert w.pose[2] > PICK[2] + 28


def answer(found=True, off=(0.0, 0.0), second=(0.0, 0.0), reason="가려짐"):
    """F7-4: 찾는 방법을 정해진 자세를 주는 것으로 바꾼다."""
    def look(self, name, last=True):
        d = np.add(off, second) if last else np.array(off)
        pose = [PICK[0] + d[0], PICK[1] + d[1], *PICK[2:]]
        return dict(found=found or not last, reason=reason, pose=pose, picture="x.png", moved_mm=d.tolist(), turned_deg=0.0)
    return look


def test_f7_4_other_finder(tmp_path, monkeypatch):
    code, w, log, _ = run(tmp_path, monkeypatch, look=answer(), move=(0, 0, 0))
    assert code == 0 and "잡기 통과" in log and w.got


@pytest.mark.parametrize("kw, why", [(dict(found=False), "가려짐"), (dict(second=(7.0, 0.0)), "7.0 mm 다름")])
def test_f7_7_second_look(tmp_path, monkeypatch, kw, why):
    """바로 위에서 못 찾거나 처음과 많이 다르면 내려가지 않는다."""
    code, w, log, _ = run(tmp_path, monkeypatch, look=answer(**kw), move=(0, 0, 0))
    assert code == 1 and "잡지 않고 멈춤" in log and why in log and min(p[2] for p in w.path) > stroke_node.TRAVEL - 0.1


def test_f7_7_bad_grip(tmp_path, monkeypatch):
    """홈에 들어가지 않으면 들어 올리지 않는다."""
    code, w, log, _ = run(tmp_path, monkeypatch, look=answer(off=(2.0, 0.0)), move=(0, 0, 0))
    k = w.calls.index(("grip", "c"))
    assert code == 1 and "들어 올리지 않음" in log and [c[0] for c in w.calls[k + 1:]] == ["stop"]


def test_f7_7_dropped(tmp_path, monkeypatch):
    code, w, log, _ = run(tmp_path, monkeypatch, look=answer(), move=(0, 0, 0), slip=True)
    assert code == 1 and "놓침" in log and "잡기 통과" not in log
