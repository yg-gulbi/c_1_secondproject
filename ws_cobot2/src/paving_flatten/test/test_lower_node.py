"""F8-8, F8-10: docs/parts/flatten/lower-test.md. 인도 자리, 카메라 장착값, 쥔 날끝이 모두 틀린 시험용 세계에서 lower_test 를 실행한다."""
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

import scene
from paving_flatten import blade, gripper, lower_node, sand_sim as sim, stroke_node, walkway
from paving_flatten.height_map import posx_to_matrix
from test_height_map import PKG
from world import AREA, HANDEYE, HIGH, P, VIEW, World

BED = {"x0": 355.2, "x1": 660.0, "y0": -154.7, "y1": -74.5, "yaw": 0.6}     # 실제 인도와 2 mm, 1.5 mm, 0.5도 다르게 저장된 자리
TIP = np.array([1.0, -4.0, gripper.BLADE + 2.2, 2.0, 0.3, 0.6])               # 실제로 쥔 날끝. 코드의 가정보다 2.2 mm 낮고 기울어 있다


def mounted(shift=(1.0, -1.0), turn=(0.2, -0.2, 0.2)):
    """실제 카메라 자리. 높이는 로봇 높이로 쓴다."""
    E = np.eye(4)
    E[:3, :3], E[:3, 3] = Rotation.from_rotvec(np.radians(turn)).as_matrix(), [*shift, HIGH]
    return HANDEYE @ E


class Scene(World):
    """색 카메라와 벽을 더한 세계. 날이 벽이나 돌(rock: 윗면의 카메라 높이)에 닿으면 힘이 변한다."""
    name, images, info = "f8_world", P + "/image", P + "/info"

    def __init__(self, rock=0.0, blind=False):
        self.rock, self.blind, self.drawn, self.camera = rock, blind, None, mounted()
        super().__init__(sim.terrain(np.random.default_rng(3), 18.0))
        self.color, self.lens = self.create_publisher(Image, self.images, 5), self.create_publisher(CameraInfo, self.info, 5)
        self.create_timer(0.2, self.on_color)

    def tip(self):
        """실제 날끝 가운데 (BASE, 카메라 높이)."""
        return (posx_to_matrix(self.pose) @ [*TIP[:3], 1])[:3] + [0, 0, HIGH]

    def deep(self):
        return lower_node.WALL - self.tip()[2]

    def gaps(self):
        return blade.gaps(TIP, posx_to_matrix(self.pose), AREA, np.clip(self.deep(), 0.01, blade.EDGE[-1][0]))

    def force(self):
        held = self.width < 25 and self.inside(self.tip())
        return 18.0 * bool(held and (self.tip()[2] < self.rock or self.deep() > 0 and self.gaps().min() < 0))

    def on_color(self):
        with self.lock:
            pose, held = list(self.pose), self.width < 25 and not self.blind
        if self.goal:
            return                                                   # 움직이는 동안의 영상은 쓰지 않는다
        if self.drawn is None or self.drawn[0] != (pose, held):
            self.drawn = (pose, held), scene.draw(AREA, posx_to_matrix(pose), self.camera, TIP if held else None, high=HIGH)
        self.color.publish(Image(height=720, width=1280, encoding="rgb8", step=3840, data=self.drawn[1][..., ::-1].tobytes()))
        self.lens.publish(CameraInfo(k=scene.K.ravel().tolist()))


def run(tmp_path, monkeypatch, refuse="없음", wrong=0.0, spots=None, view=VIEW, **world):
    """노드를 끝까지 실행한다. 작업자는 refuse 가 든 물음만 거절하고, 간격은 실제 값에 wrong 을 더해 답한다. 반환 (종료 코드, 세계, 저장 폴더, 물음과 그때의 실제 상태)."""
    np.save(tmp_path / "he.npy", HANDEYE)
    (tmp_path / "bed.json").write_text(json.dumps(BED))
    args = ["robot:=" + World.robot, "gripper:=" + World.hand, "image:=" + Scene.images, "info:=" + Scene.info, "frames:=2", f"handeye:={tmp_path}/he.npy", "area:=lower",
            f"site:={PKG}/config/site.json", f"bed:={tmp_path}/bed.json", f"out:={tmp_path}/out", *([f"spots:={spots}"] if spots else [])]
    rclpy.init(args=["--ros-args", *(x for a in args for x in ("-p", a))])
    monkeypatch.setattr(stroke_node.rclpy, "init", lambda **_: None)
    monkeypatch.setattr(stroke_node.rclpy, "try_shutdown", lambda: None)
    w, ex, asked = Scene(**world), SingleThreadedExecutor(), []
    w.pose = list(view)

    def human(text):
        got = "" if refuse in text else "y"
        if "벽과 날 사이" in text:
            got = f"{w.gaps()[[name in text for name in lower_node.WALLS].index(True)] + wrong:.2f}"
        elif "모서리" in text:
            got = f"{lower_node.CORNER - w.deep():.2f}"
        asked.append((text, got, w.deep(), w.gaps(), len(w.calls)))
        return got
    monkeypatch.setattr(builtins, "input", human)
    ex.add_node(w)
    spin = threading.Thread(target=ex.spin)
    spin.start()
    try:
        code = lower_node.main()
    finally:
        ex.shutdown()
        spin.join()
        w.destroy_node()
        monkeypatch.undo()
        rclpy.shutdown()
    return code, w, next((tmp_path / "out").iterdir()), asked


def test_f8_8_whole_run(tmp_path, monkeypatch):
    code, w, out, asked = run(tmp_path, monkeypatch)
    log = (out / "run.log").read_text()
    assert code == 0, log
    rows = json.loads((out / "result.json").read_text())
    assert [r["spot"] for r in rows] == [1, 2, 3, 4, 5, 6] and all(map(lower_node.passed, rows)) and "간격: 통과 (6/6자리)" in log
    real = [a for a in asked if "모서리" in a[0]]                                                        # 내려가 있을 때의 실제 상태
    assert all(a[3].min() > 0 and abs(a[2] - lower_node.DEEP - 2.2) < 0.3 for a in real) and len(real) == 6
    for r, a in zip(rows, real):
        assert max(abs(a[3][lower_node.WALLS.index(k)] - v) for k, v in r["planned_mm"].items()) < 1     # F8-6: 틀린 곳에서 시작해도 계획한 간격이 된다
        assert r["moved_mm"] > 1 or abs(r["turned_deg"]) > 0.4                                             # 실제로 틀린 곳에서 시작했다
        assert abs(r["deep_by_photo_mm"] - a[2]) < 1
    assert "깊이: 불통과" in log                                                                           # 날끝이 2.2 mm 낮은 것을 알아낸다
    path = np.array(w.path)
    side, low = np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1) > 0.05, path[1:, 2] - gripper.BLADE - 2.2 + HIGH < lower_node.STUD
    assert not (side & low).any()                                                                       # 벽 돌기보다 낮은 곳에서는 옆으로 움직이지 않는다
    assert [c[1] for c in w.calls if c[0] == "grip"] == ["450", "c", "450"] and np.allclose(w.pose, VIEW, atol=0.01)


def test_f8_8_not_approved(tmp_path, monkeypatch):
    code, w, out, _ = run(tmp_path, monkeypatch, refuse="스크래퍼를 집고")
    assert code == 0 and not w.calls


def test_f8_8_not_approved_to_lower(tmp_path, monkeypatch):
    code, w, out, asked = run(tmp_path, monkeypatch, refuse="날을 내림")
    assert code == 0 and max(a[2] for a in asked if "스크래퍼를 집고" not in a[0]) < 0                       # 날끝이 벽 윗면보다 위에만 있었다
    assert len([a for a in asked if "날을 내림" in a[0]]) == 1 and np.allclose(w.pose, VIEW, atol=0.01)


def test_f8_8_touch(tmp_path, monkeypatch):
    code, w, out, asked = run(tmp_path, monkeypatch, rock=28.0)
    log = (out / "run.log").read_text()
    rows = json.loads((out / "result.json").read_text())
    assert code == 0 and [r["touched"] for r in rows] == [True] and "다음 자리로 가지 않음" in log and "간격: 불통과 (0/1" not in log
    stop = w.calls.index(("stop", 1))
    up = next(a for a in asked if "날을 올림" in a[0])
    assert up[4] == stop + 1 and 0 < up[2] < lower_node.DEEP + 2.2                                       # 멈춘 뒤 승인받기 전에는 움직이지 않았다


def test_f8_8_wrong_gap(tmp_path, monkeypatch):
    code, w, out, _ = run(tmp_path, monkeypatch, wrong=2.0)
    rows = json.loads((out / "result.json").read_text())
    assert code == 0 and [r["spot"] for r in rows] == [1] and not lower_node.passed(rows[0])


def test_f8_8_must_see_all_walls(tmp_path, monkeypatch):
    code, w, out, asked = run(tmp_path, monkeypatch, view=[340.0, VIEW[1], 190.0, *VIEW[3:]])
    log = (out / "run.log").read_text()
    assert code == 1 and not w.calls and not asked and ("벽 네 개가 모두 보이는 자리" in log or "벽마다 보여야 할" in log), log


def test_f8_8_blade_not_seen(tmp_path, monkeypatch):
    code, w, out, asked = run(tmp_path, monkeypatch, blind=True, spots=[1, 4])
    rows = json.loads((out / "result.json").read_text())
    assert code == 0 and len(rows) == 2 and all("reason" in r for r in rows) and not [a for a in asked if "날을 내림" in a[0]]


@pytest.mark.parametrize("n", lower_node.SPOTS)
def test_f8_10_camera_side(n):
    """F8-10: 자리마다 정한 방향으로 쥐면 카메라가 벽과 날을 모두 찾고 간격 오차가 1 mm 미만이다."""
    for seed in range(10):
        r = np.random.default_rng(1000 * n + seed)
        turn = r.uniform(0, 2 * np.pi)
        known = AREA.__class__(AREA.length, AREA.width, (AREA.center[0] + .7 * np.cos(turn), AREA.center[1] + .7 * np.sin(turn)), AREA.yaw + r.uniform(-.1, .1))      # 첫 사진으로 찾은 자리
        tip = np.array([r.uniform(-1.5, 1.5), r.uniform(-5, 0), gripper.BLADE + r.uniform(-1, 3), r.uniform(-4, 4), r.uniform(-.5, .5), r.uniform(-1, 1)])
        (u, v, yaw), (du, dv, dy) = lower_node.spot(known, n), lower_node.OFF
        off = lower_node.aside(u, yaw, known.length)                                              # 끝 벽 앞에서는 물러나서 잰다. 옆으로만 옮기므로 간격 오차는 내릴 자리에서도 같다
        assert (abs(off) > 40) == (n in (5, 6)) and (n not in (5, 6) or 0 < u + off < known.length)
        pose = posx_to_matrix(gripper.from_stroke((u + off + du, v + dv, u + off + du, v + dv, yaw + dy, stroke_node.UP, stroke_node.UP, 0.0), known, side=blade.START[:2])[0])
        image = scene.draw(AREA, pose, mounted(r.uniform(-1.5, 1.5, 2), r.uniform(-.3, .3, 3)), tip, high=HIGH, seed=seed)
        found, _ = walkway.find(image, scene.K, pose @ HANDEYE, known, hide=blade.cover(scene.K, HANDEYE))
        p, _ = blade.find(image, scene.K, HANDEYE)
        error = blade.gaps(p, pose, found) - blade.gaps(tip, pose, AREA)
        assert np.abs(error).max() < 1.0, (seed, np.round(error, 2))
