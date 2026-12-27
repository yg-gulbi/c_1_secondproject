"""F7-4, F7-7: docs/parts/flatten/pick-test.md. 스크래퍼를 틀어 놓은 시험용 세계에서 pick_test 를 실행한다."""
import builtins
import csv
import json
import threading
from types import SimpleNamespace

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("dsr_msgs2.srv")
pytest.importorskip("onrobot_rg_msgs.srv")
from rclpy.executors import SingleThreadedExecutor
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header

import dock_scene
from paving_flatten import grasp, pick_node, sand_sim as sim, stroke_node
from paving_flatten.height_map import posx_to_matrix
from test_grasp import HANDEYE, PICK, high
from world import P, VIEW, World


class Dock(World):
    """손잡이가 move 만큼 틀어진 받침. 홈의 여유 안에 들어가야 제대로 잡힌다."""
    name, images, depths, info = "f7_world", P + "/pick_image", P + "/pick_depth", P + "/pick_info"

    def __init__(self, move=(3.0, -4.0, 4.0), what={}, block=0.0, slip=False, z=sim.terrain(np.random.default_rng(3), 18.0), **world):
        self.accels = []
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

    def on_line(self, q, r):
        self.accels.append(q.acc[0])
        return super().on_line(q, r)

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
        header = Header(stamp=self.get_clock().now().to_msg())
        self.color.publish(Image(header=header, height=720, width=1280, encoding="bgr8", step=3840, data=self.drawn[1]))
        self.deep.publish(Image(header=header, height=720, width=1280, encoding="16UC1", step=2560, data=self.drawn[2]))
        self.lens.publish(CameraInfo(k=dock_scene.K.ravel().tolist()))


def run(tmp_path, monkeypatch, refuse="(거절하지 않음)", look=None, pick_mode="interactive", find_only=False,
        height_check=False, speed=None, clear=False, checked=None, **world):
    """반환 (종료 코드, 세계, 기록, 물음마다 그때까지의 명령 수)."""
    monkeypatch.setattr(grasp.find, "__defaults__", ((0.0, 0.0, 0.0), True))             # 가상 카메라에는 기준 사진의 어긋남이 없다
    np.save(tmp_path / "he.npy", HANDEYE)
    args = ["robot:=" + World.robot, "gripper:=" + World.hand, "image:=" + Dock.images, "depth:=" + Dock.depths, "info:=" + Dock.info, f"frames:={10 if height_check else 2}", "timeout:=60.0", f"handeye:={tmp_path}/he.npy", f"pick:={PICK}", f"out:={tmp_path}/out"]
    if height_check:
        args.append("height_check:=true")
    if pick_mode is not None and not find_only:
        args.append(f"pick_mode:={pick_mode}")
    if speed is not None:
        args.append(f"descent_speed:={speed}")
    if clear:
        args.append("air_path_clear:=true")
    if checked:
        args.append(f"checked_run:={checked}")
    if pick_mode in ("diagnostic", "recover"):
        monkeypatch.setattr(Dock, "on_color", lambda self: None)
    rclpy.init(args=["--ros-args", *(x for a in args for x in ("-p", a))])
    monkeypatch.setattr(stroke_node.rclpy, "init", lambda **_: None)
    monkeypatch.setattr(stroke_node.rclpy, "try_shutdown", lambda: None)
    if look:
        monkeypatch.setattr(pick_node.PickTest, "search", look)
    w, ex, asked = Dock(**world), SingleThreadedExecutor(), []

    def human(text):
        if pick_mode != "interactive":
            pytest.fail(f"pick_mode={pick_mode}에서 입력 요청: {text}")
        asked.append((text, len(w.calls)))
        return "" if refuse in text else "y"
    monkeypatch.setattr(builtins, "input", human)
    ex.add_node(w)
    spin = threading.Thread(target=ex.spin)
    spin.start()
    try:
        code = pick_node.look() if find_only else pick_node.main()
    finally:
        ex.shutdown()
        spin.join()
        w.destroy_node()
        monkeypatch.undo()
        rclpy.shutdown()
    return code, w, (max((tmp_path / "out").iterdir()) / "run.log").read_text(), asked


@pytest.mark.parametrize("height_check", [False, True])
def test_f7_1_find_scraper_read_only(tmp_path, monkeypatch, height_check):
    """높이 진단은 새 영상을 세 번 받고, 기본값은 기존처럼 한 번만 찾는다."""
    pose = [*PICK[:2], 182., *PICK[3:]]
    code, w, log, asked = run(tmp_path, monkeypatch, find_only=True, height_check=height_check, start=pose, move=(0., 0., 0.))
    assert code == 0 and not w.calls and not asked, log
    folder = next((tmp_path / "out").iterdir())
    if not height_check:
        assert (folder / "grasp.json").is_file() and not (folder / "height_check.json").exists()
        return
    report = json.loads((folder / "height_check.json").read_text())
    samples = [json.loads((folder / f"sample_{i}/grasp.json").read_text()) for i in range(1, 4)]
    assert report["complete"] and report["diagnostic_only"]
    assert report["median_top_mm"] == np.median([s["top"] for s in samples])
    assert all(s["pose"][2] == PICK[2] for s in samples)
    for key in ("color_stamps", "depth_stamps"):
        times = np.concatenate([s[key] for s in samples])
        assert len(times) == 30 and np.all(np.diff(times) > 0)


@pytest.mark.parametrize("fault", ["missing", "stale", "moved", "turned", "timeout"])
def test_f7_1_height_check_stops(tmp_path, fault):
    def sample_run(sample):
        assert sample <= 2
        stamps = list(range(10 * sample, 10 * sample + 10))
        result = dict(found=True, top=85., tcp=PICK, end_tcp=PICK.copy(), color_stamps=stamps, depth_stamps=stamps)
        if sample == 2:
            if fault == "missing":
                return dict(found=False, reason="인식 실패")
            if fault == "stale":
                result["depth_stamps"] = list(range(10, 20))
            if fault == "moved":
                result["end_tcp"][0] += 1
            if fault == "turned":
                result["end_tcp"][3] += 1
            if fault == "timeout":
                raise RuntimeError("시간 초과")
        return result

    node = SimpleNamespace(frames=10, out=tmp_path, run=sample_run, log=lambda text: None, pick=PICK)
    with pytest.raises(RuntimeError):
        pick_node.check_height(node)
    report = json.loads((tmp_path / "height_check.json").read_text())
    assert not report["complete"] and report["reason"] and report["tops_mm"] == [85.]
    assert "estimated_pick_z_mm" not in report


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


def test_f7_7_approach_only(tmp_path, monkeypatch):
    """F7-1은 손잡이 위에서 근접 인식까지 하고, 하강과 그리퍼 명령 없이 끝난다."""
    code, w, log, _ = run(tmp_path, monkeypatch, pick_mode="approach")
    assert code == 0 and "F7-1 접근 완료" in log, log
    assert w.calls and all(c[0] == "line" for c in w.calls)
    assert min(p[2] for p in w.path) >= stroke_node.TRAVEL - 0.1
    assert w.pose[2] == pytest.approx(stroke_node.TRAVEL)
    assert np.linalg.norm(np.subtract(w.pose[:2], np.add(PICK[:2], w.truth[:2]))) < grasp.APART
    folder = next((tmp_path / "out").iterdir())
    assert (folder / "near/grasp.json").is_file() and not (folder / "result.json").exists()


def test_f7_7_cycle_once(tmp_path, monkeypatch):
    """F7-3은 한 번만 잡아 들어 올리고 반납 후 복귀한다."""
    code, w, log, _ = run(tmp_path, monkeypatch, pick_mode="cycle")
    assert code == 0 and w.got and "잡기 통과" in log, log
    assert [c[1] for c in w.calls if c[0] == "grip"] == ["450", "c", "450"]
    assert not sideways_low(w) and np.allclose(w.pose, VIEW, atol=0.01)
    assert next(c[2] for c in w.calls if c[0] == "line" and c[1][2] == PICK[2]) == 10.0


@pytest.mark.parametrize("speed", [5.0, 7.5, 10.0])
def test_f7_7_descent_speed(speed):
    assert pick_node.check_speed(speed) == speed


@pytest.mark.parametrize("speed", [0., -1., 4.99, 10.01, np.nan, np.inf, -np.inf])
def test_f7_7_invalid_descent_speed(speed):
    with pytest.raises(ValueError, match="descent_speed"):
        pick_node.check_speed(speed)


def test_f7_7_slow_cycle(tmp_path, monkeypatch):
    code, w, log, asked = run(tmp_path, monkeypatch, pick_mode="cycle", look=answer(), speed=5.0, move=(0, 0, 0))
    assert code == 0 and not asked and w.got, log
    lines = [c for c in w.calls if c[0] == "line"]
    i = next(i for i, c in enumerate(lines) if c[1][2] == PICK[2])
    assert [c[2] for c in lines[i-1:i+2]] == [50., 5., 10.]
    assert w.accels[i-1:i+2] == [100., 20., 20.]
    assert [c[1] for c in w.calls if c[0] == "grip"] == ["450", "c", "450"]
    assert np.allclose(w.pose, VIEW, atol=0.01)


AIR_START = [*PICK[:2], stroke_node.TRAVEL, *PICK[3:]]


@pytest.mark.parametrize("speed", [None, 10.0])
def test_f7_7_diagnostic(tmp_path, monkeypatch, speed):
    start = AIR_START.copy()
    start[0] += 0.3
    start[2] += 0.4
    code, w, log, asked = run(tmp_path, monkeypatch, pick_mode="diagnostic", speed=speed, clear=True,
                              width=49.9, start=start)
    assert code == 0 and not asked, log
    assert [c[0] for c in w.calls] == ["line", "line", "line"]
    assert [c[2] for c in w.calls] == [10., speed or 5., 5.]
    assert w.accels == [20., 20., 10.]
    assert [c[1][2] for c in w.calls] == pytest.approx([PICK[2] + 45., PICK[2], start[2]])
    assert all(p[:2] + p[3:] == start[:2] + start[3:] for p in w.path)
    folder = next((tmp_path / "out").iterdir())
    report = json.loads((folder / "diagnostic.json").read_text())
    assert json.loads((folder / "start.json").read_text())["start"] == start
    assert report["returned"] == w.pose == start and report["end"][2] == pytest.approx(PICK[2])
    assert not (folder / "recover.json").exists()
    assert report["complete"] and report["descent_speed_mm_s"] == (speed or 5.)
    assert report["descent_peak_N"] == 0.0 and report["stop_N"] == 15.0
    assert not (folder / "result.json").exists()
    with (folder / "robot.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert rows[-1]["stage"] == "복귀"
    assert all(rows[-1][f"joint_torque{i}"] for i in range(1, 7))


@pytest.mark.parametrize("block", [130., 80.])
def test_f7_7_diagnostic_touch(tmp_path, monkeypatch, block):
    code, w, log, asked = run(tmp_path, monkeypatch, pick_mode="diagnostic", clear=True,
                              width=45., start=AIR_START, block=block)
    assert code == 1 and "Touch" in log and not asked, log
    assert [c[0] for c in w.calls] == ["line"] * (1 if block > 100 else 2) + ["stop"]
    assert w.pose[2] > block - 3 and w.calls[-1] == ("stop", 1)
    folder = next((tmp_path / "out").iterdir())
    assert not json.loads((folder / "diagnostic.json").read_text())["complete"]
    assert (folder / "recover.json").is_file() and "checked_run=run_" in log, log
    checked = log.split("checked_run=")[1].split()[0]
    code, up, log, asked = run(tmp_path, monkeypatch, pick_mode="recover", checked=checked, start=w.pose, width=45.)
    assert code == 0 and not asked and np.allclose(up.pose, AIR_START), log
    assert [c[0] for c in up.calls] == ["line"] and up.calls[0][2] == 5.0
    assert not sideways_low(up) and (folder / "recover.used").exists()
    code, retry, log, asked = run(tmp_path, monkeypatch, pick_mode="recover", checked=checked, start=w.pose, width=45.)
    assert code == 1 and not asked and not retry.calls, log


def test_f7_7_recover_cycle(tmp_path, monkeypatch):
    """그리퍼 닫기 전 힘 정지. 새 명령으로 위로 먼저 올라가서 근접 촬영 자리를 거쳐 출발점으로 간다."""
    grip = Dock.on_grip

    def opened(self, q, r):
        reply = grip(self, q, r)
        if q.command == "450":
            self.width = 45.0
        return reply

    monkeypatch.setattr(Dock, "on_grip", opened)
    monkeypatch.setattr(Dock, "on_color", lambda self: None)
    start = [VIEW[0] + 2., *VIEW[1:]]
    code, w, log, _ = run(tmp_path, monkeypatch, pick_mode="cycle", look=answer(second=(1., 0.)),
                          start=start, block=80.)
    assert code == 1 and "checked_run=run_" in log and w.calls[-1] == ("stop", 1), log
    assert [c[1] for c in w.calls if c[0] == "grip"] == ["450"]
    checked = log.split("checked_run=")[1].split()[0]
    code, up, log, asked = run(tmp_path, monkeypatch, pick_mode="recover", checked=checked, start=w.pose, width=45.)
    assert code == 0 and not asked and not sideways_low(up), log
    assert [c[0] for c in up.calls] == ["line"] * 3 and all(c[2] == 5.0 for c in up.calls)
    assert up.calls[0][1] == [*w.pose[:2], stroke_node.TRAVEL, *w.pose[3:]]
    assert up.calls[1][1] == AIR_START and up.pose == start


def interrupt_diagnostic(tmp_path, monkeypatch):
    """각 실패 조건마다 실제 정지 처리 경로를 지나 복귀 기록을 만든다."""
    monkeypatch.setattr(pick_node.PickTest, "still", lambda node: node.state()[1])
    code, w, log, _ = run(tmp_path, monkeypatch, pick_mode="diagnostic", clear=True,
                          width=49.9, start=AIR_START, block=80.)
    assert code == 1 and w.calls[-1] == ("stop", 1) and "checked_run=run_" in log, log
    return w.pose, log.split("checked_run=")[1].split()[0]


@pytest.mark.parametrize("fault, why", [
    ("holding", "쥐고 있는 폭"), ("width", "그리퍼 폭 또는 관절각"), ("pose", "진단 자세"),
    ("joints", "그리퍼 폭 또는 관절각"), ("force", "힘 변화 한도"), ("nan", "힘 데이터 오류"),
    ("tcp", "228 mm"), ("mode", "자동 모드"), ("busy", "정지해 있지 않음"),
    ("expired", "유효 시간"), ("changed", "정지 기록 불일치"), ("used", "recover.used"),
    ("other_run", "직전 실행"), ("missing", "checked_run과 recover"),
])
def test_f7_7_recover_guard(tmp_path, monkeypatch, fault, why):
    pose, checked = interrupt_diagnostic(tmp_path, monkeypatch)
    folder = next((tmp_path / "out").iterdir())
    kw = dict(pick_mode="recover", checked=checked, start=pose, width=49.9)
    if fault == "holding":
        kw["width"] = 19.6
    elif fault == "width":
        kw["width"] = 45.
    elif fault == "pose":
        pose[0] += 2.
    elif fault == "joints":
        monkeypatch.setattr(pick_node.PickTest, "joints", lambda node: [0.] * 6)
    elif fault in ("force", "nan"):
        monkeypatch.setattr(Dock, "force", lambda self: 15.1 if fault == "force" else np.nan)
    elif fault == "tcp":
        kw["length"] = 210.
    elif fault == "mode":
        kw["mode"] = 0
    elif fault == "busy":
        monkeypatch.setattr(Dock, "on_check", lambda self, q, r: setattr(r, "status", 2))
    elif fault == "expired":
        monkeypatch.setattr(pick_node, "RECOVERY_SECONDS", 0.)
    elif fault == "changed":
        record = folder / "recover.json"
        record.write_bytes(record.read_bytes() + b" ")
    elif fault == "used":
        (folder / "recover.used").touch()
    elif fault == "other_run":
        other = tmp_path / "other"
        other.mkdir()
        run(other, monkeypatch, pick_mode="diagnostic", clear=True, start=VIEW)
    elif fault == "missing":
        kw["checked"] = None
    code, w, log, asked = run(tmp_path, monkeypatch, **kw)
    assert code == 1 and why in log and not asked and not w.calls, log
    assert not (max((tmp_path / "out").iterdir()) / "recover.json").exists()


def test_f7_7_recover_wrong_number(tmp_path, monkeypatch):
    pose, checked = interrupt_diagnostic(tmp_path, monkeypatch)
    for bad in ("run_20261226_140121_402965", checked[:-1] + ("1" if checked[-1] == "0" else "0")):
        code, w, log, _ = run(tmp_path, monkeypatch, pick_mode="recover", checked=bad, start=pose, width=49.9)
        assert code == 1 and not w.calls, log
    code, w, log, asked = run(tmp_path, monkeypatch, pick_mode="recover", checked=checked, start=pose, width=49.9)
    assert code == 0 and not asked and len(w.calls) == 1, log


@pytest.mark.parametrize("separate", [False, True])
def test_f7_7_recover_touch_on_rise(tmp_path, monkeypatch, separate):
    if separate:
        pose, checked = interrupt_diagnostic(tmp_path, monkeypatch)
        kw = dict(pick_mode="recover", checked=checked, start=pose)
    else:
        kw = dict(pick_mode="diagnostic", clear=True, start=AIR_START)
    monkeypatch.setattr(Dock, "force", lambda self: 15.2 if len(self.calls) == (1 if separate else 3)
                        and self.pose[2] > 90. else 0.)
    code, w, log, asked = run(tmp_path, monkeypatch, width=49.9, **kw)
    assert code == 1 and not asked and "중단 Touch" in log and "checked_run=" not in log, log
    assert [c[0] for c in w.calls] == ["line"] * (1 if separate else 3) + ["stop"]
    folder = max((tmp_path / "out").iterdir())
    assert not (folder / "recover.json").exists() and not (folder / "return.json").exists()
    if separate:
        code, retry, log, _ = run(tmp_path, monkeypatch, width=49.9, **kw)
        assert code == 1 and not retry.calls, log
    else:
        assert not json.loads((folder / "diagnostic.json").read_text())["complete"]


@pytest.mark.parametrize("fault", ["stop_failure", "emergency", "operator", "lost"])
def test_f7_7_recover_no_record(tmp_path, monkeypatch, fault):
    stop = Dock.on_stop

    def on_stop(self, q, r):
        stop(self, q, r)
        if fault == "stop_failure":
            r.success = False

    ask = pick_node.PickTest.ask

    def query(node, kind, path, **kwargs):
        if node.moved and path == "motion/check_motion" and fault == "operator":
            raise KeyboardInterrupt
        if node.interrupted is not None and path == "system/get_robot_state":
            if fault == "lost":
                raise RuntimeError("통신 끊김")
            if fault == "emergency":
                return SimpleNamespace(robot_state=6)
        return ask(node, kind, path, **kwargs)

    monkeypatch.setattr(Dock, "on_stop", on_stop)
    monkeypatch.setattr(pick_node.PickTest, "ask", query)
    code, w, log, asked = run(tmp_path, monkeypatch, pick_mode="diagnostic", clear=True,
                              width=49.9, start=AIR_START, block=130.)
    assert code == 1 and not asked and "checked_run=" not in log, log
    assert [c[0] for c in w.calls] == ["line", "stop"]
    assert not (next((tmp_path / "out").iterdir()) / "recover.json").exists()


@pytest.mark.parametrize("kw, why", [
    (dict(clear=False), "air_path_clear"),
    (dict(pick_mode="cycle"), "air_path_clear"),
    (dict(start=VIEW), "진단 자세"),
    (dict(start=[*PICK[:2], 70.17, *PICK[3:]]), "찍는 자리에서 시작"),
    (dict(width=0.), "45~50"),
    (dict(width=19.6), "쥐고 있는 폭"),
    (dict(speed=10.1), "descent_speed"),
    (dict(mode=0), "자동 모드"),
    (dict(length=210.), "228 mm"),
])
def test_f7_7_diagnostic_guard(tmp_path, monkeypatch, kw, why):
    opts = dict(pick_mode="diagnostic", clear=True, start=AIR_START, width=45.) | kw
    code, w, log, asked = run(tmp_path, monkeypatch, **opts)
    assert code == 1 and not w.calls and not asked and why in log, log


@pytest.mark.parametrize("fault, why", [("pose", "출발 자세"), ("force", "힘 변화"), ("nan", "힘 데이터")])
def test_f7_7_diagnostic_change_before_move(tmp_path, monkeypatch, fault, why):
    """기준 측정이 끝나고 첫 명령을 보내기 직전의 변화를 모의한다."""
    def change(node):
        def state(self):
            pos, force = AIR_START.copy(), np.zeros(3)
            if fault == "pose":
                pos[0] += 2.
            else:
                force[0] = np.nan if fault == "nan" else 15.01
            return pos, force
        monkeypatch.setattr(stroke_node.OneStroke, "state", state)
        return np.zeros(3)

    monkeypatch.setattr(pick_node.PickTest, "still", change)
    code, w, log, asked = run(tmp_path, monkeypatch, pick_mode="diagnostic", clear=True, start=AIR_START, width=45.)
    assert code == 1 and not w.calls and not asked and why in log, log


def test_f7_7_diagnostic_lost_force(tmp_path, monkeypatch):
    """측정이 끊기면 파일에 중단을 기록하기 전에 정지를 요청한다."""
    events = []
    stop, log = Dock.on_stop, pick_node.PickTest.log

    def on_stop(self, q, r):
        events.append("stop")
        return stop(self, q, r)

    def record(self, text):
        if text.startswith("중단"):
            events.append("log")
        log(self, text)

    monkeypatch.setattr(Dock, "on_stop", on_stop)
    monkeypatch.setattr(pick_node.PickTest, "log", record)
    monkeypatch.setattr(Dock, "force", lambda self: np.nan if self.pose[2] < 120 else 0.0)
    code, w, text, _ = run(tmp_path, monkeypatch, pick_mode="diagnostic", clear=True, start=AIR_START, width=45.)
    assert code == 1 and "힘 데이터 오류" in text and events == ["stop", "log"], text
    assert [c[0] for c in w.calls] == ["line", "stop"]


def test_f7_7_missing_mode(tmp_path, monkeypatch):
    """기존처럼 모드를 빼고 실행하면 상태 조회와 촬영 전, 질문이나 이동 없이 종료한다."""
    def unexpected(*args, **kwargs):
        pytest.fail("모드 미지정 상태에서 로봇 조회 또는 촬영")

    monkeypatch.setattr(pick_node.PickTest, "check", unexpected)
    code, w, log, asked = run(tmp_path, monkeypatch, pick_mode=None, look=unexpected)
    assert code == 1 and not w.calls and not asked and "pick_mode 미지정" in log, log


@pytest.mark.parametrize("pick_mode", ["approch", "cycles"])
def test_f7_7_invalid_mode(tmp_path, monkeypatch, pick_mode):
    code, w, log, _ = run(tmp_path, monkeypatch, pick_mode=pick_mode)
    assert code == 1 and not w.calls and "알 수 없는 pick_mode" in log, log


@pytest.mark.parametrize("pick_mode", ["approach", "cycle"])
def test_f7_7_low_start(tmp_path, monkeypatch, pick_mode):
    code, w, log, _ = run(tmp_path, monkeypatch, pick_mode=pick_mode, start=[*VIEW[:2], 79.35, *VIEW[3:]])
    assert code == 1 and not w.calls and "찍는 자리에서 시작" in log, log


@pytest.mark.parametrize("what", [dict(scraper=False), dict(scraper=False, roller=False)], ids=["롤러만", "빈 받침"])
@pytest.mark.parametrize("pick_mode", ["interactive", "cycle"])
def test_f7_7_nothing(tmp_path, monkeypatch, what, pick_mode):
    code, w, log, asked = run(tmp_path, monkeypatch, what=what, pick_mode=pick_mode)
    assert code == 1 and not w.calls and not asked and "스크래퍼를 찾지 못해 움직이지 않음" in log, log


def test_f7_7_not_approved(tmp_path, monkeypatch):
    code, w, log, _ = run(tmp_path, monkeypatch, refuse="바로 위로 감")
    assert code == 0 and not w.calls


def test_f7_7_not_approved_to_grab(tmp_path, monkeypatch):
    code, w, log, _ = run(tmp_path, monkeypatch, refuse="내려가 잡음")
    assert code == 0 and not [c for c in w.calls if c[0] == "grip"] and min(p[2] for p in w.path) > stroke_node.TRAVEL - 0.1


@pytest.mark.parametrize("pick_mode", ["interactive", "cycle"])
def test_f7_7_touch(tmp_path, monkeypatch, pick_mode):
    """손가락이 손잡이 윗면에 닿으면 바로 멈추고 그리퍼를 닫지 않는다."""
    code, w, log, _ = run(tmp_path, monkeypatch, pick_mode=pick_mode, block=PICK[2] + 34)
    assert code == 1 and "Touch" in log and w.calls[-1] == ("stop", 1) and [c[1] for c in w.calls if c[0] == "grip"] == ["450"]
    assert w.pose[2] > PICK[2] + 28


def answer(found=True, off=(0.0, 0.0), second=(0.0, 0.0), reason="가려짐"):
    """F7-4: 찾는 방법을 정해진 자세를 주는 것으로 바꾼다."""
    def look(self, name, last=True):
        d = np.add(off, second) if last else np.array(off)
        pose = [PICK[0] + d[0], PICK[1] + d[1], *PICK[2:]]
        return dict(found=found or not last, reason=reason, pose=pose, picture="x.png", moved_mm=d.tolist(), turned_deg=0.0, tcp=self.state()[0])
    return look


def test_f7_4_other_finder(tmp_path, monkeypatch):
    code, w, log, _ = run(tmp_path, monkeypatch, look=answer(), move=(0, 0, 0))
    assert code == 0 and "잡기 통과" in log and w.got


@pytest.mark.parametrize("kw, why", [(dict(found=False), "가려짐"), (dict(second=(7.0, 0.0)), "7.0 mm 다름")])
@pytest.mark.parametrize("pick_mode", ["interactive", "approach", "cycle"])
def test_f7_7_second_look(tmp_path, monkeypatch, kw, why, pick_mode):
    """바로 위에서 못 찾거나 처음과 많이 다르면 내려가지 않는다."""
    code, w, log, _ = run(tmp_path, monkeypatch, pick_mode=pick_mode, look=answer(**kw), move=(0, 0, 0))
    assert code == 1 and "잡지 않고 멈춤" in log and why in log and min(p[2] for p in w.path) > stroke_node.TRAVEL - 0.1


def test_f7_7_cycle_camera_pose_changed(tmp_path, monkeypatch):
    def stale(self, name, last=True):
        result = answer()(self, name, last)
        if last:
            result["tcp"][0] += 2.0
        return result

    code, w, log, _ = run(tmp_path, monkeypatch, pick_mode="cycle", look=stale)
    assert code == 1 and "근접 촬영 후 로봇 자세가 달라져" in log, log
    assert not any(c[0] == "grip" for c in w.calls)
    assert min(p[2] for p in w.path) >= stroke_node.TRAVEL - 0.1


@pytest.mark.parametrize("pick_mode", ["interactive", "cycle"])
def test_f7_7_bad_grip(tmp_path, monkeypatch, pick_mode):
    """홈에 들어가지 않으면 들어 올리지 않는다."""
    code, w, log, _ = run(tmp_path, monkeypatch, pick_mode=pick_mode, look=answer(off=(2.0, 0.0)), move=(0, 0, 0))
    k = w.calls.index(("grip", "c"))
    assert code == 1 and "들어 올리지 않음" in log and [c[0] for c in w.calls[k + 1:]] == ["stop"]


@pytest.mark.parametrize("pick_mode", ["interactive", "cycle"])
def test_f7_7_dropped(tmp_path, monkeypatch, pick_mode):
    code, w, log, _ = run(tmp_path, monkeypatch, pick_mode=pick_mode, look=answer(), move=(0, 0, 0), slip=True)
    assert code == 1 and "놓침" in log and "잡기 통과" not in log
