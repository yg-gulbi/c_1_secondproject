"""F15, F17-2, F19-1, F20: docs/branches/flatten.md 의 flatten_node.py 줄. 정책 대신 정해 둔 쓸기를 준다."""
import json
import threading
import time
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("dsr_msgs2.srv")
pytest.importorskip("onrobot_rg_msgs.srv")
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import CameraInfo, Image

import scene
from paving_flatten import blade, choose, flatten_node, gripper, planner, rim, sand_sim as sim, stroke_node
from paving_flatten.evaluate import WALLS
from paving_flatten.height_map import posx_to_matrix
from test_height_map import PKG
from world import AREA, BED, HANDEYE, HIGH, P, VIEW, World, reach

Z = sim.terrain(np.random.default_rng(3), 22.5)
EDGE = sim.limit([[304.0, 40.0, 60.0, 40.0, 3.0, 26.0, 26.0, 0.0], [0.0, 40.0, 240.0, 40.0, 3.0, 26.0, 26.0, 0.0]],           # 양 끝 벽에 계획 규칙이 허락하는 만큼 붙은 쓸기. 둘째는 카메라가 인도 바깥을 본다
                 p=sim.Params(clear=flatten_node.CLEAR))


class Robot(World):
    """색 카메라까지 있는 시험용 로봇."""
    image, info = P + "/image", P + "/info"

    def __init__(self, *a, **k):
        self.drawn = None
        super().__init__(*a, **k)
        self.pictures, self.infos = self.create_publisher(Image, self.image, 1), self.create_publisher(CameraInfo, self.info, 5)
        self.create_timer(0.1, self.on_picture)

    def on_picture(self):
        if self.goal or not self.pictures.get_subscription_count():
            return
        if self.pose != self.drawn:
            E, self.drawn = np.eye(4), list(self.pose)
            E[2, 3] = HIGH
            tip = np.array([0, 0, 49.6, 0, 0, 0]) if self.width < 25 else None
            self.picture = Image(height=720, width=1280, encoding="rgb8", step=3840,
                                 data=scene.draw(AREA, posx_to_matrix(self.pose), HANDEYE @ E, tip, high=HIGH)[..., ::-1].tobytes())
        self.picture.header.stamp = self.get_clock().now().to_msg()
        self.picture.header.frame_id = "f5_color"
        self.pictures.publish(self.picture)
        self.infos.publish(CameraInfo(header=self.picture.header, width=1280, height=720, k=scene.K.ravel().tolist()))


def run(tmp_path, monkeypatch, acts=EDGE, last=2, each=False, view=None, kind=Robot, more={}, **world):
    """노드를 처음부터 끝까지 실행한다. acts: n 번째 쓸기, more: 더 줄 파라미터. 반환 (종료 코드, 시험용 세계, 기록)."""
    np.save(tmp_path / "he.npy", HANDEYE)
    (tmp_path / "bed.json").write_text(json.dumps(BED))
    args = dict(robot=World.robot, gripper=World.hand, topic=World.points, color_frame="f5_color", extrinsics="/f5/extrinsics", handeye=tmp_path / "he.npy", area="lower",
                site=PKG / "config/site.json", out=tmp_path / "out", bed=tmp_path / "bed.json", image=Robot.image, info=Robot.info, frames=2, go="true", each=str(each).lower())
    args |= ({"view": str([float(v) for v in view])} if view else {}) | more
    rclpy.init(args=["--ros-args", *(x for k, v in args.items() for x in ("-p", f"{k}:={v}"))])
    monkeypatch.setattr(stroke_node.rclpy, "init", lambda **_: None)
    monkeypatch.setattr(stroke_node.rclpy, "try_shutdown", lambda: None)
    monkeypatch.setattr(flatten_node, "LAST", last)
    if acts is not None:
        monkeypatch.setattr(flatten_node.Flatten, "choose", lambda self, z, n, p, flip=0: choose.flipped(acts[n], flip))
    w, ex = kind(Z, **world), SingleThreadedExecutor()
    ex.add_node(w)
    spin = threading.Thread(target=ex.spin)
    spin.start()
    try:
        code = flatten_node.main()
    finally:
        ex.shutdown()
        spin.join()
        w.destroy_node()
        monkeypatch.undo()
        rclpy.shutdown()
    return code, w, next((tmp_path / "out").glob("*/robot.csv")).with_name("run.log").read_text()


grips = lambda w: [c[1] for c in w.calls if c[0] == "grip"]
low = lambda w: min(c[1][2] for c in w.calls if c[0] == "line" and c[1][1] > -190)              # 인도 위에서 가장 낮게 간 높이 (받침은 Y -223)


def sent(w):
    """인도 위에서 날을 내린 뒤 보낸 자세."""
    return [c[1] for c in w.calls if c[0] == "line" and c[1][1] > -190 and c[1][2] < 80]


def test_f15_1_holds_until_the_end(tmp_path, monkeypatch):
    """스크래퍼를 한 번 집어 두 번 쓸고 한 번 놓는다. 색 영상으로 중심을 구하지 못해도 깊이 지도로 이어서 쓴다."""
    code, w, log = run(tmp_path, monkeypatch)
    assert code == 0, log
    assert grips(w) == ["450", "c", "450"] and log.count("번째 쓸기") == 2 and "이 쓸기는" not in log and "2번 쓸어도" in log
    assert log.count("깊이 지도의 벽 자리를 씀") == 3 and np.allclose(w.pose, VIEW, atol=0.01)
    assert max(reach(c[1]) for c in w.calls if c[0] == "line") < stroke_node.REACH + 0.1            # 먼 쪽 끝에서도 팔을 더 펴지 않는다
    folder = next((tmp_path / "out").glob("*/robot.csv")).parent
    assert sent(w) == [q for i in (1, 2) for q in json.loads((folder / f"plan_{i}.json").read_text())["gripper_poses"]]


def refuse(monkeypatch, times):
    real, seen = flatten_node.Flatten.checked, []

    def checked(self, *a):
        seen.append(1)
        if len(seen) <= times:
            raise flatten_node.Refused("시험")
        return real(self, *a)
    monkeypatch.setattr(flatten_node.Flatten, "checked", checked)


def test_f15_2_takes_another_stroke(tmp_path, monkeypatch):
    """계산에서 거절된 쓸기는 날을 내리지 않고 다른 쓸기로 이어서 한다."""
    refuse(monkeypatch, 1)
    code, w, log = run(tmp_path, monkeypatch, last=1)
    assert code == 0 and "이 쓸기는 하지 않음: 시험" in log and grips(w) == ["450", "c", "450"] and abs(w.act[2] - 244) < 1.0      # 길이 방향으로 뒤집은 쓸기


def test_f15_3_gives_up_safely(tmp_path, monkeypatch):
    """네 쓸기가 모두 거절되면 스크래퍼를 집지도 않고 끝낸다."""
    refuse(monkeypatch, 99)
    code, w, log = run(tmp_path, monkeypatch)
    assert code == 1 and log.count("이 쓸기는 하지 않음") == 4 and not w.calls, log


def mock_overview(monkeypatch):
    see = flatten_node.Flatten.see

    def photo(self, name):
        area, z, info, got = see(self, name)
        # 가상 카메라의 깊이-색 변환은 항등. 실제 벽 위치는 AREA로 고정이다.
        info.update(T_color_cloud_from="카메라 공장 보정값", bed_faces=[[.5, .5]] * 3, bed_shift=[0.] * 3)
        return area, z, info, got

    monkeypatch.setattr(flatten_node.Flatten, "see", photo)


def test_f17_2_view_only_does_not_pick(tmp_path, monkeypatch):
    mock_overview(monkeypatch)
    code, w, log = run(tmp_path, monkeypatch, more=dict(frames=5, go="false"))
    assert code == 0 and not w.calls and "정지 지도 양옆 경계" in log, log
    folder = next((tmp_path / "out").glob("*/map_0"))
    assert (folder / "walls.json").is_file() and (folder / "wall_view.npz").is_file()


STRAIGHT = np.array([35., 40., 263., 40., 7., 26., 26., 0.])


def test_f19_1_section_is_used_before_prediction():
    p = sim.Params(clear=flatten_node.CLEAR)
    action = sim.limit([0., 40., 276., 40., 4., 26., 26., 0.], p=p)[0]
    node = SimpleNamespace(options={}, side=[0., 0.], choose=lambda *args: action)
    node.allow = lambda *args: stroke_node.OneStroke.allow(node, *args)
    chosen, _, _, predicted = flatten_node.Flatten.checked(node, Z, 0, p, 0)
    assert chosen[0] - action[0] == pytest.approx(.9 * np.cos(np.deg2rad(4.)))
    assert np.array_equal(chosen[4:5], action[4:5])
    assert np.array_equal(predicted.z, sim.Bed(Z, WALLS, p).push(chosen).z)
    action[0] = 0.
    with pytest.raises(flatten_node.Refused, match="계획 범위"):
        flatten_node.Flatten.checked(node, Z, 0, p, 0)


def test_f19_1_centered_policy_grid(tmp_path):
    reference = replace(AREA, length=304.79, width=80.21, yaw=.2)
    grid = replace(reference, length=304., width=80.)
    indices = np.indices(sim.SHAPE).reshape(2, -1).T
    xy = grid.to_base((indices + .5) * sim.CELL)
    heights = (indices[:, 0] + 2 * indices[:, 1]) % 17 + 10.
    np.savez(tmp_path / "raw.npz", points=np.repeat(np.column_stack((xy, heights)), 3, axis=0))
    stub = SimpleNamespace(out=str(tmp_path), set_reference=lambda *_: setattr(stub, "reference", reference))
    area, z = flatten_node.Flatten.follow(stub, ".", AREA, None, dict(T_base_cloud=np.eye(4), z_max=45.))
    assert area == grid and stub.reference == reference
    inner = heights.reshape(sim.SHAPE)[2:-2, 2:-2]
    np.testing.assert_array_equal(z, np.pad(inner, 2, mode="edge"))


def test_f20_2_bad_centerline_uses_depth():
    """색 영상에서 벽을 못 찾아도 멈추지 않는다. 벽이 제자리면 깊이 지도를 그대로 쓴다."""
    def missing(*_):
        raise ValueError("전체 사진에서 양옆 벽이 충분히 보이지 않음")
    logs = []
    stub = SimpleNamespace(set_reference=missing, shift=np.zeros(2), log=logs.append)
    area, z = flatten_node.Flatten.follow(stub, ".", AREA, Z, dict(bed_faces=[[.65, .65]] * 3))
    assert area is AREA and z is Z and stub.reference is None and "깊이 지도의 벽 자리를 씀" in logs[0]


@pytest.mark.parametrize("mode", ["plan", "clear", "force"])
def test_f20_1_sends_the_plan_as_it_is(tmp_path, monkeypatch, mode):
    """내리기 전에 사진을 찍거나 옮겨 맞추지 않고 계획한 BASE 두 자세를 그대로 보낸다."""
    class AbsoluteRobot(Robot):
        def on_line(self, q, r):
            self.calls.append(("frame", q.ref, q.mode))
            super().on_line(q, r)
    mock_overview(monkeypatch)
    monkeypatch.setattr(blade, "find", lambda *_: pytest.fail("날 측정"))
    monkeypatch.setattr(rim, "find", lambda *_, **__: pytest.fail("벽 간격 측정"))
    more = dict(frames=5, blade_side="[-0.3, -2.5]", go="false" if mode == "plan" else "true")
    code, w, log = run(tmp_path, monkeypatch, acts=[STRAIGHT], last=1, kind=AbsoluteRobot, more=more,
                       hit=21. if mode == "force" else 0.)
    folder = next((tmp_path / "out").glob("*/robot.csv")).parent
    plan = json.loads((folder / "plan_1.json").read_text())
    walls = json.loads((folder / "map_0/walls.json").read_text())
    area = replace(AREA, **plan["plan_area"])
    assert (area.length, area.width) == (304., 80.)
    assert area.center == walls["area"]["center"] and area.yaw == walls["area"]["yaw"]
    assert plan["blade_side"] == [-.3, -2.5]
    assert plan["gripper_poses"] == gripper.from_stroke(plan["act"], area, side=plan["blade_side"])
    assert not list(tmp_path.glob("**/capture.json"))
    if mode == "plan":
        assert code == 0 and not w.calls, log
        return
    assert all(c == ("frame", 0, 0) for c in w.calls if c[0] == "frame")
    if mode == "force":
        assert code == 1 and w.calls[-1] == ("stop", 1) and grips(w) == ["450", "c"] and "힘이 21.0 N" in log, log
        return
    assert code == 0 and grips(w) == ["450", "c", "450"] and np.allclose(w.pose, VIEW, atol=.01), log
    assert sent(w) == plan["gripper_poses"]
    # 시작 자리 위로 간 뒤 옆으로 옮기지 않고 곧게 내린다.
    moves = [c[1] for c in w.calls if c[0] == "line"]
    first = moves.index(plan["gripper_poses"][0])
    assert moves[first - 1][:2] == plan["gripper_poses"][0][:2] and moves[first - 1][3:] == plan["gripper_poses"][0][3:]
    assert json.loads((folder / "result_1.json").read_text())["act"] == plan["act"]


@pytest.mark.parametrize("speed", [None, 10.0, 30.0])
def test_f21_1_sweep_speed(tmp_path, monkeypatch, speed):
    """쓰는 이동만 sweep_speed 로 가고 내리기 2, 들기 50 mm/s 는 그대로다."""
    class SpeedRobot(Robot):
        def on_line(self, q, r):
            self.calls.append(("speed", list(q.pos), q.vel[0], q.acc[0]))
            super().on_line(q, r)
    code, w, log = run(tmp_path, monkeypatch, acts=[STRAIGHT], last=1, kind=SpeedRobot,
                       more={} if speed is None else dict(sweep_speed=speed))
    assert code == 0, log
    folder = next((tmp_path / "out").glob("*/robot.csv")).parent
    start, end = json.loads((folder / "plan_1.json").read_text())["gripper_poses"]
    moves = [c[1:] for c in w.calls if c[0] == "speed"]
    i = next(k for k, m in enumerate(moves) if m[0] == start)
    want = speed or 30.0
    assert moves[i + 1][0] == end and [m[1] for m in moves[i:i + 3]] == [2.0, want, 50.0]
    assert moves[i + 1][2] == 2 * want and f"sweep_speed={want} mm/s" in log


@pytest.mark.parametrize("speed", [9.9, 30.1, float("nan")])
def test_f21_2_sweep_speed_guard(tmp_path, monkeypatch, speed):
    """범위 밖 속도는 움직이기 전에 끝낸다."""
    code, w, log = run(tmp_path, monkeypatch, more=dict(sweep_speed=".nan" if np.isnan(speed) else speed))
    assert code == 1 and not w.calls and "sweep_speed" in log, log


def test_f15_4_force_stops_in_place(tmp_path, monkeypatch):
    """힘이 20 N 넘게 변하면 그 자리에 멈춘다. 스크래퍼를 반납하러 움직이지 않는다."""
    code, w, log = run(tmp_path, monkeypatch, hit=21.0)
    assert code == 1 and "힘이 21.0 N" in log and w.calls[-1] == ("stop", 1) and grips(w) == ["450", "c"] and w.pose[2] < 70


def test_f15_5_records_never_stop_it(tmp_path, monkeypatch):
    """그림, 비교, 벽 위 자갈 기록이 실패해도 끝까지 쓴다."""
    def broken(self, *a, **k):
        raise OSError("시험")
    for name in ("save", "compare", "spilled"):
        monkeypatch.setattr(flatten_node.Flatten, name, broken)
    code, w, log = run(tmp_path, monkeypatch, last=1)
    assert code == 0 and log.count("기록하지 못함") == 3 and grips(w) == ["450", "c", "450"]


LOW = [620.1, 151.6, 42.5, 148.2, 179.94, 148.7]                                               # 위쪽 인도 위에 낮게 멈춘 자리 (2026-12-24 19:48 의 실제 자리)


def test_f15_7_goes_to_the_view_first(tmp_path, monkeypatch):
    """낮은 곳에서 시작해도 곧게 위로 올라간 뒤 찍는 자리로 가서 쓴다."""
    code, w, log = run(tmp_path, monkeypatch, last=1, start=LOW, view=VIEW)
    assert code == 0, log
    assert w.calls[0][:2] == ("line", [*LOW[:2], stroke_node.TRAVEL, *LOW[3:]]) and w.calls[1] == ("joint", VIEW, flatten_node.SPIN)
    assert grips(w) == ["450", "c", "450"] and np.allclose(w.pose, VIEW, atol=0.01) and sum(c[0] == "joint" for c in w.calls) == 1


@pytest.mark.parametrize("world, view, why, moves", [
    (dict(width=73.0), VIEW, "쥐고 있는 폭", []),                                                 # 블록을 쥐고 있으면 조금도 움직이지 않는다
    ({}, [*VIEW[:2], 150.0, *VIEW[3:]], "낮아지거나", ["line"]),                                    # 가는 길이 낮으면 위로만 올라가고 돌지 않는다
    ({}, None, "찍는 자리에서 시작", [])])                                                           # view 를 주지 않으면 앞과 같다
def test_f15_7_refuses_to_go(tmp_path, monkeypatch, world, view, why, moves):
    code, w, log = run(tmp_path, monkeypatch, start=LOW, view=view, **world)
    assert code == 1 and why in log and [c[0] for c in w.calls if c[0] != "stop"] == moves, log


def test_f15_8_late_in_the_air(tmp_path, monkeypatch):
    """팔이 닿지 않는 높이로 지나가려 하면(고치기 전) 실제처럼 도착하지 못한다. 그래도 멈추지 않고 다른 쓸기를 고른다."""
    monkeypatch.setattr(stroke_node, "REACH", 800.0)
    monkeypatch.setattr(stroke_node, "AIR", 1.0)
    code, w, log = run(tmp_path, monkeypatch, last=1)
    assert code == 0 and "이 쓸기는 하지 않음: 시작 자리 위로: 목표까지" in log and grips(w) == ["450", "c", "450"] and w.act[0] < 20, log


@pytest.mark.parametrize("blocked, code", [(2, 0), (99, 1)])
def test_f15_9_waits_for_hands(tmp_path, monkeypatch, blocked, code):
    """인도가 손에 가리면 기다린다. 치워지고 CALM 초가 지나야 움직이고, 끝까지 치워지지 않으면 움직이지 않고 끝낸다."""
    real, seen, when = flatten_node.Flatten.see, [], []

    def see(self, name):
        seen.append(name)
        when.append(time.monotonic())
        if len(seen) <= blocked:
            raise RuntimeError("확인된 칸 30%")
        return real(self, name)
    monkeypatch.setattr(flatten_node.Flatten, "see", see)
    monkeypatch.setattr(flatten_node, "CALM", 3.0)
    monkeypatch.setattr(flatten_node, "WAIT", 60.0 if code == 0 else 4.0)
    first = []
    go = flatten_node.Flatten.pick
    monkeypatch.setattr(flatten_node.Flatten, "pick", lambda self: (first.append(time.monotonic()), go(self)))
    got, w, log = run(tmp_path, monkeypatch, last=1)
    assert got == code and log.count("기다림:") == min(blocked, len(seen)), log
    assert (first[0] - when[1] >= 3.0 and grips(w) == ["450", "c", "450"]) if code == 0 else [c[0] for c in w.calls] == [], log


def test_f15_10_gravel_is_not_a_wall():
    """끝 벽 옆에 쌓인 자갈 때문에 벽이 옮겨진 것으로 보지 않는다. 진짜로 옮겨진 것은 따라간다."""
    side = [[0.65, 0.65]] * 2
    settle = flatten_node.settle
    assert np.allclose(settle([[-1.1, 8.4], *side], [0, 0]), [-1.75, 0]) and np.allclose(settle([[0.6, 7.4], *side], [0, 0]), [-0.05, 0])       # 가상 실행에서 -4.5, -3.2 로 잘못 읽은 지도
    assert np.allclose(settle([[np.nan, 6.0], [np.nan, np.nan], [0.65, 5.0]], [-0.4, 0.3]), [-0.4, 0.15])                                 # 자갈이 벽만큼 높아 못 읽은 쪽
    assert np.allclose(settle([[3.65, -2.35], [2.65, -1.35], [2.65, -1.35]], [0, 0]), [3.0, 2.0])                                         # 벽이 정말 옮겨졌을 때
    assert np.allclose(settle([[0.0, 0.2], *side], [0, 0]), [-0.1, 0])


def test_f15_11_real_depth_and_gentle():
    """파인 깊이를 전후 지도에서 바로 재고, 많이 미는 쓸기는 날끝을 올린다."""
    z = planner.rough(Z, 6.0)
    for dig, act in ((2.2, [280.0, 40.0, 28.0, 40.0, -3.0, 25.5, 25.5, 0.0]), (3.4, [20.0, 40.0, 276.0, 40.0, 5.0, 25.0, 24.8, 0.0]), (3.0, [60.0, 25.0, 250.0, 50.0, 20.0, 25.5, 25.0, 0.0])):
        after = sim.Bed(z, WALLS, sim.Params(dig=dig)).push(np.array(act)).z + np.random.default_rng(0).normal(0, 0.3, z.shape)
        assert abs(choose.cut_depth(z, after, np.array(act)) - dig) < 0.25
    assert choose.cut_depth(z, z, np.array([100.0, 40.0, 140.0, 40.0, 0.0, 25.0, 25.0, 0.0])) is None      # 짧은 쓸기는 재지 않는다
    p, act = sim.Params(dig=3.2), np.array([20.0, 40.0, 276.0, 40.0, 0.0, 24.0, 24.4, 0.5])
    new = choose.gentle(z, act, p)
    assert sim.sweep(z, act, p)[1][0] > choose.GENTLE >= sim.sweep(z, new, p)[1][0] > choose.LEAST - 2
    high = planner.rough(Z, 10.0) + 2.0                                                             # 자갈이 벽보다 높이 솟아도 헛쓸기를 하지 않는다
    assert sim.sweep(high, choose.gentle(high, act, p), p)[1][0] > choose.LEAST - 2
    assert np.allclose(np.delete(new - act, [5, 6]), 0) and new[5] - act[5] == pytest.approx(new[6] - act[6]) and np.allclose(choose.gentle(z, new, p), new)


def test_f15_11_only_new_depth():
    act = np.array([20., 40., 140., 40., 0., 25., 25., 0.])
    before = np.full(sim.SHAPE, 23.)                       # 날끝 아래로 이미 2 mm 비었다
    assert choose.cut_depth(before, before, act) is None
    assert choose.cut_depth(before, before + 1, act) is None
    assert choose.cut_depth(before, before + np.random.default_rng(1).normal(0, .4, before.shape), act) is None
    after = before.copy()
    after[25:31, 8:32] -= 3                               # 144칸으로는 부족하다
    after[31:41, 8:32] = np.nan
    assert choose.cut_depth(before, after, act) is None
    after[31:51, 8:32] = 22.25
    assert choose.cut_depth(before, after, act) == pytest.approx(.75)
    before[25:51, 8:32] = 28.
    after[25:51, 8:32] = 24.5                             # 3.5 mm 내려가도 날끝 아래는 0.5 mm
    assert choose.cut_depth(before, after, act) == pytest.approx(.5)
    after[25:51, 8:32] = 26.
    assert choose.cut_depth(before, after, act) == 0.


def test_f15_11_tilted_blade_and_background_noise():
    act = np.array([20., 40., 140., 40., 30., 25., 25., 4.])
    before = np.full(sim.SHAPE, 29.)
    after = before + np.random.default_rng(7).normal(0, .4, before.shape)
    # 날의 +v 쪽만 깎였을 때 중심 높이를 쓰면 파임을 작게 추정한다.
    offset = ((np.arange(24, 30) + .5) * sim.CELL - 40) / np.cos(np.radians(30))
    after[32:60, 24:30] = 25 + offset * np.tan(np.radians(4)) - .8
    assert choose.cut_depth(before, after, act) == pytest.approx(.8)
    act[4] = 90.                                          # 날과 이동 방향이 나란하다
    assert choose.cut_depth(before, after, act) is None


def test_f15_11_starts_like_training_and_no_lower_bound(monkeypatch):
    cuts = iter([None, .6, None, 1., 12., None])
    monkeypatch.setattr(flatten_node, "cut_depth", lambda *args: next(cuts))
    planned, compared = [], []
    z = planner.rough(Z, 6.)
    node = SimpleNamespace(clear=flatten_node.CLEAR, max_strokes=6, view=None,
                           look=lambda name, *args: (None, z, None, None, name),
                           one=lambda n, z, area, p: planned.append(p.dig) or EDGE[0],
                           compare=lambda *args: compared.append(args[-1].dig),
                           note=lambda fun, *args: fun(*args), log=lambda text: None,
                           spilled=lambda *args: None, go=lambda view: None, reference=None)
    flatten_node.Flatten.loop(node)
    assert planned == pytest.approx([2.9, 2.9, .6, .6, .8, 3.8])      # 재기 전에는 학습과 같은 2.9 mm
    assert compared == planned                             # 예측 검증에는 쓸기 전 값을 쓴다


def test_f15_14_no_motion_when_planning_held(tmp_path, monkeypatch):
    code, w, log = run(tmp_path, monkeypatch, width=18.3, more=dict(go="false", held="true"))
    assert code == 1 and "held" in log and not w.calls, log


def test_f15_6_flipped():
    p = sim.Params(clear=1.0)
    for flip in (1, 2, 3):                                                                       # 뒤집은 지도에서 쓴 결과와, 답을 되돌려 원래 지도에서 쓴 결과가 같다
        act, z, walls = np.array([60.0, 25.0, 200.0, 45.0, -40.0, 23.0, 23.5, 0.8]), Z, WALLS
        turn = lambda m: m[::-1 if flip & 1 else 1, ::-1 if flip & 2 else 1]
        walls = walls[[1, 0, 2, 3]] if flip & 1 else walls
        walls = walls[[0, 1, 3, 2]] if flip & 2 else walls
        assert np.abs(turn(sim.Bed(turn(z).copy(), walls, p).push(act).z) - sim.Bed(z, WALLS, p).push(choose.flipped(act, flip)).z).max() < 1e-6
        assert np.allclose(choose.flipped(choose.flipped(act, flip), flip), act)
