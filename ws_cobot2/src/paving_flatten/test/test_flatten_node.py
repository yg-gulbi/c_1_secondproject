"""F15 쓸기 동작의 안전과 예외: 정해 준 쓸기를 차례로 쓰는 시험용 노드로 본다 (docs/parts/flatten/verification.md)"""
import json
import threading
import time

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("dsr_msgs2.srv")
pytest.importorskip("onrobot_rg_msgs.srv")
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import CameraInfo, Image

import scene
from paving_flatten import blade, choose, flatten_node, gripper, gap_node, planner, sand_sim as sim, stroke_node, walkway
from paving_flatten.height_map import posx_to_matrix
from test_height_map import PKG
from world import AREA, BED, HANDEYE, HIGH, P, VIEW, World, reach

Z = sim.terrain(np.random.default_rng(3), 22.5)
EDGE = sim.limit([[304.0, 40.0, 60.0, 40.0, 3.0, 26.0, 26.0, 0.0], [0.0, 40.0, 240.0, 40.0, 3.0, 26.0, 26.0, 0.0]],           # 양 끝 벽에 계획 규칙이 허락하는 만큼 붙은 쓸기. 둘째는 카메라가 인도 바깥을 본다
                 p=sim.Params(clear=flatten_node.CLEAR))


def flipped(act, flip):
    """길이(1), 폭(2) 방향으로 뒤집은 쓸기."""
    a, size = np.array(act, float), np.array(sim.SHAPE) * sim.CELL
    if flip & 1:
        a[[0, 2]], a[4] = size[0] - a[[0, 2]], -a[4]
    if flip & 2:
        a[[1, 3]], a[4], a[7] = size[1] - a[[1, 3]], -a[4], -a[7]
    return a


class Drive(flatten_node.Flatten):
    """acts 를 차례로 쓰고 한 번마다 찍는다. 할 수 없는 쓸기면 뒤집어 다시 한다."""
    acts, last = (), 2

    def one(self, n, z, area, p):
        for flip in range(4):
            try:
                act = choose.gentle(z, flipped(self.acts[n], flip), p)
                self.note(self.save, f"plan_{n + 1}", {"act": act.tolist(), "gripper_poses": gripper.from_stroke(act, area, side=self.side)}, area, act, before=z, expect=z)
                return self.do(n, act, area, f"{n + 1}번째 쓸기")
            except flatten_node.Refused as e:
                self.log(f"이 쓸기는 하지 않음: {e}")
        raise RuntimeError("고른 쓸기 네 개를 모두 할 수 없음")

    def loop(self):
        area, z, info, got, self.first = self.look("map_0")
        p = sim.Params(clear=self.clear)
        for n in range(self.last):
            act = self.one(n, z, area, p)
            if act is None:                                            # 작업자가 끝냈다
                return
            self.stage, before = "복귀", z
            self.go(self.view)
            area, z, info, got, name = self.look(f"map_{n + 1}", (info, got))
            self.note(self.compare, f"result_{n + 1}", before, z, before, act, area, p)
            self.note(self.spilled, name, area)
        self.log(f"{self.last}번 쓸어도 평평하지 않음")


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
        self.pictures.publish(self.picture)
        self.infos.publish(CameraInfo(k=scene.K.ravel().tolist()))


def run(tmp_path, monkeypatch, acts=EDGE, last=2, each=False, view=None, kind=Robot, more={}, fixed={}, **world):
    """노드를 처음부터 끝까지 실행한다. acts: n 번째 쓸기, more: 더 줄 파라미터. 반환 (종료 코드, 시험용 세계, 기록)."""
    np.save(tmp_path / "he.npy", HANDEYE)
    (tmp_path / "bed.json").write_text(json.dumps(BED))
    args = dict(robot=World.robot, gripper=World.hand, topic=World.points, color_frame="f5_color", extrinsics="/f5/extrinsics", handeye=tmp_path / "he.npy", area="lower",
                site=PKG / "config/site.json", out=tmp_path / "out", bed=tmp_path / "bed.json", image=Robot.image, info=Robot.info, frames=2, go="true", each=str(each).lower())
    args |= ({"view": str([float(v) for v in view])} if view else {}) | more
    rclpy.init(args=["--ros-args", *(x for k, v in args.items() for x in ("-p", f"{k}:={v}"))])
    monkeypatch.setattr(stroke_node.rclpy, "init", lambda **_: None)
    monkeypatch.setattr(stroke_node.rclpy, "try_shutdown", lambda: None)
    monkeypatch.setattr(Drive, "acts", acts)
    monkeypatch.setattr(Drive, "last", last)
    monkeypatch.setattr(flatten_node, "FIXED", fixed)                   # 실제 로봇의 보정값은 가상 로봇에 맞지 않는다
    w, ex = kind(Z, **world), SingleThreadedExecutor()
    ex.add_node(w)
    spin = threading.Thread(target=ex.spin)
    spin.start()
    try:
        code = stroke_node.main(Drive)
    finally:
        ex.shutdown()
        spin.join()
        w.destroy_node()
        monkeypatch.undo()
        rclpy.shutdown()
    return code, w, next((tmp_path / "out").glob("*/robot.csv")).with_name("run.log").read_text()


grips = lambda w: [c[1] for c in w.calls if c[0] == "grip"]
low = lambda w: min(c[1][2] for c in w.calls if c[0] == "line" and c[1][1] > -190)              # 인도 위에서 가장 낮게 간 높이 (받침은 Y -223)


def test_f15_1_holds_until_the_end(tmp_path, monkeypatch):
    """스크래퍼를 한 번 집어 두 번 쓸고 한 번 놓는다. 끝 벽에 붙은 쓸기는 거부하지 않고 안쪽으로 옮겨 쓴다."""
    code, w, log = run(tmp_path, monkeypatch)
    assert code == 0, log
    assert grips(w) == ["450", "c", "450"] and log.count("번째 쓸기") == 2 and "이 쓸기는" not in log and "2번 쓸어도" in log
    assert low(w) < 70 and np.allclose(w.pose, VIEW, atol=0.01)
    assert max(reach(c[1]) for c in w.calls if c[0] == "line") < stroke_node.REACH + 0.1            # 먼 쪽 끝에서도 팔을 더 펴지 않는다
    assert 6.5 <= w.act[0] <= 8.5 and abs(w.act[2] - 240) < 0.6                                  # 실제로 지나간 둘째 쓸기. 시작만 벽에서 떨어졌다


def test_f15_2_takes_another_stroke(tmp_path, monkeypatch):
    """간격을 재지 못하면 날을 내리지 않고 다른 쓸기로 이어서 한다."""
    real, seen = flatten_node.Flatten.measure, []

    def measure(self):
        seen.append(1)
        if len(seen) == 1:
            raise flatten_node.Refused("시험")
        return real(self)
    monkeypatch.setattr(flatten_node.Flatten, "measure", measure)
    code, w, log = run(tmp_path, monkeypatch, last=1)
    assert code == 0 and "이 쓸기는 하지 않음: 시험" in log and grips(w) == ["450", "c", "450"] and abs(w.act[2] - 244) < 1.0      # 길이 방향으로 뒤집은 쓸기


def test_f15_3_gives_up_safely(tmp_path, monkeypatch):
    """네 쓸기를 모두 할 수 없으면 한 번도 내리지 않고 스크래퍼를 반납하고 끝낸다."""
    def measure(self):
        raise flatten_node.Refused("시험")
    monkeypatch.setattr(flatten_node.Flatten, "measure", measure)
    code, w, log = run(tmp_path, monkeypatch)
    assert code == 1 and log.count("이 쓸기는 하지 않음") == 4 and grips(w) == ["450", "c", "450"] and low(w) > 80 and np.allclose(w.pose, VIEW, atol=0.01)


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
    assert code == 0 and "이 쓸기는 하지 않음: 간격 재기: 목표까지" in log and grips(w) == ["450", "c", "450"] and w.act[0] < 20, log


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


def test_f15_11_gentle():
    """많이 미는 쓸기는 날끝을 올린다."""
    z = planner.rough(Z, 6.0)
    p, act = sim.Params(dig=3.2), np.array([20.0, 40.0, 276.0, 40.0, 0.0, 24.0, 24.4, 0.5])
    new = choose.gentle(z, act, p)
    assert sim.sweep(z, act, p)[1][0] > choose.GENTLE >= sim.sweep(z, new, p)[1][0] > choose.LEAST - 2
    high = planner.rough(Z, 10.0) + 2.0                                                             # 자갈이 벽보다 높이 솟아도 헛쓸기를 하지 않는다
    assert sim.sweep(high, choose.gentle(high, act, p), p)[1][0] > choose.LEAST - 2
    assert np.allclose(np.delete(new - act, [5, 6]), 0) and new[5] - act[5] == pytest.approx(new[6] - act[6]) and np.allclose(choose.gentle(z, new, p), new)


def test_f15_13_no_regrip_when_not_measured(tmp_path, monkeypatch):
    """쓴 뒤 간격을 재지 못하면 다시 쥐지 않고 날도 내리지 않은 채 다른 쓸기를 고른다."""
    real, seen = flatten_node.Flatten.measure, []

    def measure(self):
        seen.append(self.stage)
        if len(seen) == 2:                                               # 둘째 쓸기의 첫 측정
            raise flatten_node.Refused("간격을 재지 못함: 벽 돌기를 5개만 찾음 (7개 필요)")
        return real(self)
    monkeypatch.setattr(flatten_node.Flatten, "measure", measure)
    code, w, log = run(tmp_path, monkeypatch)
    assert len(seen) > 2 and code == 0 and "이 쓸기는 하지 않음: 간격을 재지 못함" in log and grips(w) == ["450", "c", "450"], log


def test_f15_14_studs_run_out_after_the_first_look(tmp_path, monkeypatch):
    """첫 사진에서 벽을 잰 뒤 돌기가 모자라면 그 자리로 이어서 쓴다."""
    real, seen = walkway.find, []

    def find(*a, **k):
        seen.append(1)
        if len(seen) in (3, 4):                                          # frames 2 장. 두 번 재는 첫 쓸기의 둘째 측정
            raise walkway.Few("벽 돌기를 5개만 찾음 (7개 필요)")
        return real(*a, **k)
    monkeypatch.setattr(walkway, "find", find)
    monkeypatch.setattr(flatten_node, "SAME", 0.5)                       # 첫 쓸기에서 두 번 재게 한다
    monkeypatch.setattr(gap_node, "sides", lambda *a: np.array([np.nan, -0.2]))      # 가상 사진의 이 자리에서는 옆벽 경계선이 보이지 않는다. 경계선은 test_gap_node 에서 본다
    code, w, log = run(tmp_path, monkeypatch)
    assert code == 0 and "먼저 잰 벽의 자리를 씀" in log and "이 쓸기는" not in log and grips(w) == ["450", "c", "450"], log


def test_f15_15_blade_not_read_after_the_first_look(tmp_path, monkeypatch):
    """같은 쓸기에서 날끝을 한 번 쟀으면, 다음 사진에서 날 윤곽을 재지 못해도 그 날끝으로 이어서 쓴다."""
    real, seen = blade.find, []

    def find(*a, **k):
        seen.append(1)
        if len(seen) in (3, 4):
            raise ValueError("날의 윤곽이 도면과 0.63 화소 어긋남")
        return real(*a, **k)
    monkeypatch.setattr(blade, "find", find)
    monkeypatch.setattr(flatten_node, "SAME", 0.5)
    code, w, log = run(tmp_path, monkeypatch)
    assert code == 0 and "먼저 잰 날끝을 씀" in log and "이 쓸기는" not in log and grips(w) == ["450", "c", "450"], log


@pytest.mark.parametrize("off, always, says", [(2.0, False, "잘못 읽은 것으로 봄"), (2.0, True, "밀린 것으로 봄"), (5.0, True, "밀린 것으로 봄"), (9.0, True, "너무 많이 밀려")])
def test_f15_19_blade_moved_or_misread(tmp_path, monkeypatch, off, always, says):
    """둘째 쓸기에서 날끝이 다르게 나오면 인도 가운데 위에서 다시 잰다. 잘못 읽었으면 앞의 날끝, 5 mm 밀렸어도 새 날끝으로 쓴다. 날을 찾을 수 없을 만큼 밀렸을 때만 내리지 않는다."""
    real, went, strokes, seen = blade.find, flatten_node.Flatten.sweep, [], []

    def sweep(self, *a):
        strokes.append(1)
        return went(self, *a)

    def find(*a, **k):
        tip, edge = real(*a, **k)
        if len(strokes) >= 2:
            seen.append(1)
            if off > 8 and len(seen) > 2:
                raise ValueError("쥘 수 있는 자리에서 날을 찾지 못함")
            if always or len(seen) <= 2:                               # 사진 두 장이 측정 한 번이다
                tip = tip + [0, off, 0, 0, 0, 0]
        return tip, edge
    monkeypatch.setattr(flatten_node.Flatten, "sweep", sweep)
    monkeypatch.setattr(blade, "find", find)
    code, w, log = run(tmp_path, monkeypatch)
    assert says in log and log.count("다시 잼") >= 1 and grips(w) == ["450", "c", "450"], log
    assert (code == 0 and "이 쓸기는" not in log and log.count("인도 가운데 위에서") == 1) if off < 8 else "이 쓸기는 하지 않음" in log, log


@pytest.mark.parametrize("first", [True, False])
def test_f15_21_recheck_never_drops_the_stroke(tmp_path, monkeypatch, first):
    """가운데에서 벽이 어긋나 보이거나 날을 읽지 못해도 쓸기를 버리지 않는다 (2026-12-29 21:37 실기). first: 쥐고 처음 잰 값부터 의심스러울 때."""
    real, went, strokes, seen = blade.find, flatten_node.Flatten.sweep, [], []

    def sweep(self, *a):
        strokes.append(1)
        return went(self, *a)

    def find(*a, **k):
        tip, edge = real(*a, **k)
        if len(strokes) == (1 if first else 2):
            seen.append(1)
            if len(seen) <= 2:
                return tip + [0, 2.3, 0, 0, 0, 0], edge
            if len(seen) <= 6:                                         # 가운데에서 두 번 다 (사진 두 장씩) 읽지 못한다
                raise ValueError("날의 윤곽이 도면과 1.08 화소 어긋남")
        return tip, edge
    monkeypatch.setattr(flatten_node.Flatten, "sweep", sweep)
    monkeypatch.setattr(blade, "find", find)
    monkeypatch.setattr(gap_node, "again", lambda *a, **k: (_ for _ in ()).throw(ValueError("옆벽 경계선이 앞에서 쟀을 때와 0.62 mm 다름")))
    code, w, log = run(tmp_path, monkeypatch)
    assert "쓸기는 그대로 하고" in log and "다시 확인하지 못함" not in log and grips(w) == ["450", "c", "450"], log
    assert first or (code == 0 and "이 쓸기는" not in log), log


def test_f15_22_recheck_goes_over_blocks(monkeypatch):
    """인도에 블록이 있으면 가운데로 다시 재러 갈 때 똑바로 들고, 든 채로 오가 블록에 닿지 않는다. 없으면 높이를 바꾸지 않는다."""
    from types import SimpleNamespace
    monkeypatch.setattr(flatten_node, "GapNode", lambda: SimpleNamespace(blade_only=lambda: np.array([-0.8, -1.9, 40.0, 0, 0, 0]), destroy_node=lambda: None))
    monkeypatch.setattr(flatten_node.time, "sleep", lambda s: None)
    for blocks in ([1], []):
        went = []
        me = SimpleNamespace(blocks=blocks, seen=[], side=[-0.3, -2.5], known={}, width=stroke_node.HELD, fault=False, log=lambda t: None, odd=lambda t: False, move=lambda q, v: went.append(q[:3]))
        flatten_node.Flatten.recheck(me, np.array([0.0, 3.0, 40.0, 0, 0, 0]), AREA, [400.0, -120.0, 85.0, 0, 180, 0])
        if blocks:
            assert went[0] == [400.0, -120.0, 85.0 + flatten_node.LIFT] == went[-1] and len(went) == 3 and all(q[2] == went[0][2] for q in went)
        else:
            assert len(went) == 1 and went[0][2] == 85.0


def test_f15_20_blade_reading_swings(tmp_path, monkeypatch):
    """날끝이 잴 때마다 1 mm 씩 오가도 (2026-12-29 17:24 실기) 다섯 번 다 옮기고 거절하지 않고, 가운데 위에서 잰 날끝 하나로 맞춘다."""
    real, seen = blade.find, []

    def find(*a, **k):
        tip, edge = real(*a, **k)
        seen.append(1)
        return tip + [0, 1.0 * ((len(seen) - 1) // 2 % 2), 0, 0, 0, 0], edge         # 사진 두 장이 측정 한 번이다
    monkeypatch.setattr(blade, "find", find)
    monkeypatch.setattr(flatten_node, "SAME", 0.3)
    code, w, log = run(tmp_path, monkeypatch)
    assert code == 0 and "자리가 잡히지 않아" in log and "이 쓸기는" not in log and grips(w) == ["450", "c", "450"], log


@pytest.mark.parametrize("same, ok", [(True, True), (False, False)])
def test_f15_16_studs_not_found_in_the_next_stroke(tmp_path, monkeypatch, same, ok):
    """다음 쓸기의 첫 사진부터 벽을 찾지 못해도, 옆벽 경계선이 그대로면 앞 쓸기에서 잰 벽으로 이어서 쓴다. 다르면 앞에서 잰 보정으로 절대좌표로 내린다. 어느 쪽도 취소하지 않는다."""
    real, went, strokes = walkway.find, flatten_node.Flatten.sweep, []

    def sweep(self, *a):
        strokes.append(1)
        return went(self, *a)

    def find(*a, **k):
        if len(strokes) == 2:
            raise ValueError("벽마다 보여야 할 돌기 [5, 4, 5, 0]개 중 [5, 1, 4, 0]개만 맞음")
        return real(*a, **k)
    monkeypatch.setattr(flatten_node.Flatten, "sweep", sweep)
    monkeypatch.setattr(walkway, "find", find)
    monkeypatch.setattr(gap_node, "sides", lambda *a: np.array([np.nan, -0.2 if same or len(strokes) < 2 else 0.6]))
    code, w, log = run(tmp_path, monkeypatch, acts=[EDGE[0], EDGE[0]])
    assert code == 0 and ("먼저 잰 벽의 자리를 씀" in log) is ok and ("절대좌표로 내림" in log) is not ok and "이 쓸기는" not in log, log


def test_f15_17_never_sees_the_walls(tmp_path, monkeypatch):
    """벽을 한 번도 찾지 못해도 취소하지 않고 절대좌표로 쓴다. 미는 방향의 끝은 벽에서 EDGE 만큼 띄운다."""
    def find(*a, **k):
        raise ValueError("벽마다 보여야 할 돌기 [11, 11, 5, 0]개 중 [9, 10, 0, 0]개만 맞음")
    monkeypatch.setattr(walkway, "find", find)
    code, w, log = run(tmp_path, monkeypatch, fixed={k: (0.0, 0.0) for k in range(4)})
    assert code == 0 and log.count("취소하지 않고 절대좌표로 내림") == 2 and "이 쓸기는" not in log and grips(w) == ["450", "c", "450"], log
    assert 7.0 <= w.act[0] <= 11.0 and abs(w.act[2] - 240) < 3 and abs(w.act[1] - 40) < 1.5, w.act     # 둘째 쓸기는 로봇 쪽 끝 벽에서 시작한다


def test_f15_18_far_from_the_walls(tmp_path, monkeypatch):
    """어느 벽에서도 먼 쓸기는 사진을 찍지 않고 절대좌표로 내린다."""
    act = np.array([150.0, 30.0, 150.0, 55.0, 90.0, 26.0, 26.0, 0.0])
    code, w, log = run(tmp_path, monkeypatch, acts=[act, act], last=1, fixed={k: (0.0, 0.0) for k in range(4)})
    assert code == 0 and "재지 않고 절대좌표로 내림" in log and "벽 간격" not in log and "이 쓸기는" not in log, log
    assert np.abs(np.array(w.act[:4]) - act[:4]).max() < 2.5, w.act


def test_f15_6_inward_and_flipped():
    assert np.allclose(flatten_node.inward([1.0, 292.0, 2.4, 2.6]), [1.0, 0.0])                   # 로봇 쪽 벽에서 2 mm 로
    assert np.allclose(flatten_node.inward([290.0, 0.5, 1.0, 1.6]), [-1.5, 0.3])                  # 폭은 양쪽이 다 좁아 가운데로
