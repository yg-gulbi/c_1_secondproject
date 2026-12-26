"""F15-1 ~ F15-12: docs/branches/flatten.md 의 flatten_node.py 줄. 정책 대신 정해 둔 쓸기를 준다."""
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
from paving_flatten import choose, flatten_node, planner, sand_sim as sim, stroke_node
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
        self.pictures.publish(self.picture)
        self.infos.publish(CameraInfo(k=scene.K.ravel().tolist()))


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
        if len(seen) <= 2:
            raise flatten_node.WallNotFound("시험")
        return real(self)
    monkeypatch.setattr(flatten_node.Flatten, "measure", measure)
    code, w, log = run(tmp_path, monkeypatch, last=1)
    assert code == 0 and "이 쓸기는 하지 않음: 간격을 재지 못함: 시험" in log and grips(w) == ["450", "c", "450"] and abs(w.act[2] - 244) < 1.0      # 길이 방향으로 뒤집은 쓸기


def test_f15_3_gives_up_safely(tmp_path, monkeypatch):
    """네 쓸기를 모두 할 수 없으면 한 번도 내리지 않고 스크래퍼를 반납하고 끝낸다."""
    def measure(self):
        raise flatten_node.WallNotFound("시험")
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


def test_f15_11_no_initial_samples_or_lower_bound(monkeypatch):
    from types import SimpleNamespace

    cuts = iter([None, .6, None, 1., 12., None])
    monkeypatch.setattr(flatten_node, "cut_depth", lambda *args: next(cuts))
    planned, compared = [], []
    z = planner.rough(Z, 6.)
    node = SimpleNamespace(clear=flatten_node.CLEAR, max_strokes=6, view=None,
                           look=lambda name, *args: (None, z, None, None, name),
                           one=lambda n, z, area, p: planned.append(p.dig) or EDGE[0],
                           compare=lambda *args: compared.append(args[-1].dig),
                           note=lambda fun, *args: fun(*args), log=lambda text: None,
                           spilled=lambda *args: None, go=lambda view: None)
    flatten_node.Flatten.loop(node)
    assert planned == pytest.approx([0., 0., .6, .6, .8, 3.8])
    assert compared == planned                             # 예측 검증에는 쓸기 전 값을 쓴다


SPLIT = [11.69, -1.84, 9.04, 13.99, -2.39]   # 12월 26일 16시 02분, 반납 직전 5장


def test_f15_12_tilt_consensus():
    stable = flatten_node.stable_tilt
    assert stable(SPLIT, 13.99, -1.) is None
    assert stable([.73, .27, .39, -.03, 19.73], .39, -1.) == pytest.approx(.33)
    assert stable([.73, .27, .39, -.03, 19.73], 19.73, -1.) is None
    assert stable([4.9, 5., 5.1, 5.2, 5.3], 5., 0.) is None
    assert stable([5.] * 5, 5., 0.) == 5.
    assert stable([0.] * 4, 0., None) is None
    assert stable([0.] * 4 + [np.nan], 0., None) is None
    assert stable([0.] * 5, np.nan, 0.) is None


def tilt_trial(*batches, reference=-1., fresh=False):
    from types import SimpleNamespace

    shots = iter(batches)
    def measure():
        shot = next(shots)
        if isinstance(shot, Exception):
            raise shot
        angles, x = shot
        return dict(tip=[0, 0, 40, angles[3], 0, 0], center=[1, 2], yaw=0,
                    tcp=[x, 0, 80, 0, 0, 0], picture="시험"), angles
    return SimpleNamespace(tilt=reference, fresh=fresh, fault=False, log=lambda s: None, measure=measure,
                           state=lambda: ([0, 0, 80, 0, 0, 0], None))


def test_f15_12_tilt_frames_must_be_new(monkeypatch):
    from types import SimpleNamespace

    camera = SimpleNamespace(frames=2, run=lambda: {}, destroy_node=lambda: None, tilts=np.zeros(5), stamps=[1, 2, 3, 4, 5])
    monkeypatch.setattr(flatten_node, "GapNode", lambda: camera)
    node = SimpleNamespace(last_angle_stamp=0)
    flatten_node.Flatten.measure(node)
    assert camera.frames == 5 and node.last_angle_stamp == 5
    for stamps in ([5, 6, 7, 8, 9], [6, 7, 7, 8, 9], [7, 6, 8, 9, 10], [6, 7, 8]):
        camera.stamps = stamps
        with pytest.raises(ValueError, match="시각"):
            flatten_node.Flatten.measure(node)


def test_f15_12_tilt_moved_after_failed_shot():
    node = tilt_trial(ValueError("날 인식 실패"))
    states = iter([[0, 0, 80, 0, 0, 0], [0, 0, 80, 0, .4, 0]])
    node.state = lambda: (next(states), None)
    with pytest.raises(RuntimeError, match="재촬영 전에 그리퍼 자세"):
        flatten_node.Flatten.grasp(node)
    assert node.fault


def test_f15_12_tilt_retry_recovers():
    node = tilt_trial((SPLIT, 0.), ([-1.]*5, 0.))
    tip, center, yaw = flatten_node.Flatten.grasp(node)
    assert not node.fault and tip[3] == node.tilt == -1. and center == (1, 2) and yaw == 0
    node = tilt_trial((SPLIT, 0.), ([.3, .2, .1, .4, 14.], 0.), reference=None, fresh=True)
    flatten_node.Flatten.grasp(node)
    assert not node.fault and node.tilt == pytest.approx(.25)


@pytest.mark.parametrize("first,second", [
    ((SPLIT, 0.), (SPLIT, 0.)),
    ((SPLIT, 0.), ([-1.]*5, .3)),
    (([8.]*5, 0.), ([-1.]*5, 0.)),
    (([8.]*5, 0.), ([-8.]*5, 0.)),
    (([8.]*5, 0.), ([12.]*5, 0.)),
    (([8.]*5, 0.), ValueError("날 인식 실패")),
    (flatten_node.WallNotFound("벽"), flatten_node.WallNotFound("벽")),
    (RuntimeError("카메라"), ([8.]*5, 0.)),
])
def test_f15_12_tilt_unknown_stops(first, second):
    node = tilt_trial(first, second)
    with pytest.raises(RuntimeError, match="쥔 채 정지"):
        flatten_node.Flatten.grasp(node)
    assert node.fault and node.tilt == -1.


def test_f15_12_tilt_confirm():
    node = tilt_trial(([-9.]*5, 0.), ([-9.4]*5, 0.))
    with pytest.raises(flatten_node.Turned, match="두 번 확인"):
        flatten_node.Flatten.grasp(node)
    assert not node.fault


def test_f15_12_stops_holding_on_split(tmp_path, monkeypatch):
    """첫 쓸기 후 각도가 두 번 갈리면 쥔 채 정지한다. 두 촬영 사이에도 이동하지 않는다."""
    real, poses = flatten_node.Flatten.measure, []

    def measure(self):
        got, angles = real(self)
        if not self.fresh:
            poses.append(got["tcp"])
            got["tip"][3] = SPLIT[3]
            angles = np.array(SPLIT)
        return got, angles
    monkeypatch.setattr(flatten_node.Flatten, "measure", measure)
    code, w, log = run(tmp_path, monkeypatch)
    assert code == 1 and "쥔 채 정지" in log and "받침에 꽂았다가" not in log, log
    assert len(poses) == 2 and np.allclose(poses[0], poses[1]) and np.allclose(w.pose, poses[1], atol=.01)
    assert grips(w) == ["450", "c"] and w.calls[-1] == ("stop", 1)


def test_f15_12_turned_in_the_hand(tmp_path, monkeypatch):
    """쓸다가 스크래퍼가 손 안에서 돌아가면 받침에 꽂았다가 다시 쥐고 같은 쓸기를 이어서 한다. 갓 쥔 것이 기울었으면 그대로 쓴다."""
    real, seen = flatten_node.Flatten.measure, []

    def measure(self):
        got, angles = real(self)
        seen.append(grips(w_calls[0]).count("c"))
        offset = 9.0 if seen[-1] == 1 and not self.fresh else -4.0 if seen[-1] == 2 else 0
        got["tip"][3] += offset
        return got, angles + offset
    w_calls = []
    make = Robot.__init__
    monkeypatch.setattr(Robot, "__init__", lambda self, *a, **k: (w_calls.append(self), make(self, *a, **k))[1])
    monkeypatch.setattr(flatten_node.Flatten, "measure", measure)
    code, w, log = run(tmp_path, monkeypatch)
    assert code == 0 and "손 안에서 +9도 돌아감" in log and grips(w) == ["450", "c", "450", "450", "c", "450"] and "이 쓸기는" not in log, log


def test_f15_6_inward_and_flipped():
    assert np.allclose(flatten_node.inward([1.0, 292.0, 2.4, 2.6]), [1.0, 0.0])                   # 로봇 쪽 벽에서 2 mm 로
    assert np.allclose(flatten_node.inward([290.0, 0.5, 1.0, 1.6]), [-1.5, 0.3])                  # 폭은 양쪽이 다 좁아 가운데로
    p = sim.Params(clear=1.0)
    for flip in (1, 2, 3):                                                                       # 뒤집은 지도에서 쓴 결과와, 답을 되돌려 원래 지도에서 쓴 결과가 같다
        act, z, walls = np.array([60.0, 25.0, 200.0, 45.0, -40.0, 23.0, 23.5, 0.8]), Z, WALLS
        turn = lambda m: m[::-1 if flip & 1 else 1, ::-1 if flip & 2 else 1]
        walls = walls[[1, 0, 2, 3]] if flip & 1 else walls
        walls = walls[[0, 1, 3, 2]] if flip & 2 else walls
        assert np.abs(turn(sim.Bed(turn(z).copy(), walls, p).push(act).z) - sim.Bed(z, WALLS, p).push(choose.flipped(act, flip)).z).max() < 1e-6
        assert np.allclose(choose.flipped(choose.flipped(act, flip), flip), act)
