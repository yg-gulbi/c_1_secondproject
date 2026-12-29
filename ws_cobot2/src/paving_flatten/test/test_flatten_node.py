"""F15-1 ~ F15-14: docs/branches/flatten.md 의 flatten_node.py 줄. 정책 대신 정해 둔 쓸기를 준다."""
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
            tip = np.array([0, 0, 49.6, blade.TILT, 0, 0]) if self.width < 25 else None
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
        if len(seen) <= 1:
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


def mock_overview(monkeypatch):
    see = flatten_node.Flatten.see

    def photo(self, name):
        area, z, info, got = see(self, name)
        # 가상 카메라의 깊이-색 변환은 항등. 실제 벽 위치는 AREA로 고정이다.
        info.update(T_color_cloud_from="카메라 공장 보정값", bed_faces=[[.5, .5]] * 3, bed_shift=[0.] * 3)
        return area, z, info, got

    monkeypatch.setattr(flatten_node.Flatten, "see", photo)


@pytest.mark.parametrize("visible", [True, False])
def test_f17_2_measures_without_studs_or_turning(tmp_path, monkeypatch, visible):
    """한쪽 벽을 못 찾으면 같은 지도로 다시 돌리지 않는다. 모든 원본은 남긴다."""
    from paving_flatten import walkway
    mock_overview(monkeypatch)
    monkeypatch.setattr(walkway, "find", lambda *a, **kw: pytest.fail("돌기 검출 호출"))
    if not visible:
        def missing(*a, **kw):
            raise ValueError("한쪽 경계가 보이지 않음")
        monkeypatch.setattr(rim, "find", missing)
    code, w, log = run(tmp_path, monkeypatch, last=1, more=dict(wall_edges="true", frames=5))
    shots = list((tmp_path / "out").glob("*/capture.json"))
    assert shots and grips(w) == ["450", "c", "450"] and np.allclose(w.pose, VIEW, atol=.01), log
    for record in shots:
        capture = json.loads(record.read_text())
        assert capture["wall_edges"] and len(capture["stamp_ns"]) == 5
        assert len(list(record.parent.glob("color_*.png"))) == 5
    if visible:
        assert code == 0 and low(w) < 70 and "이 쓸기는" not in log, log
        for record in shots:
            result = json.loads(record.with_name("gap.json").read_text())
            assert len(result["measurements"]) == 5 and "studs" not in result
    else:
        assert code == 1 and low(w) > 80 and len(shots) == 1
        assert "하강과 방향 재시도 중단" in log and log.count("번째 쓸기") == 1, log


def test_f17_2_images_must_follow_depth(monkeypatch):
    camera = SimpleNamespace(frames=5, run=lambda **kw: {}, destroy_node=lambda: None,
                             K=scene.K.copy(), images=[np.empty((4, 5, 3))] * 5,
                             tips=np.zeros((5, 6)), areas=[AREA] * 5, stamps=list(range(10**9, 10**9 + 5)))
    monkeypatch.setattr(flatten_node, "GapNode", lambda: camera)
    node = SimpleNamespace(last_stamp=0, wall_edges=True, reference=AREA, camera=(scene.K, (4, 5)),
                           observation=(1, Z, None, dict(stamp=[.9, 1.])))
    with pytest.raises(ValueError, match="시각"):
        flatten_node.Flatten.measure(node)
    assert node.last_stamp == 0
    camera.stamps = [t + 1 for t in camera.stamps]
    flatten_node.Flatten.measure(node)
    assert node.last_stamp == camera.stamps[-1]
    camera.K[0, 0] += 1
    with pytest.raises(ValueError, match="카메라 보정"):
        flatten_node.Flatten.measure(node)


def test_f17_2_view_only_does_not_pick(tmp_path, monkeypatch):
    mock_overview(monkeypatch)
    code, w, log = run(tmp_path, monkeypatch, more=dict(wall_edges="true", frames=5, go="false"))
    assert code == 0 and not w.calls and "정지 지도 양옆 경계" in log, log
    folder = next((tmp_path / "out").glob("*/map_0"))
    assert (folder / "walls.json").is_file() and (folder / "wall_view.npz").is_file()


STRAIGHT = np.array([35., 40., 263., 40., 7., 26., 26., 0.])


def test_f19_1_section_is_used_before_prediction():
    p = sim.Params(clear=flatten_node.CLEAR)
    action = sim.limit([0., 40., 276., 40., 4., 26., 26., 0.], p=p)[0]
    node = SimpleNamespace(absolute=True, options={}, side=[0., 0.], choose=lambda *args: action)
    node.allow = lambda *args: stroke_node.OneStroke.allow(node, *args)
    node.examine = lambda *args: flatten_node.Flatten.examine(node, *args)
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
    stub = SimpleNamespace(absolute=True, out=str(tmp_path), reference=reference, set_reference=lambda *_: None)
    area, z = flatten_node.Flatten.follow(stub, ".", AREA, None, dict(T_base_cloud=np.eye(4), z_max=45.))
    assert area == grid and stub.reference == reference
    inner = heights.reshape(sim.SHAPE)[2:-2, 2:-2]
    np.testing.assert_array_equal(z, np.pad(inner, 2, mode="edge"))


def test_f19_1_does_not_retry_a_bad_centerline(monkeypatch):
    calls = []
    def follow(*args):
        calls.append(args)
        raise ValueError("중심선")
    monkeypatch.setattr(flatten_node.time, "sleep", lambda _: None)
    stub = SimpleNamespace(absolute=True, see=lambda _: (AREA, Z, {}, 0.), follow=follow)
    with pytest.raises(ValueError, match="중심선"):
        flatten_node.Flatten.shoot(stub, "first", None)
    assert len(calls) == 1


def test_f19_1_base_views():
    side = (-.3, -2.5)
    plan = gripper.from_stroke(STRAIGHT, AREA, side=side)
    camera = scene.K, (720, 1280)
    def views(reference=AREA):
        return flatten_node.base_views(STRAIGHT, AREA, plan, side, reference, camera, HANDEYE)
    poses, gaps = views()
    assert np.min(gaps) > 1
    assert len(poses) == 1 and np.allclose(poses[0][3:], plan[0][3:])
    assert np.isclose(np.linalg.norm(np.subtract(poses[0][:2], plan[0][:2])), 15.)
    assert np.allclose(np.array(poses)[:, 2], stroke_node.UP + gripper.BLADE - gripper.CAMERA_HIGH)
    with pytest.raises(flatten_node.Refused, match="예상 간격"):
        views(replace(AREA, center=np.add(AREA.center, [0., 3.])))
    plan[1][0] = np.nan
    with pytest.raises(RuntimeError, match="자세"):
        views()


@pytest.mark.parametrize("bad", [None, "끝", "시작", "누락", "오류", "전체 폭", "먼 끝"])
def test_f19_1_local_clearance_only(monkeypatch, bad):
    """사진에서 날끝이 움직여 보이더라도 재정렬하지 않는다. 한 장의 간격 미달도 거절한다."""
    plan = gripper.from_stroke(STRAIGHT, AREA)
    views, _ = flatten_node.base_views(STRAIGHT, AREA, plan, (0., 0.), AREA, (scene.K, (720, 1280)), HANDEYE)
    poses, moves = [], []
    node = SimpleNamespace(go=poses.append, move=lambda q, *a: moves.append(q), log=lambda _: None, side_inset=0., reference=AREA,
                           execute_stroke=lambda *args: args)
    def grasp():
        wall = rim.Boundary(**vars(AREA), inset=(0.,) * 4, anchors=(0., 0.))
        tip = np.array([.2, -1., gripper.BLADE, -3., 0., 0.])
        node.samples = [(tip, wall)] * 5
        if bad == "먼 끝":
            # 전체 사진의 방향이 어긋나면 시작 쪽에서 확인한 폭만으로 먼 끝을 허용하지 않는다.
            node.reference = replace(AREA, yaw=AREA.yaw + .5)
        if bad in ("끝", "시작"):
            index = int(bad == "끝")
            margins = flatten_node.minimum_gaps(plan[index], node.samples, guard=False)
            inset = np.zeros(4)
            inset[index] = margins[index] - .99
            node.samples[-1] = (tip, replace(wall, inset=tuple(inset)))
        if bad == "누락":
            node.samples.pop()
        if bad == "오류":
            node.samples[-1] = (tip, replace(wall, yaw=np.nan))
        if bad in (None, "전체 폭"):
            # 1.076 mm는 그대로 허용하되, 전체 사진에서 통로가 더 좁게 보이면 그 폭도 반영한다.
            measured = flatten_node.minimum_gaps(plan[1], node.samples, guard=False)
            inset = measured.min() - 1.076
            node.samples[-1] = (tip, replace(wall, inset=(0., 0., inset, inset)))
            if bad:
                node.side_inset = inset + .2
        return tip, wall.center, wall.yaw
    node.grasp = grasp
    monkeypatch.setattr(flatten_node.time, "sleep", lambda _: None)
    def sweep():
        return flatten_node.Flatten.sweep_base(node, STRAIGHT, AREA, plan, views)
    if bad:
        with pytest.raises(RuntimeError, match=f"BASE {bad} 최소 간격" if bad in ("끝", "시작") else "간격|측정 부족"):
            sweep()
        assert not moves and poses == [views[0]]
    else:
        ends, area, act = sweep()
        assert ends is plan and area is AREA and act is STRAIGHT
        assert poses == [views[0]] and len(moves) == 1
        assert moves[0][:2] == plan[0][:2] and moves[0][3:] == plan[0][3:]


@pytest.mark.parametrize("mode", ["plan", "clear", "narrow", "force"])
def test_f19_4_absolute_robot(tmp_path, monkeypatch, mode):
    class AbsoluteRobot(Robot):
        def on_line(self, q, r):
            self.calls.append(("frame", q.ref, q.mode))
            super().on_line(q, r)
    mock_overview(monkeypatch)
    monkeypatch.setattr(flatten_node, "inward", lambda *_: pytest.fail("확정 뒤 재정렬"))
    if mode == "narrow":
        measure = flatten_node.Flatten.measure
        def narrow(self):
            got = measure(self)
            got["areas"][-1] = replace(got["areas"][-1], inset=(0., 40., 0., 0.))
            return got
        monkeypatch.setattr(flatten_node.Flatten, "measure", narrow)
    more = dict(absolute="true", frames=5, go="false" if mode == "plan" else "true")
    code, w, log = run(tmp_path, monkeypatch, acts=[STRAIGHT], last=1, kind=AbsoluteRobot, more=more,
                       hit=21. if mode == "force" else 0.)
    assert log.count("BASE 절대좌표 확정") == 1, log
    folder = next((tmp_path / "out").glob("*/robot.csv")).parent
    plan = json.loads((folder / "plan_1.json").read_text())
    assert plan["absolute"] and np.min(plan["view_gaps_mm"]) >= 1.
    assert len(plan["check_poses"]) == 1
    walls = json.loads((folder / "map_0/walls.json").read_text())
    assert "center_offset_mm" in walls and "side_inset_mm" in walls
    area = replace(AREA, **plan["plan_area"])
    assert (area.length, area.width) == (304., 80.)
    assert area.center == walls["area"]["center"] and area.yaw == walls["area"]["yaw"]
    assert plan["gripper_poses"] == gripper.from_stroke(plan["act"], area, side=plan["blade_side"])
    shots = list((tmp_path / "out").glob("*/capture.json"))
    if mode == "plan":
        assert code == 0 and not w.calls and not shots, log
        return
    assert all(c == ("frame", 0, 0) for c in w.calls if c[0] == "frame")
    assert len(shots) == 1 and len(json.loads(shots[0].read_text())["stamp_ns"]) == 5, log
    moves = [c[1] for c in w.calls if c[0] == "line"]
    check = moves.index(plan["check_poses"][0])
    assert not any(np.allclose(q[:2], plan["gripper_poses"][1][:2]) for q in moves[:check])
    if mode == "force":
        assert code == 1 and w.calls[-1] == ("stop", 1) and grips(w) == ["450", "c"], log
        assert "힘이 21.0 N" in log
        return
    assert grips(w) == ["450", "c", "450"] and np.allclose(w.pose, VIEW, atol=.01), log
    if mode == "narrow":
        assert code == 1 and low(w) > 80 and len(shots) == 1 and "BASE 끝 최소 간격" in log, log
        return
    assert code == 0, log
    sent = [c[1] for c in w.calls if c[0] == "line" and c[1][1] > -190 and c[1][2] < 80]
    assert sent == plan["gripper_poses"]
    assert json.loads((folder / "result_1.json").read_text())["act"] == plan["act"]


def test_f20_1_three_strokes_on_one_photo(tmp_path, monkeypatch):
    """F20-1: batch 3, 쓸기 5번. 처음, 3번, 5번 뒤에만 찍고, 스크래퍼는 한 번만 집는다. 둘째부터는 예상 지형에서 고른다."""
    looks, asked, real = [], [], flatten_node.Flatten.shoot
    monkeypatch.setattr(flatten_node.Flatten, "shoot", lambda self, name, *a, **k: (looks.append(name), real(self, name, *a, **k))[1])
    acts = [EDGE[k % 2] for k in range(5)]

    def pick(self, z, n, p, flip=0):
        asked.append((n, np.array(z)))
        return choose.flipped(acts[n], flip)
    monkeypatch.setattr(flatten_node.Flatten, "choose", pick)
    code, w, log = run(tmp_path, monkeypatch, acts=None, last=5, more={"batch": 3})
    assert code == 0 and looks == ["map_0", "map_3", "map_5"] and grips(w) == ["450", "c", "450"], log
    assert [n for n, _ in asked] == [0, 1, 2, 3, 4] and "5번 쓸어도" in log and "이 쓸기는" not in log
    assert np.abs(asked[1][1] - asked[0][1]).max() > 1 and low(w) < 70 and np.allclose(w.pose, VIEW, atol=0.01)


def test_f20_2_refused_stroke_is_replanned(tmp_path, monkeypatch):
    """F20-2: 이어 쓰다 하나를 할 수 없으면 뒤의 계획을 버리고, 다시 찍지 않고 다른 쓸기를 고른다."""
    real, seen = flatten_node.Flatten.measure, []

    def measure(self):
        seen.append(len(self.known))
        if len(seen) == 3:
            raise ValueError("시험")
        return real(self)
    monkeypatch.setattr(flatten_node.Flatten, "measure", measure)
    acts = [EDGE[k % 2] for k in range(3)]
    monkeypatch.setattr(flatten_node.Flatten, "choose", lambda self, z, n, p, flip=0: choose.flipped(acts[n], flip))
    code, w, log = run(tmp_path, monkeypatch, acts=None, last=3, more={"batch": 3})
    assert code == 0 and log.count("이 쓸기는 하지 않음: 간격을 재지 못함: 시험") == 1 and "3번 쓸어도" in log and grips(w) == ["450", "c", "450"], log


def test_f20_3_blade_or_wall_not_read_again(tmp_path, monkeypatch):
    """F20-3: 같은 쓸기에서 한 번 쟀으면, 다음 사진에서 벽 돌기나 날을 못 재도 먼저 잰 자리로 이어서 쓴다."""
    from paving_flatten import gap_node, walkway
    for module, bad in ((walkway, walkway.Few("벽 돌기를 5개만 찾음 (7개 필요)")), (blade, ValueError("날의 윤곽이 도면과 1.20 화소 어긋남"))):
        real, seen = module.find, []

        def find(*a, real=real, seen=seen, bad=bad, **k):
            seen.append(1)
            if 5 < len(seen) <= 10:                                      # 사진 5장. 두 번 재는 첫 쓸기의 둘째 측정
                raise bad
            return real(*a, **k)
        with monkeypatch.context() as m:
            m.setattr(module, "find", find)
            m.setattr(flatten_node, "SAME", 0.01)
            m.setattr(flatten_node, "LOOSE", 2.0)
            m.setattr(gap_node, "sides", lambda *a: np.array([np.nan, -0.2]))
            (tmp_path / module.__name__).mkdir()
            code, w, log = run(tmp_path / module.__name__, m, last=1)
        assert code == 0 and "먼저 잰 자리를 씀" in log and "이 쓸기는" not in log and grips(w) == ["450", "c", "450"], log


@pytest.mark.parametrize("more", [{"batch": 0}, {"batch": 3, "wall_edges": "true"}])
def test_f20_4_bad_batch_never_moves(tmp_path, monkeypatch, more):
    """F20-4: 쓸 수 없는 설정이면 움직이지 않고 끝난다."""
    code, w, log = run(tmp_path, monkeypatch, more=more)
    assert code == 1 and "batch는" in log and not w.calls, log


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


def test_f15_15_measured_depth_does_not_change_the_plan(monkeypatch):
    cuts = iter([None, .6, None, 1., 12., None])
    monkeypatch.setattr(flatten_node, "cut_depth", lambda *args: next(cuts))
    planned, compared, log = [], [], []
    z = planner.rough(Z, 6.)
    node = SimpleNamespace(clear=flatten_node.CLEAR, max_strokes=6, view=None, absolute=False,
                           look=lambda name, *args: (None, z, None, None, name),
                           one=lambda n, z, area, p: planned.append(p.dig) or EDGE[0],
                           compare=lambda *args: compared.append(args[-1].dig),
                           note=lambda fun, *args: fun(*args), log=log.append,
                           spilled=lambda *args: None, go=lambda view: None)
    flatten_node.Flatten.loop(node)
    assert planned == compared == [3.2] * 6
    assert [t.split(' (')[0] for t in log if t.startswith("추가 파임")] == ["추가 파임 근거 부족", "추가 파임 0.60 mm", "추가 파임 근거 부족",
                                                                              "추가 파임 1.00 mm", "추가 파임 12.00 mm", "추가 파임 근거 부족"]


def shot(tilts, x=0.):
    return dict(tip=[0, 0, 40, float(np.median(tilts)), 0, 0], tips=[[0, 0, 40, a, 0, 0] for a in tilts],
                areas=[AREA] * len(tilts), center=[1, 2], yaw=0, tcp=[x, 0, 80, 0, 0, 0], picture="시험")


def trial(got, now=(0, 0, 80, 0, 0, 0), width=18.3):
    states = iter([[0, 0, 80, 0, 0, 0], list(now)])
    def measure():
        if isinstance(got, Exception):
            raise got
        return got
    return SimpleNamespace(fault=False, width=width, samples=[], log=lambda s: None, measure=measure, state=lambda: (next(states), None))


SHAKY = ([8.06, -7.79, 7.71, -8.02, 3.72], [-5.97, -12.56, -15.58, -3.3, -12.3])   # 12월 27일 14시 12분, 14시 41분에 멈춘 촬영


@pytest.mark.parametrize("tilts", [[-1.] * 5, *SHAKY])
def test_f15_12_shaky_tilt_goes_on(tilts):
    """기울기가 사진마다 달라도 멈추지 않고, 모든 사진의 날끝을 간격 검사에 남긴다. 0.46 mm 자리 잡는 것도 움직인 것이 아니다."""
    node = trial(shot(tilts), now=[.46, 0, 80, 0, 0, 0])
    tip, center, yaw = flatten_node.Flatten.grasp(node)
    assert not node.fault and tip[3] == np.median(tilts) and len(node.samples) == 5 and center == (1, 2) and yaw == 0


def test_f15_12_unseen_takes_another_stroke():
    for e in (flatten_node.WallNotFound("벽"), ValueError("날"), flatten_node.ImageUnavailable("카메라")):
        node = trial(e)
        with pytest.raises(flatten_node.Refused, match="간격을 재지 못함"):
            flatten_node.Flatten.grasp(node)
        assert not node.fault


@pytest.mark.parametrize("got,now,width", [
    (shot([-1.] * 5), [0, 0, 80, 0, .8, 0], 18.3), (shot([-1.] * 5, 1.3), [0, 0, 80, 0, 0, 0], 18.3), (ValueError("날"), [1.3, 0, 80, 0, 0, 0], 18.3),
    (shot([-1.] * 5), [0, 0, 80, 0, 0, 0], 5.), (ValueError("날"), [0, 0, 80, 0, 0, 0], 54.6)])
def test_f15_12_moved_or_dropped_stops(got, now, width):
    """팔이 움직였거나 스크래퍼를 놓쳤으면 반납하러 움직이지 않는다."""
    node = trial(got, now, width)
    with pytest.raises(RuntimeError) as e:
        flatten_node.Flatten.grasp(node)
    assert node.fault and not isinstance(e.value, flatten_node.Refused)


def test_f15_12_frames_must_be_new(monkeypatch):
    camera = SimpleNamespace(frames=2, run=lambda last=None: {}, destroy_node=lambda: None, tips=np.zeros((5, 6)), areas=[AREA] * 5, stamps=[1, 2, 3, 4, 5], last=None, reused=set())
    monkeypatch.setattr(flatten_node, "GapNode", lambda: camera)
    node = SimpleNamespace(last_stamp=0)
    flatten_node.Flatten.measure(node)
    assert camera.frames == 5 and node.last_stamp == 5
    for stamps in ([5, 6, 7, 8, 9], [6, 7, 7, 8, 9], [7, 6, 8, 9, 10], [6, 7, 8]):
        camera.stamps = stamps
        with pytest.raises(ValueError, match="시각"):
            flatten_node.Flatten.measure(node)


def shaken(monkeypatch, offsets):
    """진짜 측정에 사진마다 앞뒤로 흔들린 날끝을 섞는다."""
    real = flatten_node.Flatten.measure

    def measure(self):
        got = real(self)
        return got | {"tips": np.array([np.add(got["tip"], [0, y, 0, a, 0, 0]) for y, a in offsets])}
    monkeypatch.setattr(flatten_node.Flatten, "measure", measure)


def test_f15_13_shaky_shots_still_finish(tmp_path, monkeypatch):
    """12월 27일 14시 41분처럼 흔들려 읽혀도 끝까지 쓰고 반납한다."""
    shaken(monkeypatch, [(-.5, 0.), (0., -7.), (.3, -10.), (-.7, 2.), (0., -6.)])
    code, w, log = run(tmp_path, monkeypatch)
    assert code == 0 and "이 쓸기는" not in log and grips(w) == ["450", "c", "450"] and low(w) < 70, log


def test_f15_13_narrowest_shot_guards_walls(tmp_path, monkeypatch):
    """한 장이라도 벽에 닿는다고 읽히고 옮겨도 안 되면 날을 내리지 않고, 다른 쓸기도 안 되면 반납한다."""
    shaken(monkeypatch, [(0., 0.), (200., 0.), (-200., 0.), (0., 0.), (0., 0.)])
    code, w, log = run(tmp_path, monkeypatch)
    assert code == 1 and log.count("이 쓸기는 하지 않음") == 4 and grips(w) == ["450", "c", "450"] and low(w) > 80, log


@pytest.mark.parametrize("reason", ["찍는 동안 그리퍼가 0.20 mm 움직임", "로봇 자세를 읽지 못함"])
def test_f15_14_pose_fault_is_not_a_missing_image(reason):
    node = trial(RuntimeError(reason))
    with pytest.raises(RuntimeError, match=reason) as error:
        flatten_node.Flatten.grasp(node)
    assert node.fault and not isinstance(error.value, flatten_node.Refused)


def test_f15_14_no_motion_when_planning_held(tmp_path, monkeypatch):
    code, w, log = run(tmp_path, monkeypatch, width=18.3, more=dict(go="false", held="true"))
    assert code == 1 and "held" in log and not w.calls, log


def test_f15_14_use_wall_from_same_frame():
    """대표 사진은 충분히 넓다. 다른 사진에 날과 벽이 함께 옮겨져 있으면 두 변화를 같이 본다."""
    pose = [*AREA.center, 80., 0., 180., 90.]
    tip = np.array([0., 0., 40., 0., 0., 0.])
    origin = flatten_node.minimum_gaps(pose, [(tip, AREA)])
    assert origin.min() > 2.
    # 두 번째 사진에서 폭 방향으로 벽만 2 mm 옮겨져 있으면 1 mm 미만이다.
    shifted = replace(AREA, center=AREA.to_base([AREA.length / 2, AREA.width / 2 + 2]))
    assert flatten_node.minimum_gaps(pose, [(tip, AREA), (tip, shifted)]).min() < 1.
    with pytest.raises(flatten_node.Refused):
        flatten_node.minimum_gaps(pose, [(tip, AREA), (tip, replace(AREA, yaw=np.nan))])


def test_f15_14_cut_path_uses_commanded_ends(monkeypatch):
    """두 번째 사진에서 1.2 mm 달리 읽혀 추가 이동을 생략했다. 파임 계산에는 실제 보낸 경로를 넘긴다."""
    act = np.array([100., 40., 200., 40., 0., 25., 25., 0.])
    tips = iter([np.array([0., y, 40., 0., 0., 0.]) for y in (1.6, 2.8)])
    commands = []
    def grasp():
        node.tip = next(tips)
        node.samples = [(node.tip, AREA)] * 5
        return node.tip, AREA.center, AREA.yaw
    node = SimpleNamespace(side=[0., 0.], known={}, go=lambda pose: None, grasp=grasp, log=lambda s: None,
                           move=lambda pose, *args: commands.append(pose), state=lambda: (None, np.zeros(3)))
    node.execute_stroke = lambda *args: flatten_node.Flatten.execute_stroke(node, *args)
    monkeypatch.setattr(flatten_node.time, "sleep", lambda _: None)
    got = flatten_node.Flatten.sweep(node, act, AREA)
    assert len(commands) == 5
    path = np.array([(posx_to_matrix(q) @ [*node.tip[:3], 1])[:3] for q in commands[-3:-1]])
    assert np.allclose(got[:4], AREA.to_local(path)[:, :2].ravel())
    assert np.allclose(got[4:], act[4:])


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
