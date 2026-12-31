"""V2-7 의 요청 읽기와 거절, 시험용 로봇으로 영역 고르기: docs/parts/flatten/design-v2.md"""
import json
import threading

import numpy as np
import pytest
import test_flatten_node
import world

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("dsr_msgs2.srv")
pytest.importorskip("onrobot_rg_msgs.srv")
from rclpy.executors import SingleThreadedExecutor

from paving_flatten import flatten_node, region, region_node, regrasp, repair, route, sand_sim as sim, site, stroke_node
from test_flatten_node import Robot, grips, low
from test_height_map import PKG
from world import AREA, BED, HANDEYE, VIEW, World

U, V = region.grid(sim.SHAPE)
Z = 22.4 + 2.5 * np.sin(U / 25) + 1.0 * np.cos(V / 20)


def at(u, v, long, wide, yaw=0.0):
    x, y = AREA.to_base([u, v])
    return dict(center=[float(x), float(y)], length=long, width=wide, yaw=AREA.yaw + yaw)


def run(tmp_path, monkeypatch, ask, z=Z, last=2, go=True, more=None, **how):
    """요청을 주고 노드를 처음부터 끝까지 실행한다. 반환 (종료 코드, 시험용 세계, 답, 기록)."""
    np.save(tmp_path / "he.npy", HANDEYE)
    (tmp_path / "bed.json").write_text(json.dumps(BED))
    (tmp_path / "ask.json").write_text(json.dumps(ask))
    args = dict(robot=World.robot, gripper=World.hand, topic=World.points, color_frame="f5_color", extrinsics="/f5/extrinsics", handeye=tmp_path / "he.npy", area="lower", site=PKG / "config/site.json", out=tmp_path / "out",
                bed=tmp_path / "bed.json", image=Robot.image, info=Robot.info, frames=2, go=str(go).lower(), each="false", request=tmp_path / "ask.json", machine=PKG / "config/robot.json")
    if more:                                                           # bed 대신 areas.json 을 쓴다
        del args["bed"], args["area"]
        args |= more
    rclpy.init(args=["--ros-args", *(x for k, v in args.items() for x in ("-p", f"{k}:={v}"))])
    monkeypatch.setattr(stroke_node.rclpy, "init", lambda **_: None)
    monkeypatch.setattr(stroke_node.rclpy, "try_shutdown", lambda: None)
    monkeypatch.setattr(repair, "LAST", last)
    monkeypatch.setattr(flatten_node, "FIXED", {})
    monkeypatch.setattr(route, "CASES", route.CASES[::4])              # 시험 시간을 줄인다. 12조건 계산은 test_route 에서 본다
    monkeypatch.setattr(route, "LOOK", 3)
    w, ex = Robot(z, **how), SingleThreadedExecutor()
    ex.add_node(w)
    spin = threading.Thread(target=ex.spin)
    spin.start()
    try:
        code = region_node.main()
    finally:
        ex.shutdown()
        spin.join()
        w.destroy_node()
        monkeypatch.undo()
        rclpy.shutdown()
    folder = next((tmp_path / "out").glob("*/robot.csv")).parent
    return code, w, json.loads((folder / "answer.json").read_text()), (folder / "run.log").read_text()


def plans(tmp_path):
    return [np.array(json.loads(f.read_text())["act"]) for f in sorted((tmp_path / "out").glob("*/plan_*.json"))]


def test_region_with_a_block(tmp_path, monkeypatch):
    """블록 옆 영역만 두 번 쓴다. 스크래퍼는 한 번 집고 한 번 놓고, 블록에는 다가가지 않는다."""
    monkeypatch.setattr(repair, "PASS", 1.5)                           # 두 번으로는 합격하지 않는 기준
    ask = dict(kind="fix", region=at(150, 40, 140, 80), exclude=[at(37, 40, 74, 80)], d=7.5)
    code, w, got, log = run(tmp_path, monkeypatch, ask)
    assert code == 0, log
    assert grips(w) == ["450", "c", "450"] and np.allclose(w.pose, VIEW, atol=0.01) and low(w) < 70
    assert got["state"] == "failed" and got["reason"] == region_node.SAID["limit"] and got["strokes"] == 2 and not got["pass"], log
    assert got["curb_z"] == pytest.approx(30.0, abs=0.1) and got["target_z"] == pytest.approx(22.5, abs=0.1)
    acts = plans(tmp_path)
    assert len(acts) == 2 and all(np.abs(np.subtract(a[:4], b)).max() > 0 for a, b in zip(acts[:1], [acts[1][:4]]))
    for a in (*acts, w.act):                                           # 계획한 쓸기와 로봇이 마지막에 실제로 지나간 쓸기
        half = 2.5 if abs(a[4]) < 45 else 37.5
        assert min(a[0], a[2]) - half > 74 + flatten_node.NEAR - 0.6 and max(a[0], a[2]) < 220 + 80 + 1


@pytest.mark.parametrize("name, close", [("lower", True), ("upper", True), ("upper", False)])
def test_hole_between_blocks(tmp_path, monkeypatch, name, close):
    """부분 보수(paving_inspect repair_flat)의 요청: 양옆이 블록인 73 mm 자리. 길이 방향으로만 쓸고, 날은 블록 사이를 벗어나지 않는다."""
    more, home, (u0, u1) = both(tmp_path, monkeypatch, name), HOME[name][0], (76, 149)

    def box(a, b, wide):
        x, y = home.to_base([(a + b) / 2, home.width / 2])
        return dict(center=[float(x), float(y)], length=b - a, width=wide, yaw=home.yaw)
    ask = dict(kind="fix", area=name, region=box(u0, u1, 79), exclude=[box(-15, u0, 100), box(u1, 320, 100)], last=4, every=1, dig=2.4)
    if close:                                                          # 시험용 로봇의 관절 각도는 자세와 같은 수다
        x, y = ask["region"]["center"]
        ask["view"] = [x + 26.8, y - 78.8, 214.7, *VIEW[3:]]
    code, w, got, log = run(tmp_path, monkeypatch, ask, z=22.4 + 2.5 * np.sin(U / 12) + 1.0 * np.cos(V / 20), more=more, start=HOME["lower"][1])
    assert code == 0 and got["state"] in ("done", "failed") and {"judged_mm2", "worst_mm"} <= set(got) and 1 <= got["strokes"] <= 4, log
    assert got["judged_mm2"] < 80 * 80 and grips(w) == ["450", "c", "450"] and np.allclose(w.pose, ask.get("view", HOME[name][1]), atol=0.05), log
    first = float(log.split("0번 쓴 뒤 목표와의 최대 차이 ")[1].split()[0])
    assert got["worst_mm"] == got["worst_mm"] and abs(got["worst_mm"]) < first, log
    for a in (*plans(tmp_path), w.act):
        assert abs(a[4]) < 45 and min(a[0], a[2]) - 2.5 > u0 + flatten_node.NEAR - 0.6 and max(a[0], a[2]) + 2.5 < u1 - flatten_node.NEAR + 0.6, a


def test_refill_request_from_paving(tmp_path, monkeypatch):
    """포설 중 메꾸기의 요청 그대로 (ok, row, every) 노드를 끝까지 돌린다. 12-30 21:33 실제: 두 번째 사진 뒤 self.first 가 폴더 이름이라 TypeError 로 끝남."""
    ask = dict(kind="fix", region=at(150, 40, 140, 80), exclude=[at(37, 40, 74, 80)], d=7.5, last=4, every=1, dig=2.4, ok=1.0, row=at(98, 40, 36, 80))
    code, w, got, log = run(tmp_path, monkeypatch, ask, last=4)
    assert code == 0 and got["why"] in ("flat", "row", "worse", "limit") and 1 <= got["strokes"] <= 4 and "Error" not in log, log
    assert log.count("(찍은 지도)") >= 2 and grips(w) == ["450", "c", "450"]


def test_region_stroke_limit(tmp_path, monkeypatch):
    """V2-19, V2-22. 지형이 그대로면 5번까지 이어 쓴 뒤에만 찍고, 15번 쓴 뒤 실패를 알리고 반납한다."""
    look = region_node.FlattenRegion.look
    frames = []

    def unchanged(self, name, last=None):
        area, z, info, got, folder = look(self, name, last)
        frames.append(name)
        assert len(frames) <= repair.LAST + 1
        return area, Z.copy(), info, got, folder

    monkeypatch.setattr(region_node.FlattenRegion, "look", unchanged)
    code, w, got, log = run(tmp_path, monkeypatch, dict(kind="fix", region=at(150, 40, 140, 80)), last=repair.LAST)
    assert code == 0 and got["state"] == "failed" and got["reason"] == region_node.SAID["limit"], log
    assert not got["pass"] and got["strokes"] == len(plans(tmp_path)) == repair.LAST == 10
    assert frames[0] == "map_0" and frames[-1] == f"map_{repair.LAST}" and 2 <= len(frames) <= repair.LAST + 1 and grips(w) == ["450", "c", "450"]
    shots = [int(f[4:]) for f in frames]
    assert max(np.diff(shots)) <= repair.EVERY and log.count("보고 맞춤") >= 1
    assert all(json.loads(f.read_text())["dig"] >= repair.DEEP[0] for f in (tmp_path / "out").glob("*/plan_*.json"))
    assert shots == sorted(set(shots)) and log.count("(예상, 찍지 않음)") == repair.LAST - (len(shots) - 1)


def test_region_check_only_looks(tmp_path, monkeypatch):
    code, w, got, log = run(tmp_path, monkeypatch, dict(kind="check", region=at(150, 40, 140, 80)))
    assert code == 0 and got["state"] == "done" and not got["pass"] and got["d"] is None and got["target_from"] == "region_mean" and got["spots"], log
    assert got["target_z"] == pytest.approx(float(Z[(U > 80) & (U < 220)].mean()), abs=0.15)
    assert [c for c in w.calls if c[0] in ("line", "joint", "grip")] == []


def test_region_plans_without_go(tmp_path, monkeypatch):
    code, w, got, log = run(tmp_path, monkeypatch, dict(region=at(150, 40, 140, 80)), go=False)
    assert code == 0 and got["state"] == "running" and got["strokes"] == 0 and len(plans(tmp_path)) == 1 and w.calls == [], log


@pytest.mark.parametrize("ask, why", [
    (dict(region=at(150, 40, 140, 80), d=25), "mm 밖"), (dict(kind="now", region=at(150, 40, 140, 80)), "kind"), (dict(), "영역(region)이 없음"),
    (dict(region=at(150, 400, 140, 80)), "인도 밖"), (dict(region=at(150, 40, 140, 80), exclude=[at(150, 40, 200, 90)]), "모두 덮음")])
def test_region_rejects(tmp_path, monkeypatch, ask, why):
    code, w, got, log = run(tmp_path, monkeypatch, ask)
    assert code == 0 and got["state"] == "rejected" and why in got["reason"], log
    assert [c for c in w.calls if c[0] in ("line", "joint", "grip")] == []


def test_region_tells_how_much_is_missing(tmp_path, monkeypatch):
    code, w, got, log = run(tmp_path, monkeypatch, dict(region=at(152, 40, 304, 80), d=4.0))      # 목표 26 mm, 자갈 평균 22.4 mm
    assert code == 0 and got["state"] == "done" and got["reason"] == region_node.SAID["short"] and not got["pass"], log
    mean = Z.mean()
    assert got["short_mL"] == pytest.approx((25.0 - mean) * 304 * 80 / 1000, rel=0.05) and grips(w) == []


def test_region_takes_another_stroke(tmp_path, monkeypatch):
    """로봇이 할 수 없는 쓸기는 빼고 다시 고른다."""
    real, seen = flatten_node.Flatten.measure, []

    def measure(self):
        seen.append(1)
        if len(seen) == 1:
            raise flatten_node.Refused("시험")
        return real(self)
    monkeypatch.setattr(flatten_node.Flatten, "measure", measure)
    tried, take = [], repair.Job.next
    monkeypatch.setattr(repair.Job, "next", lambda self, z, p, avoid=(): (tried.append(list(avoid)), take(self, z, p, avoid))[1])
    code, w, got, log = run(tmp_path, monkeypatch, dict(region=at(150, 40, 140, 80)), last=1)
    assert code == 0 and "이 쓸기는 하지 않음: 시험" in log and got["strokes"] == 1 and grips(w) == ["450", "c", "450"], log
    assert [len(a) for a in tried] == [0, 1, 0]
    first, second = tried[1][0], plans(tmp_path)[0]
    assert np.abs(first[:5] - second[:5]).max() > repair.SAME - 1


def test_v2_22_route_on_the_robot(tmp_path, monkeypatch):
    """경로 전체를 고르고 이어 쓴 뒤 찍는다. 목표는 처음 지도에서 정한 값 그대로다 (V2-21)."""
    plan, goals, inside = route.plan, [], []

    def count(*a, **k):                                                # 채우기 쓸기 뒤를 이어 고르는 안쪽 호출은 세지 않는다
        if not inside:
            goals.append(a[1].target)
        inside.append(1)
        try:
            return plan(*a, **k)
        finally:
            inside.pop()
    monkeypatch.setattr(route, "plan", count)
    code, w, got, log = run(tmp_path, monkeypatch, dict(kind="fix", region=at(150, 40, 140, 80)), last=3)
    assert code == 0 and got["method"] == "greedy" and grips(w) == ["450", "c", "450"], log
    acts = plans(tmp_path)
    assert len(acts) == got["strokes"] >= 1 and all(a[4] in (region.LENGTH, region.WIDTH) for a in acts)
    assert len(set(goals)) == 1 and got["target_z"] == round(goals[0], 2)
    assert len(list((tmp_path / "out").glob("*/map_*"))) == len(goals) + 1 and " 경로 1/" in log


HOME = {"lower": (AREA, VIEW), "upper": (site.Area(304.79, 80.21, (506.8, 152.3), 0.3), [537.0, 63.7, 274.7, *VIEW[3:]])}


def both(tmp_path, monkeypatch, name, off=(0.0, 0.0)):
    """두 인도의 자리를 적은 areas.json 을 만들고, 시험용 세계를 name 인도로 옮긴다. off: 적은 자리보다 실제가 옮겨진 양."""
    d = {}
    for k, (a, view) in HOME.items():
        (x, y), u, v = a.center, a.length / 2, a.width / 2
        d[k] = dict(measured=k == "lower", bed=dict(x0=x - u, x1=x + u, y0=y - v, y1=y + v, yaw=a.yaw), view=view, fixed={})
    (tmp_path / "areas.json").write_text(json.dumps(d))
    a = HOME[name][0]
    real = site.Area(a.length, a.width, (a.center[0] + off[0], a.center[1] + off[1]), a.yaw)
    for m in (world, test_flatten_node):
        monkeypatch.setattr(m, "AREA", real)
    return dict(areas=tmp_path / "areas.json")


@pytest.mark.parametrize("name, off", [("upper", (0.0, 0.0)), ("upper", (4.0, -3.0)), ("lower", (0.0, 0.0))])
def test_v2_25_either_sidewalk(tmp_path, monkeypatch, name, off):
    """area 만 주면 그 인도의 찍는 자세로 가서 전체를 고른다. 적은 자리가 몇 mm 틀려도 벽에 맞춰 쓴다. 받침은 같은 곳을 쓴다."""
    more = both(tmp_path, monkeypatch, name, off)
    code, w, got, log = run(tmp_path, monkeypatch, dict(kind="fix", area=name), more=more, start=HOME["lower"][1])
    assert code == 0 and f"인도 {name}" in log and got["strokes"] >= 1 and grips(w) == ["450", "c", "450"], log
    assert got["judged_mm2"] == 304 * 80 and np.allclose(w.pose, HOME[name][1], atol=0.05)
    a, b = np.array(w.act[:4]), sim.Params()
    half = np.array([b.half_thick, b.blade / 2] if abs(w.act[4]) < 45 else [b.blade / 2, b.half_thick])
    assert (np.minimum(a[:2], a[2:]) - half > 0.9).all() and (np.maximum(a[:2], a[2:]) + half < np.array([304.79, 80.21]) - 0.9).all(), w.act      # 실제 벽과의 거리
    seen = json.loads(next((tmp_path / "out").glob("*/bed_found.json")).read_text())
    real = np.array(HOME[name][0].center) + off
    assert np.allclose([(seen["x0"] + seen["x1"]) / 2, (seen["y0"] + seen["y1"]) / 2], real, atol=0.7) and abs(seen["yaw"] - HOME[name][0].yaw) < 0.25


def test_v2_25_finds_the_sidewalk_from_the_region(tmp_path, monkeypatch):
    more = both(tmp_path, monkeypatch, "upper")
    a = HOME["upper"][0]
    x, y = a.to_base([150, 40])
    code, w, got, log = run(tmp_path, monkeypatch, dict(kind="check", region=dict(center=[float(x), float(y)], length=140, width=80, yaw=a.yaw)), more=more, start=HOME["lower"][1])
    assert code == 0 and got["state"] == "done" and "인도 upper" in log and got["judged_mm2"] < 304 * 80 and np.allclose(w.pose, HOME["upper"][1], atol=0.05), log


@pytest.mark.parametrize("ask, why", [(dict(area="side"), "area 는"), (dict(region=dict(center=[508, 20], length=100, width=80)), "인도 밖"), (dict(), "region")])
def test_v2_25_rejects_before_moving(tmp_path, monkeypatch, ask, why):
    code, w, got, log = run(tmp_path, monkeypatch, ask, more=both(tmp_path, monkeypatch, "lower"))
    assert code == 0 and got["state"] == "rejected" and why in got["reason"] and w.calls == [], log


def test_v2_25_config_of_both():
    """설치하는 areas.json: 두 인도가 도면 간격 (잰 값이라 2 mm 까지 다름) 만큼 떨어져 있고, 찍는 자세가 그 인도 위다."""
    d = json.loads((PKG / "config/areas.json").read_text())
    a, b = (site.register(site.load(PKG / "config/site.json", k), d[k]["bed"]) for k in ("lower", "upper"))
    assert np.hypot(*np.subtract(b.center, a.center)) == pytest.approx(272.7, abs=2.0) and all(len(d[k]["view"]) == 6 for k in ("lower", "upper"))
    assert region.Robot().reaches(b.to_base(np.array([[37.4 + 2.4, 5], [265, 5], [40, 75], [265, 75]]))).all()


def test_map_and_stroke_for_hmi():
    """12-29 chan: HMI 로 보내는 지도(8 mm 칸, 목표와 차이)·인도 자리·다음 쓸기 BASE 좌표."""
    from types import SimpleNamespace as NS
    me = NS(MAP_STEP=4, job=NS(task=NS(target=22.4)))
    z = Z.copy()
    z[:4, :4] = np.nan
    m = region_node.FlattenRegion.map_msg(me, z, AREA)
    assert m["cell"] == sim.CELL * 4 and len(m["d"]) == sim.SHAPE[0] // 4 and len(m["d"][0]) == sim.SHAPE[1] // 4
    assert m["d"][0][0] is None and abs(m["d"][5][3] - (float(Z[20:24, 12:16].mean()) - 22.4)) < 0.06
    assert m["geom"]["length"] == AREA.length and m["geom"]["yaw"] == pytest.approx(AREA.yaw, abs=1e-3)
    s = region_node.FlattenRegion.stroke_msg(me, np.array([10.0, 40.0, 200.0, 40.0, 0, 0, 0, 0]), AREA)
    assert s[:2] == pytest.approx(list(AREA.to_base([10, 40])), abs=0.1) and s[2:] == pytest.approx(list(AREA.to_base([200, 40])), abs=0.1)


@pytest.mark.parametrize("real", [1.8, 2.4, 3.2])
def test_depth_follows_what_the_camera_saw(real):
    """덜 파인 세계에서는 파임이 작아져 날이 내려가고, 더 파인 세계에서는 올라간다. 한 번에 TURN 까지만 바꾼다 (2026-12-29 사용자)."""
    task = region.task(AREA, AREA, [], 22.5)
    p = task.robot.params(dig=repair.FINE)
    acts = [np.array([60.0, 40.0, 200.0, 40.0, 0.0, 24.0, 24.0, 0.0]), np.array([240.0, 40.0, 100.0, 40.0, 0.0, 23.5, 23.5, 0.0])]
    got = repair.misses(Z, repair._after((Z, acts, task, 30.0, repair.replace(p, dig=real))), acts, task, 30.0, p)
    assert min(got, key=got.get) == real
    one = repair.refit([got], p.dig)
    assert abs(one - p.dig) <= repair.TURN + 1e-9 and np.sign(one - p.dig) == np.sign(real - p.dig)
    assert repair.refit([], p.dig) == p.dig and repair.misses(Z, Z, [], task, 30.0, p) is None



SLIP = "간격을 재지 못함: 날의 한쪽 끝에서 윤곽을 4곳만 찾음 (10곳 필요)"


def once(real, error):
    """처음 한 번만 날을 재지 못한다."""
    left = [1]

    def measure(self, *a):
        if left:
            left.pop()
            raise error(SLIP)
        return real(self, *a)
    return measure


def test_slipped_blade_is_grasped_again(tmp_path, monkeypatch):
    """12-31 사용자: 날이 밀려 잴 수 없으면 포기하지 않고 스크래퍼를 꽂았다가 다시 잡아 이어서 쓴다. 쓴 횟수는 세지 않는다."""
    monkeypatch.setattr(region_node.FlattenRegion, "measure", once(region_node.FlattenRegion.measure, flatten_node.Unseen))
    code, w, answer, log = run(tmp_path, monkeypatch, dict(region=at(150, 40, 140, 80)), last=1)
    assert code == 0 and answer["strokes"] == 1 and log.count("다시 잡음") == 1, log[-1500:]
    assert grips(w) == ["450", "c", "450", "450", "c", "450"]


def test_regrasp_limits():
    """쓸기 하나에 한 번, 실행 하나에 MOST 번까지. 놓쳤거나 움직이다 멈췄으면 반납하러 가지 않는다."""
    class Hand(regrasp.Regrasp):
        holding, fault, width, find, view, did = True, False, 19.6, True, "찍는 자리", ()

        def log(self, text):
            pass

        def go(self, pose):
            self.did += (pose,)

        def put(self):
            self.holding, self.did = False, (*self.did, "반납")

        def pick(self):
            self.holding, self.did = True, (*self.did, "집기")
    h = Hand()
    assert h.regrasp(0, "") and h.did == ("반납", "찍는 자리", "집기") and h.known == {} and not h.regrasp(0, "")
    assert [h.regrasp(n, "") for n in range(1, 7)] == [True] * 4 + [False] * 2
    for bad in (dict(fault=True), dict(width=5.0), dict(holding=False)):
        h = Hand()
        vars(h).update(bad)
        assert not h.regrasp(0, "") and not h.did
    assert regrasp.slipped(SLIP) and not regrasp.slipped("벽마다 보여야 할 돌기") and not regrasp.slipped("색 영상 0/10장")
