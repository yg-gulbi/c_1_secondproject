"""적재대 3장을 도로로 옮기기: 계산과 동작 순서 (가짜 로봇, 가상 장면)."""
import math
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from paving_inspect.depth_step_node import scene as bed_scene
from paving_inspect.repair_lift import LiftAbort, run_lift
from paving_inspect.repair_place import usual_face
from paving_task import take_three as TT

SRC = os.path.join(os.path.dirname(__file__), "..", "..")
sys.path.insert(0, os.path.join(SRC, "paving_stock", "test"))
from test_triple import K, T, scene, stack  # noqa: E402

CFG, DEPTH, INSP = (yaml.safe_load(open(os.path.join(SRC, "paving_inspect", "config", f), encoding="utf-8")) for f in ("repair_lift.yaml", "depth_step.yaml", "inspect.yaml"))
FRAME = bed_scene(INSP, "upper", [], "1", DEPTH["layout"])[1]
KM = np.array([[K[0], 0, K[2]], [0, K[1], K[3]], [0, 0, 1.0]])
LOG = SimpleNamespace(info=lambda m: None, warn=lambda m: None)


def take(mid=(260, 90), deg=3, layers=10, **k):
    bgr, d, _ = scene(mid, deg, layers, **k)
    return TT.plan_take(bgr, [d], KM, T, CFG)[0]


@pytest.mark.parametrize("deg", [0, 3, 40, 90, 150])
def test_fingers_open_across_the_three(deg):
    p = take(deg=deg)
    assert np.hypot(p["xy"][0] - 260, p["xy"][1] - 90) < 2
    rx, _, rz = p["orient"]
    assert abs(((rx - rz) - (90 + deg) + 90) % 180 - 90) < 2                # 벌어지는 방향 = 블록 길이의 직각
    assert abs(rz - CFG["pose"]["rz_near"]) <= 91                           # 손목을 반 바퀴 넘게 돌리지 않음
    assert p["touch_expect_z"] == pytest.approx(161 + TT.K_TOP, abs=1.0)


@pytest.mark.parametrize("tops,line", [((0, 2), 1), ((2,), 3), ((1,), 2)])
def test_partial_top_layer_takes_one_by_its_ends(tops, line):
    bgr, d, at = stack(tops)
    p, st = TT.plan_take(bgr, [d], KM, T, CFG)
    assert p["cells"] == [line] and p["kind"] == "V" and p["on_top"] == len(tops) and p["total"] == 27 + len(tops)
    assert np.hypot(*(np.array(p["xy"]) - at[line - 1])) < 2.5
    rx, _, rz = p["orient"]
    assert abs(((rx - rz) - 2 + 90) % 180 - 90) < 2                         # 벌어지는 방향 = 블록 길이
    assert f"{27 + len(tops)}장" in TT.stack_line(st)


@pytest.mark.parametrize("tops,deg", [((1, 2), 2), ((0, 1), 2), ((0, 1), 70)])
def test_two_side_by_side_are_taken_together(tops, deg):
    bgr, d, at = stack(tops, deg)
    p, _ = TT.plan_take(bgr, [d], KM, T, CFG)
    assert p["kind"] == "D" and p["cells"] == [k + 1 for k in tops]
    assert np.hypot(*(np.array(p["xy"]) - np.mean([at[k] for k in tops], 0))) < 2.5
    assert min(np.hypot(*(np.array(p["touch_xy"]) - at[k])) for k in tops) < 2.5      # 손끝은 틈이 아니라 블록 가운데에
    rx, _, rz = p["orient"]
    assert abs(((rx - rz) - (90 + deg) + 90) % 180 - 90) < 2
    c = TT.set_heights(CFG, p)
    assert c["grip"]["held_mm"] == [45.0, 53.0] and c["place"]["size_mm"]["D"] == [75.0, 49.0] and CFG["grip"]["held_mm"][0] > 70


def test_pair_goes_to_the_road_and_three_wide_grip_is_refused():
    bgr, d, _ = stack((0, 1))
    p = TT.plan_take(bgr, [d], KM, T, CFG)[0]
    for held, ok in ((48.8, True), (73.0, False), (24.4, False)):           # 24.4 = 한 장만 물림
        r = Robot(p["touch_expect_z"], p["touch_expect_z"] + p["tcp_from_touch_mm"] - 125.0)
        h = Hand(r, held)
        spot = {"xy": [540.0, 15.0], "road_from_top_mm": -140.0, "tcp_from_grip_mm": -125.0}
        args = (r, h, p, TT.set_heights(CFG, p), INSP["probe"], LOG, False)
        if ok:
            assert run_lift(*args, sleep=lambda s: None, spot=spot)["where"] == "road"
        else:
            with pytest.raises(LiftAbort, match="잡지 못함"):
                run_lift(*args, sleep=lambda s: None, spot=spot)
            assert h.log[-1] == ("open", False)


def test_refuses_empty_plate():
    with pytest.raises(LiftAbort, match="블록을 못 찾음"):
        take(slots=())


def test_refuses_something_beside_the_stack():
    bgr, d, _ = scene((260, 90), 0, 3)
    P = TT.points_in_base(d, K, T)
    m = (abs(P[..., 0] - 260) < 15) & (P[..., 1] > 134) & (P[..., 1] < 142)
    d[m] = T[2, 3] - 56.0                                                   # 옆에 같은 높이의 물건
    with pytest.raises(LiftAbort, match="물건이 있음"):
        TT.plan_take(bgr, [d], KM, T, CFG)


class Robot:
    """floor(x) 높이에서 닿는 로봇. 쥐고 있으면 블록 바닥이 먼저 닿음."""

    def __init__(self, touch, road):
        self.touch, self.road, self.pos, self.log = touch, road, [540, 15, 170, 131.15, 179.97, -138], []

    def current_pos(self):
        return list(self.pos)

    def movel(self, p, *a):
        self.log.append(list(p))
        self.pos = list(p)

    def probe_z(self, x, y, z0, z1, o, p):
        self.log.append([x, y, z0, *o])
        at = self.road if x > 390 else self.touch if self.hand.w < 10 else -99      # 벌린 손은 묶음 옆으로 내려감
        hit = z1 <= at
        self.pos = [x, y, at if hit and p.get("stay") else z0, *o]
        return SimpleNamespace(ok=hit, z=at if hit else None, z_contact=at if hit else None, reason="contact" if hit else "below_limit")


class Hand:
    def __init__(self, robot, held=73.0):
        self.r, self.w, self.held, self.log = robot, 2.0, held, []
        robot.hand = self

    def open(self, w):
        self.log.append(("open", self.r.pos[0] > 390))
        self.open_z = self.r.pos[2]
        self.w = w
        return w

    def close(self):
        self.log.append(("close", self.r.pos[0] > 390))
        self.w = self.held if self.w > 50 else 2.0
        return self.w

    def width(self):
        return self.w


def go(road_error=0.0, dry=False, deg=30):
    p = take(deg=deg)
    spot = {"xy": [540.0, 15.0], "road_from_top_mm": -140.0, "tcp_from_grip_mm": -125.0, "orient": [131.15, 179.97, -138.8]}
    cfg = TT.set_heights(CFG, p)
    r = Robot(p["touch_expect_z"], p["touch_expect_z"] + p["tcp_from_touch_mm"] - 125.0 + road_error)
    h = Hand(r)
    return run_lift(r, h, p, cfg, INSP["probe"], LOG, dry, sleep=lambda s: None, spot=spot), r, h, p, cfg


def test_moves_three_to_the_road_and_turns_them_straight():
    out, r, h, p, cfg = go()
    assert out["where"] == "road" and h.log[-1] == ("open", True)
    over = [q for q in r.log if q[0] > 390]
    assert all(q[5] == -138.8 for q in over if q[2] < cfg["move"]["travel_z"])
    assert cfg["move"]["travel_z"] >= p["top_z"] + 50                       # 쥔 블록 바닥 (손끝 아래 약 11) 이 더미에 안 닿음
    for a, b in zip(r.log, r.log[1:]):
        if math.hypot(a[0] - b[0], a[1] - b[1]) > 5 and min(a[0], b[0]) < 390 and a is not r.log[0]:
            assert min(a[2], b[2]) >= cfg["move"]["travel_z"] - 0.1         # 옆으로는 높은 곳에서만


def test_lets_go_right_where_it_touches():
    """12-28 사용자: 바닥에 닿은 것이 확인되면 올라갔다 오지 말고 바로 놓기."""
    out, r, h, p, _ = go()
    assert h.open_z == out["place_z"] or abs(h.open_z - out["place_z"]) < 0.01
    i = max(k for k, q in enumerate(r.log) if q[0] > 390 and abs(q[2] - (out["place_z"] + 25)) < 9)
    assert not [q for q in r.log if q[0] > 390 and abs(q[2] - out["place_z"]) < 0.01], i      # 다시 내려오는 이동이 없음


def test_road_at_wrong_height_goes_back_to_the_stack():
    out, r, h, p, _ = go(road_error=12.0)
    assert out["where"] == "back" and h.log[-1] == ("open", False)
    assert "이상함" in out["road_error"]


def test_dry_run_never_grips():
    out, r, h, p, _ = go(dry=True)
    assert "where" not in out and not [q for q in h.log if q[0] == "open"]
    assert min(q[2] for q in r.log if q[0] < 390) > p["top_z"] + 25


def test_road_height_from_two_photos():
    """도로 높이 = 도로 사진의 기준면 차이 - 적재대 사진의 기준면 차이."""
    p = take(deg=0)
    lv = DEPTH["level"]
    road = -17.0
    TT.find_spot, keep = (lambda *a: {"xy": [540.0, 15.0], "road_mm": road, "free": 1}), TT.find_spot
    try:
        s = TT.plan_road(None, None, None, FRAME, p, T, CFG, lv)
    finally:
        TT.find_spot = keep
    top = p["top_z"] - float(usual_face(T, lv) @ [*p["touch_xy"], 1.0])
    assert s["tcp_from_grip_mm"] == pytest.approx(road - top + 15, abs=1.0)


def test_plate_spot_height_and_turn():
    bgr, d, _ = scene((259, 175), 0, 10)
    p, st = TT.plan_take(bgr, [d], KM, T, CFG)
    c = TT.set_heights(CFG, p)
    s = TT.plan_plate(bgr, [d], KM, T, p, (st["x"], st["y"], st["angle"]), c)
    assert s["place"] == "판" and s["xy"][1] < 80
    assert s["tcp_from_grip_mm"] == pytest.approx(-135.0, abs=1.5)          # 10층 자리에서 1층 자리로
    r = Robot(p["touch_expect_z"], 0)
    r.road = None
    h = Hand(r)
    down = p["touch_expect_z"] + p["tcp_from_touch_mm"] - 135.0
    r.probe_z, old = (lambda x, y, z0, z1, o, q: (r.log.append([x, y, z0, *o]), SimpleNamespace(ok=True, z=down, z_contact=down, reason="contact"))[1]
                      if h.w > 50 and y < 80 else old(x, y, z0, z1, o, q)), r.probe_z
    out = run_lift(r, h, p, c, INSP["probe"], LOG, False, sleep=lambda s: None, spot=s)
    assert out["where"] == "road" and out["place_xy"] == s["xy"]


def test_block_put_on_the_plate_is_found_and_the_stack_is_still_first():
    a, b = scene((259, 175), 0, 9), scene((259, 40), 90, 1)
    m = b[1] < a[1] - 3
    img, d = np.where(m[..., None], b[0], a[0]), np.where(m, b[1], a[1]).astype(np.float32)
    got, _ = TT.put_blocks(img, [d], KM, T, {"xy": [259.0, 40.0], "place": "판"})
    assert got["count"] == 3
    assert TT.plan_take(img, [d], KM, T, CFG)[1]["layers"] == 9
