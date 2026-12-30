"""② 평탄화 요청: 우리 HmiLink 와 v2 의 진짜 요청 노드(flatten_serve)를 토픽으로 잇는다. 로봇이 하는 일(Serve.one)만 가짜. 로봇과 다른 도메인에서 돈다."""
import os
import json
import threading
import time
import types

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("dsr_msgs2.srv")
from paving_flatten import serve_node, stroke_node  # noqa: E402
from paving_task import hmi_link as H  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402

GOOD = {"state": "done", "reason": "합격", "pass": True, "strokes": 3, "worst_mm": 1.4, "judged_mm2": 24000}
BAD = {"state": "failed", "reason": "쓸기 횟수를 다 씀", "pass": False, "strokes": 10, "worst_mm": -2.6, "judged_mm2": 24000}


@pytest.fixture
def pair(monkeypatch):
    rclpy.init(args=[], domain_id=int(os.environ.get("FLAT_DOMAIN", 93)))        # 나눠 동시에 돌릴 때는 묶음마다 다르게
    said = []
    log = types.SimpleNamespace(**{k: said.append for k in ("info", "warn", "warning", "error", "debug")})
    serve, asked = serve_node.Serve(), []
    ex = SingleThreadedExecutor()
    ex.add_node(serve)
    threading.Thread(target=ex.spin, daemon=True).start()
    threading.Thread(target=serve.run, daemon=True).start()
    link = H.HmiLink("dsr01", 12, 4, 3, 2, 2, 8, True, True, log, area="lower")
    link.st["state"] = H.RUNNING
    monkeypatch.setattr(H, "LINK_WAIT", 3.0)
    monkeypatch.setattr(H, "flat_unmeasured", lambda areas: [])
    end = time.monotonic() + 10
    while (not link.flat_req_pub.get_subscription_count() or not link.node.count_publishers(H.FLAT_RESULT_TOPIC)) and time.monotonic() < end:
        time.sleep(0.05)
    p = types.SimpleNamespace(link=link, serve=serve, asked=asked, ex=ex)

    def answers(*todo):
        """요청마다 (답, 멈춘 이유, 쥐고 있는지) 를 차례로 돌려주는 가짜 로봇."""
        todo = list(todo)

        def one(d, **where):
            asked.append(dict(d))
            serve.say(d["req_id"], state="running", reason="", strokes=2, worst_mm=3.0, measured=True, **where)
            time.sleep(0.3)
            return todo.pop(0)
        serve.one = one
    p.answers = answers

    def halting(holding):
        """정지가 올 때까지 쓰는 가짜 로봇."""
        def one(d, **where):
            asked.append(dict(d))
            serve.job = types.SimpleNamespace(halt=threading.Event())
            serve.say(d["req_id"], state="running", reason="", strokes=1, worst_mm=3.0, **where)
            assert serve.job.halt.wait(10)
            serve.blocked = "앞 요청이 멈춘 채 끝남. 로봇과 스크래퍼를 확인하고 노드를 다시 켤 것"      # 진짜 one 이 하는 일
            return {"state": "failed", "reason": "정지 요청을 받음"}, stroke_node.Halted("정지 요청을 받음"), holding
        serve.one = one
    p.halting = halting

    def go():
        """run_flat 을 작업 스레드에서. 반환: 끝난 까닭을 담는 목록."""
        out = []

        def work():
            try:
                link.run_flat()
                out.append("ok")
            except H.StopJob as e:
                out.append(str(e))
        t = threading.Thread(target=work, daemon=True)
        t.start()
        return out, t
    p.go = go
    yield p
    link.stop_reason = "시험 끝"                                        # 남은 작업 스레드를 끝냄
    time.sleep(0.3)
    ex.shutdown(timeout_sec=1.0)
    link.exe.shutdown(timeout_sec=1.0)
    for n in (serve, link.node):                                       # 다음 시험에서 노드가 둘로 보이지 않게
        n.destroy_node()
    rclpy.try_shutdown()


def until(ok, limit=8.0):
    end = time.monotonic() + limit
    while not ok():
        assert time.monotonic() < end, "기다린 일이 안 일어남"
        time.sleep(0.02)


def send(link, **c):
    link.on_cmd(types.SimpleNamespace(data=json.dumps(c)))


def test_pass(pair):
    pair.answers((dict(GOOD), None, False))
    out, t = pair.go()
    t.join(8)
    assert out == ["ok"] and pair.asked[0]["kind"] == "fix" and pair.asked[0]["area"] == "lower"
    f = pair.link.st["flat"]
    assert (f["pass_done"], f["passes"], f["progress"], f["tool"]) == (3, 4, 1.0, "보관") and not pair.link.flat_busy
    assert pair.asked[0]["last"] == 4                    # 12-29 chan: 계획의 횟수(4) = 인도 하나 쓸기 한도


def test_last_follows_plan_and_clamps(pair):
    """12-29 chan: 계획 passes → 요청 last (1~50)."""
    pair.link.plan["passes"] = 80
    pair.answers((dict(GOOD), None, False))
    out, t = pair.go()
    t.join(8)
    assert pair.asked[0]["last"] == 50


def test_both(pair):
    pair.link.plan["area"] = "both"
    pair.answers((dict(GOOD), None, False), (dict(GOOD), None, False))
    out, t = pair.go()
    t.join(8)
    assert out == ["ok"] and [d["area"] for d in pair.asked] == ["lower", "upper"] and pair.link.st["flat"]["pass_done"] == 6


@pytest.mark.parametrize("choice", ["retry", "use", "stop"])
def test_fail_asks(pair, choice):
    pair.answers((dict(BAD), None, False), (dict(GOOD), None, False))
    out, t = pair.go()
    until(lambda: pair.link.st["alarm"])
    a = pair.link.st["alarm"]
    assert a["actions"] == ["retry", "use", "stop"] and "-2.6" in a["msg"]
    send(pair.link, cmd="action", name=choice, id=a["id"])
    t.join(8)
    assert len(pair.asked) == (2 if choice == "retry" else 1) and (out == ["ok"]) == (choice != "stop")
    assert len({d["req_id"] for d in pair.asked}) == len(pair.asked)


def test_done_without_pass_is_not_ok(pair):
    """계획만 했거나(go 없음) 자갈이 모자라면 v2 는 done 이라고 답한다."""
    pair.answers(({"state": "done", "reason": "계획만 했음", "worst_mm": 3.0}, None, False))
    out, t = pair.go()
    until(lambda: pair.link.st["alarm"])
    assert not out and pair.link.st["alarm"]["actions"] == ["retry", "stop"]      # 재 본 결과가 없으면 그대로 쓰기도 없음
    send(pair.link, cmd="stop")
    t.join(8)


def test_both_needs_both_measured(pair):
    pair.link.plan["area"] = "both"
    pair.answers((dict(GOOD), None, False), ({"state": "failed", "reason": "지도를 쓸 수 없음"}, None, False))
    out, t = pair.go()
    until(lambda: pair.link.st["alarm"])
    assert pair.link.st["alarm"]["actions"] == ["retry", "stop"]
    send(pair.link, cmd="stop")
    t.join(8)


@pytest.mark.parametrize("how", [dict(cmd="stop"), dict(cmd="pause", reason="cctv"), dict(cmd="guard_stop"), "heartbeat"])
def test_stop_reaches_v2(pair, how):
    pair.halting(holding=True)
    out, t = pair.go()
    until(lambda: pair.link.st["flat"].get("pass_done") == 1)
    if how == "heartbeat":
        pair.link.hb = time.monotonic() - 10
        pair.link.publish()
    else:
        send(pair.link, **how)
    t.join(8)
    assert out and "스크래퍼를 쥔 채" in out[0] and pair.serve.halted and pair.link.st["state"] in (H.STOPPED, H.ALARM)
    assert pair.link.flat_stuck                                         # 작업 스크립트가 다음 [시작] 때 스크래퍼를 돌려놓음
    pair.link.stop_reason, pair.link.st["state"], pair.link.hb = None, H.RUNNING, None          # 사람이 [시작] 을 누르면 껐다 켜지 않아도 다시 받는다 (12-30 사용자)
    pair.answers((dict(GOOD), None, False))
    out, t = pair.go()
    t.join(8)
    assert out == ["ok"] and len(pair.asked) == 2 and pair.serve.blocked is None


def test_pause_is_refused_while_flat(pair):
    pair.halting(holding=False)
    out, t = pair.go()
    until(lambda: pair.link.st["flat"].get("pass_done") == 1)
    send(pair.link, cmd="pause")
    assert pair.link.st["state"] == H.RUNNING and "[정지]" in pair.link.st["action"]
    send(pair.link, cmd="stop")
    t.join(8)
    assert out and "스크래퍼" not in out[0]


@pytest.mark.parametrize("choice", ["retry", "stop"])
def test_holding_failure_puts_the_scraper_back_and_retries(pair, choice):
    """12-30 사용자 "걸려도 재시도나 정지후에 다시 시작 누르면 되게": [재시도] 면 스크래퍼를 돌려놓은 뒤에 다시 요청하고, 노드는 껐다 켜지 않아도 받는다."""
    order = []

    def one(d, **where):
        order.append("ask")
        if len(order) > 1:
            return dict(GOOD), None, False
        pair.serve.blocked = "앞 요청이 멈춘 채 끝남"
        return {"state": "failed", "reason": "힘 한도"}, RuntimeError("힘 한도"), True
    pair.serve.one = one
    pair.link.on_flat_retry = lambda: order.append("put")
    out, t = pair.go()
    until(lambda: pair.link.st["alarm"])
    a = pair.link.st["alarm"]
    assert a["actions"] == ["retry", "stop"] and "받침" in a["msg"] and pair.link.st["flat"]["tool"] == "집음"
    send(pair.link, cmd="action", name=choice, id=a["id"])
    t.join(8)
    if choice == "retry":
        assert out == ["ok"] and order == ["ask", "put", "ask"] and not pair.link.flat_stuck
    else:
        assert out and out != ["ok"] and order == ["ask"] and pair.link.flat_stuck


def test_other_clients_are_still_refused_after_a_halt(pair):
    """again 이 없는 요청은 전처럼 거절한다."""
    pair.serve.blocked = "멈춘 채 끝남"
    pair.serve.on_request(types.SimpleNamespace(data=json.dumps(dict(req_id="x", kind="fix", area="lower"))))
    assert pair.serve.blocked and pair.serve.now is None and pair.serve.todo.empty()


def test_real_config_matches_paving():
    """두 인도 모두 평탄화할 수 있고, v2 의 자리가 블록을 놓는 자리와 맞는다 (v2 가 벽을 보고 맞추는 범위는 7 mm)."""
    import math
    import os
    from ament_index_python.packages import get_package_share_directory
    from paving_task import plan as PL
    assert H.flat_unmeasured(["upper", "lower"]) == []
    with open(os.path.join(get_package_share_directory("paving_flatten"), "config", "areas.json"), encoding="utf-8") as f:
        areas = json.load(f)
    for a, b in PL.BEDS.items():
        v = areas[a]["bed"]
        x, y = (v["x0"] + v["x1"]) / 2, (v["y0"] + v["y1"]) / 2
        assert abs(x - sum(b["x"]) / 2) < 2 and abs(y - b["mid"][1] - (x - b["mid"][0]) * math.tan(math.radians(PL.YAW))) < 2, a


@pytest.mark.parametrize("area, asked", [("upper", []), ("both", ["lower"])])
def test_guessed_area_is_not_flattened(pair, monkeypatch, area, asked):
    monkeypatch.setattr(H, "flat_unmeasured", lambda areas: [a for a in areas if a == "upper"])
    pair.link.plan["area"] = area
    pair.answers((dict(GOOD), None, False))
    out, t = pair.go()
    until(lambda: pair.link.st["alarm"])
    assert pair.asked == [] and pair.link.st["alarm"]["actions"] == ["skip", "stop"]
    send(pair.link, cmd="action", name="skip", id=pair.link.st["alarm"]["id"])
    t.join(8)
    assert out == ["ok"] and [d["area"] for d in pair.asked] == asked


def test_no_node(pair):
    pair.ex.remove_node(pair.serve)
    pair.serve.destroy_node()
    out, t = pair.go()
    t.join(8)
    assert out == ["평탄화 노드 없음"] and "flatten_serve" in pair.link.st["alarm"]["msg"]


def test_node_dies_midway(pair):
    pair.halting(holding=False)
    out, t = pair.go()
    until(lambda: pair.link.st["flat"].get("pass_done") == 1)
    pair.ex.remove_node(pair.serve)
    pair.serve.destroy_node()
    t.join(8)
    assert out == ["평탄화 노드 꺼짐"]


def test_stage_2_button(pair):
    """HMI [② 바닥 평탄화만]: 계획이 있어야 하고, [시작] 과 구분된다."""
    link = pair.link
    link.st["state"], link.area_codes = H.READY, None
    send(link, cmd="run_stage", stage=1)
    assert not link.started.is_set()
    link.area_codes = {"lower": "x"}
    send(link, cmd="run_stage", stage=1)
    assert link.started.is_set() and link.flat_only and link.st["state"] == H.RUNNING
    link.st["state"] = H.STOPPED
    send(link, cmd="start")
    assert not link.flat_only


@pytest.mark.parametrize("known", [True, False])
def test_judged_failure_is_left_for_after_tamping(pair, known):
    """다질 때는 끝까지 쓸고 쟀으면 기준에 못 미쳐도 묻지 않고 끝낸다. 재 본 결과가 없으면 그대로 묻는다."""
    pair.answers((dict(BAD) if known else {"state": "failed", "reason": "지도를 쓸 수 없음"}, None, False))
    out = []

    def work():
        try:
            out.append(pair.link.run_flat(later=True))
        except H.StopJob:
            out.append("stop")
    t = threading.Thread(target=work, daemon=True)
    t.start()
    if not known:
        until(lambda: pair.link.st["alarm"])
        send(pair.link, cmd="stop")
    t.join(8)
    assert (out == [None] and not pair.link.st["alarm"]) if known else out == ["stop"], out


@pytest.mark.parametrize("n", [1, 2, 3])
def test_ar_shows_the_cells_being_placed(pair, n):
    """3칸을 하려다 n 장만 집으면 AR 에 그 n 칸이 보임 (12-29 실제: 1장일 때 아무것도 안 보임)."""
    from paving_hmi.ar_view import overlay_items
    link = pair.link
    for k in (2, 1, 0):
        link.cell(k, H.CELL_DOING, "집기")
    for k in range(n, 3):
        link.cell(k, H.CELL_WAIT, "")
    pl = link.st["place"]
    blocks = [{"cell": link.order[k], "no": k + 1, "x": 400.0, "y": 30.0 * k, "angle": 0.0} for k in range(12)]
    items = overlay_items("place", {"place": pl}, blocks)
    assert pl["current"] == link.order[0] and len(items) == n
    for k in range(n):
        link.cell(k, H.CELL_DONE, "")
    assert pl["current"] == -1 and not overlay_items("place", {"place": pl}, blocks)


# ---- 12-29: 놓다가 메꾸기도 v2 로
BOX = {"center": [600.0, -120.0], "length": 80.0, "width": 80.0, "yaw": 0.0}


def patch(pair):
    out = []

    def work():
        try:
            out.append(pair.link.run_patch("lower", BOX, [], 8.9, 3, "5·6번 칸"))
        except H.StopJob as e:
            out.append(str(e))
    t = threading.Thread(target=work, daemon=True)
    t.start()
    return out, t


def test_patch(pair):
    """영역·깊이·횟수가 그대로 가고, 계산하는 동안만 생각 중, ② 화면 값은 그대로."""
    pair.link.st["flat"]["tamped"] = {"lower": {"lo": -0.6, "hi": 0.8, "bad": []}}
    was = dict(pair.link.st["flat"])
    pair.answers((dict(GOOD), None, False))
    one = pair.serve.one
    pair.serve.one = lambda d, **k: one(d, phase="judge")
    out, t = patch(pair)
    until(lambda: pair.link.st["place"].get("think"))
    assert pair.link.st["place"]["think"] == {"cells": "5·6번 칸", "n": 3, "max": 3}
    t.join(8)
    d = pair.asked[0]
    assert out[0]["strokes"] == 3 and (d["region"], d["exclude"], d["d"], d["last"]) == (BOX, [], 8.9, 3) and d["req_id"].startswith("patch-")
    assert pair.link.st["place"]["think"] is None and pair.link.st["flat"] == was and not pair.link.flat_busy


@pytest.mark.parametrize("answer,holding,blocked,want", [
    ({"state": "rejected", "reason": "영역이 인도 밖"}, False, None, None), ({"state": "failed", "reason": "지도를 못 씀"}, False, None, None),
    ({"state": "failed", "reason": "힘이 25 N 변함"}, True, "멈춤", "메꾸기 실패"), ({"state": "failed", "reason": "도착 못 함"}, False, "멈춤", "메꾸기 실패")])
def test_patch_trouble(pair, answer, holding, blocked, want):
    """움직이기 전에 못 한 것이면 None (직접 고름), 움직이다 멈췄으면 이어서 움직이지 않음."""
    def one(d, **where):
        pair.serve.blocked = blocked
        return answer, None, holding
    pair.serve.one = one
    out, t = patch(pair)
    t.join(8)
    assert out == [want] and bool(pair.link.st["alarm"]) == bool(want)


def test_patch_stop(pair):
    pair.halting(False)
    out, t = patch(pair)
    until(lambda: pair.asked)
    send(pair.link, cmd="stop")
    t.join(10)
    assert out and isinstance(out[0], str) and pair.link.st["place"]["think"] is None
