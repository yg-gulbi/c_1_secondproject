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
    pair.link.stop_reason, pair.link.st["state"], pair.link.hb = None, H.RUNNING, None          # 확인 없이 다시 시작하면 v2 가 거절한다
    out, t = pair.go()
    until(lambda: pair.link.st["alarm"] and "불합격" in pair.link.st["alarm"]["msg"])
    assert "노드를 다시 켤 것" in pair.link.st["alarm"]["msg"] and len(pair.asked) == 1
    send(pair.link, cmd="stop")
    t.join(8)


def test_pause_is_refused_while_flat(pair):
    pair.halting(holding=False)
    out, t = pair.go()
    until(lambda: pair.link.st["flat"].get("pass_done") == 1)
    send(pair.link, cmd="pause")
    assert pair.link.st["state"] == H.RUNNING and "[정지]" in pair.link.st["action"]
    send(pair.link, cmd="stop")
    t.join(8)
    assert out and "스크래퍼" not in out[0]


def test_holding_failure_does_not_offer_retry(pair):
    pair.answers(({"state": "failed", "reason": "힘 한도"}, RuntimeError("힘 한도"), True))
    out, t = pair.go()
    t.join(8)
    assert out == ["평탄화 실패"] and pair.link.st["alarm"]["actions"] == ["stop"] and pair.link.st["flat"]["tool"] == "집음"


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
