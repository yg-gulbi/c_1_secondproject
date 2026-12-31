"""12-30 chan (사용자 "전부 막아 자동때처럼", "일시정지지? 비상정지가 아니라?"):
수동 이동(관절·직교·홈) 도중 CCTV 일시정지 → move_pause · 상태 PAUSED, [재개] → move_resume · 원래 상태, [정지] → move_stop."""
import json
import os
import threading
import time
import types

import pytest

rclpy = pytest.importorskip("rclpy")
from paving_task import hmi_link as H  # noqa: E402


class Cli:
    def __init__(self, calls, name):
        self.calls, self.name = calls, name

    def service_is_ready(self):
        return True

    def call_async(self, req):
        self.calls.append(self.name)


@pytest.fixture
def link():
    rclpy.init(args=[], domain_id=int(os.environ.get("CCTV_DOMAIN", 94)))
    log = types.SimpleNamespace(**{k: (lambda *a, **k: None) for k in ("info", "warn", "warning", "error", "debug")})
    ln = H.HmiLink("dsr01", 12, 4, 3, 2, 2, 8, True, True, log, area="lower")
    ln.calls = []
    ln.pause_cli, ln.resume_cli, ln.stop_cli = Cli(ln.calls, "pause"), Cli(ln.calls, "resume"), Cli(ln.calls, "stop")
    ln.MovePause = ln.MoveResume = ln.MoveStop = types.SimpleNamespace(Request=types.SimpleNamespace)
    ln.st["state"] = H.READY
    yield ln
    ln.node.destroy_node()
    rclpy.try_shutdown()


def send(ln, **c):
    ln.on_cmd(types.SimpleNamespace(data=json.dumps(c)))


def run_move(ln, what):
    go, done = threading.Event(), threading.Event()

    def handler(w):
        go.set()
        done.wait(5)
    ln.controls.append(what)
    t = threading.Thread(target=ln.serve_controls, args=(handler,), daemon=True)
    t.start()
    assert go.wait(2)
    return done, t


@pytest.mark.parametrize("what", ["home", ("move_joint", [0, 0, 90, 0, 90, 0]), ("move_line", [0, 0, 10])])
def test_pause_and_resume_manual_move(link, what):
    done, t = run_move(link, what)
    send(link, cmd="pause", reason="cctv")
    assert link.st["state"] == H.PAUSED and link.calls == ["pause"] and "CCTV" in link.st["action"]
    send(link, cmd="resume")
    assert link.st["state"] == H.READY and link.calls == ["pause", "resume"]
    done.set()
    t.join(2)
    assert link.manual_busy is None and link.st["state"] == H.READY


def test_stop_while_paused_ends_move(link):
    done, t = run_move(link, "home")
    send(link, cmd="pause", reason="cctv")
    send(link, cmd="stop")
    assert link.calls == ["pause", "stop"] and link.st["state"] == H.READY
    done.set()
    t.join(2)


def test_cctv_pause_without_manual_move_changes_nothing(link):
    send(link, cmd="pause", reason="cctv")
    assert link.st["state"] == H.READY and link.calls == []
    done, t = run_move(link, "gripper_open")                   # 그리퍼는 이동이 아님
    send(link, cmd="pause", reason="cctv")
    assert link.st["state"] == H.READY and link.calls == []
    done.set()
    t.join(2)


def test_move_ends_while_paused_restores_state(link):
    done, t = run_move(link, "home")
    send(link, cmd="pause", reason="cctv")
    done.set()                                                 # 멈춘 채 이동이 끝남 (오류 등)
    t.join(2)
    assert link.st["state"] == H.READY and link.manual_paused is None


def test_late_plan_reset_keeps_running(link):
    """12-31 (bugs_1230 1번): [계획 적용] 뒤 늦은 초기화가 이미 RUNNING 인 상태를 READY 로 덮어쓰지 않음."""
    link.reset_req, link.on_reset, link.can_reset = True, (lambda: None), (lambda: None)
    link.st["state"] = H.RUNNING
    link._take_reset()
    assert link.st["state"] == H.RUNNING and link.st["stage"] == -1          # 진행 상황은 비움
    link.reset_req = True
    link.st["state"] = H.STOPPED
    link._take_reset()
    assert link.st["state"] == H.READY                                      # 멈춘 상태에서는 예전처럼 READY
