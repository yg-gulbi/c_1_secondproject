"""[시작] 뒤 자동 ④: 완료로 바뀔 때 한 번만 요청."""
import os
from types import SimpleNamespace as NS

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
M = pytest.importorskip("paving_hmi.hmi_main")
P = M.P


def win(steps=(True,) * 4, alive=True, dz=None, full=True):
    w = NS(sent=0, run_full=full, auto_insp_sent=False, log=lambda *a: None, inspect_alive=lambda: alive,
           node=NS(insp_meas=None, status={"state": P.RUNNING, "plan": {"steps": list(steps)}, "inspect": {"dz": [dz]}}))
    w.request_inspect = lambda: (setattr(w, "sent", w.sent + 1), w.ok)[1]
    w.ok = True
    w.auto_inspect_retry = lambda: M.MainWindow.auto_inspect_retry(w)
    w.insp_done_in_run = lambda s: M.MainWindow.insp_done_in_run(w, s)
    return w


def feed(w, *states):
    for st in states:
        w.node.status["state"] = st
        M.MainWindow.auto_inspect_tick(w)
    return w.sent


def test_once_when_the_run_finishes():
    w = win()
    assert feed(w, P.RUNNING, P.PAUSED, P.RUNNING) == 0
    assert feed(w, P.DONE, P.DONE, P.RUNNING, P.DONE) == 1


@pytest.mark.parametrize("kw", [dict(steps=(True, True, True, False)), dict(alive=False), dict(dz=0.3), dict(full=False)])
def test_not_requested(kw):
    assert feed(win(**kw), P.RUNNING, P.DONE) == 0


def test_not_after_stop_or_when_hmi_opens_on_a_finished_run():
    assert feed(win(), P.RUNNING, P.STOPPED) == 0
    assert feed(win(), P.DONE, P.DONE) == 0


def test_refused_then_retried(monkeypatch):
    """12-29 (버그 19): 요청이 막히면 '보냄'으로 안 치고 2초 뒤 다시."""
    t = [1000.0]
    monkeypatch.setattr(M.time, "time", lambda: t[0])
    w = win()
    w.ok = False
    feed(w, P.RUNNING, P.DONE)
    assert w.sent == 1 and not w.auto_insp_sent
    w.ok = True
    t[0] += 2.5
    feed(w, P.DONE)
    assert w.sent == 2 and w.auto_insp_sent
    t[0] += 5
    feed(w, P.DONE)
    assert w.sent == 2
