"""AR 투영·그릴 것 시험 (12-24 chan)."""
import numpy as np

from paving_hmi import ar_view as A


def test_project_center():
    T = np.eye(4)
    T[:3, 3] = [0, 0, -500]                               # 카메라가 원점 500 mm 앞에서 +Z 를 봄
    (u, v), = A.project([(0, 0, 0)], (600, 600, 320, 240), T)
    assert abs(u - 320) < 1e-6 and abs(v - 240) < 1e-6
    assert A.project([(0, 0, -600)], (600, 600, 320, 240), T)[0] is None     # 카메라 뒤


def test_stock_labels():
    s = {"stock": {"counts": [4, None, 6, 0], "failed": [False, True, False, False]}}
    it = A.overlay_items("stock", s)
    assert [x[2] for x in it] == ["4", "?", "6", "0"]
    assert it[2][1][2] == A.RACK_BASE_Z + 6 * A.THICK


def test_place_only_current_with_numbers():
    blocks = [{"x": 400.0 + 30 * k, "y": 150.0, "angle": 1.2, "cell": k, "no": k + 1} for k in range(3)]
    s = {"place": {"current": 1, "cells": [2, 1, 0]}, "inspect": {"current": -1, "dz": [None] * 3}}
    it = A.overlay_items("place", s, blocks)
    assert len(it) == 1 and "포설 위치 2번" in it[0][4] and "X 430.0" in it[0][4]
    assert A.overlay_items("inspect", s, blocks) == []
    s["inspect"] = {"current": 2, "dz": [None, None, 1.234]}
    it = A.overlay_items("inspect", s, blocks)
    assert "단차 측정 3번" in it[0][4] and "+1.23 mm" in it[0][4]


def test_guard_tcp_reply_goes_to_tcp_not_state():
    """12-24 Codex P0: get_current_posx 답이 로봇 상태 처리로 새지 않고 tcp 에 들어감."""
    import time
    from types import SimpleNamespace as NS
    from paving_hmi.guard import Guard
    g = Guard.__new__(Guard)                        # 서비스 없이 답 처리만 시험
    for k, v in dict(tcp=None, t_tcp=0.0, want_tcp=True, t_want=0.0, jts=None, _busy={}, _wait={}, late={},
                     force_on=False, gen=0, state=None, t_state=0.0, t_data=0.0, events=[]).items():
        setattr(g, k, v)
    fut = NS(result=lambda: NS(success=True, task_pos_info=[NS(data=[1, 2, 3, 4, 5, 6, 0])]))
    g._busy["tcp"] = (time.time(), fut, 0)
    g._on_result("tcp", fut)
    assert g.tcp == [1, 2, 3, 4, 5, 6] and g.state is None and g.t_state == 0.0
    g.want_tcp, g.tcp = False, None                  # AR 끈 뒤 늦은 답은 버림
    g._busy["tcp"] = (time.time(), fut, 0)
    g._on_result("tcp", fut)
    assert g.tcp is None
