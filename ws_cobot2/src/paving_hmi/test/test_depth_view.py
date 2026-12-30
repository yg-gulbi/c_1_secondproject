"""12-28 chan: ④ 깊이 단차 결과 읽기·번호·AR 줄눈 (ROS·paving_inspect 없이, 칸 자리는 가짜)."""
import json

import numpy as np
import pytest

from paving_hmi import depth_view as DV


def box(x0, y0, w, h):
    return np.array([(x0 + w, y0 + h), (x0 + w, y0), (x0, y0), (x0, y0 + h)], float)


# 세로 블록 1·2 가 X 로 나란히 (1 = 로봇 쪽), 줄눈 하나
GEO = ({1: box(400, 100, 24, 75), 2: box(425, 100, 24, 75)},
       [(1, 2, [(424.5, 137.5), (424.5, 105.0), (424.5, 170.0)])])


def write(tmp, area="upper", step=-2.1, status="OVER", cause="tilt", worst=-2.9):
    r = {"area": area, "pattern": "VVVHHHVVVHHH", "level": {"status": "OK", "coef": [0, 0, 39]},
         "cells": [{"cell_id": 1, "status": "OK", "dev_mm": -0.1}, {"cell_id": 2, "status": "OK", "dev_mm": 2.0}],
         "joints": [{"cell_a": 1, "cell_b": 2, "status": status, "step_mm": step, "worst_mm": worst, "cause": cause,
                     "err_mm": 0.3, "reason": None}],
         "joint": {"limit_mm": 1.0}}
    p = tmp / f"depth_{area}.json"
    p.write_text(json.dumps(r))
    return str(p)


def test_load_without_npz_uses_cell_heights(tmp_path):
    d = DV.load(write(tmp_path), geometry=lambda a, c: GEO)
    assert d["area"] == "upper" and not d["real"]
    j = d["joints"][0]
    assert j["status"] == DV.J_OVER and j["tilt"] and j["val"] == -2.9 and j["high"] == 2    # 음수 = b 가 높음
    g, inb = d["grid"], d["inb"]
    assert np.nanmax(g) == 2.0 and np.nanmin(g) == -0.1                   # 칸 안은 칸 높이
    assert inb.sum() > 0 and np.isnan(g[~inb]).all()                     # 칸 밖은 비움


def test_joint_text_uses_hmi_number_for_lower_area(tmp_path):
    d = DV.load(write(tmp_path, "lower"), geometry=lambda a, c: GEO)
    no = lambda cid: DV.hmi_no(1, cid, 12)                               # noqa: E731  아래쪽 인도 = 13번부터
    assert DV.joint_text(d["joints"][0], no) == "2.9 H14 T"
    d2 = DV.load(write(tmp_path, step=0.4, status="OK", cause=None, worst=0.5), geometry=lambda a, c: GEO)
    assert DV.joint_text(d2["joints"][0], lambda c: c) == "0.4 H1"


def test_store_keeps_both_areas(tmp_path):
    st = DV.DepthStore(loader=lambda p: DV.load(p, geometry=lambda a, c: GEO))
    assert st.want(write(tmp_path, "upper"), sync=True)
    assert st.want(write(tmp_path, "lower"), sync=True)
    up, lo = st.results(["upper", "lower"])
    assert up["area"] == "upper" and lo["area"] == "lower"
    assert not st.want(up["path"], sync=True)                            # 같은 파일은 다시 안 읽음
    assert st.want(str(tmp_path / "없음.json"), sync=True) and st.err    # 다른 PC 의 파일
    assert not st.want("/x/result.csv", sync=True)                       # 롤러 검사 노드의 csv 는 무시
    st.clear()
    assert st.results(["upper", "lower"]) == [None, None]


def test_ar_items_blink_only_problem_joints(tmp_path):
    up = DV.load(write(tmp_path, "upper"), geometry=lambda a, c: GEO)
    lo = DV.load(write(tmp_path, "lower", step=0.3, status="OK", cause=None, worst=0.3), geometry=lambda a, c: GEO)
    segs, boxes = DV.ar_items([up, lo], 12, z0=39.0)
    assert len(segs) == 2 and len(boxes) == 4
    (s_up, s_lo) = segs
    assert s_up[5] is True and s_up[4] == "2.9 H2 T" and s_up[3] == DV.J_COLOR[DV.J_OVER]
    assert s_lo[5] is False and s_lo[4] == "0.3 H13"
    assert abs(s_up[1][2] - (39.0 + 2.0 + 0.5)) < 1e-9                   # 줄눈 선 = 높은 쪽 윗면 위


def test_heat_rgb_ends():
    c = DV.heat_rgb(np.array([-9.0, 0.0, 9.0, np.nan]))
    assert tuple(c[1]) == (245, 245, 245)
    assert c[0][2] > c[0][0] and c[2][0] > c[2][2]                        # 낮음 파랑, 높음 빨강


def test_encode_for_web(tmp_path):
    import base64
    up = DV.load(write(tmp_path, "upper"), geometry=lambda a, c: GEO)
    m = DV.encode([up, None], ["위쪽 인도", "아래쪽 인도"], 12, seq=3)
    assert m["seq"] == 3 and m["areas"][1] is None
    a = m["areas"][0]
    assert a["joints"][0]["text"] == "2.9 H2 T" and a["joints"][0]["status"] == DV.J_OVER
    assert [b[0] for b in a["boxes"]] == [1, 2] and a["boxes"][1][2] == 2.0
    g = a["grid"]
    q = np.frombuffer(base64.b64decode(g["b64"]), np.int8).reshape(g["h"], g["w"])
    assert q.max() == 40 and (q == -128).any()                          # 2.0 mm × 20, 칸 밖 = 없음
    json.dumps(m)


def test_ar_follows_found_blocks_not_plan():
    """12-30 사용자 "블럭에 그리게 해주면 안됨, 임의로 그린거잖아": 검사가 블록 자리를 영상에 맞춘 shift_mm 만큼 옮겨 그림 (render 와 같음)."""
    import numpy as np
    pytest.importorskip("paving_inspect.depth_hmi")
    from paving_hmi import depth_view as DVW
    try:
        b0, j0 = DVW._geometry("upper", "1")
    except Exception as e:                                        # noqa: BLE001  paving_inspect 설정이 없는 PC
        pytest.skip(f"paving_inspect 설정 없음: {e}")
    b1, j1 = DVW._geometry("upper", "1", (6.0, -3.0))
    d = [np.linalg.norm(b1[k] - b0[k], axis=1) for k in b0]
    assert all(np.allclose(x, np.hypot(6, 3), atol=1e-6) for x in d)      # 모든 칸이 같은 만큼 (인도 좌표 6, -3 mm)
    assert np.allclose(np.linalg.norm(np.subtract(j1[0][2][0], j0[0][2][0])), np.hypot(6, 3))


def test_load_passes_shift(tmp_path):
    import json
    from paving_hmi import depth_view as DVW
    got = []
    p = tmp_path / "depth_x.json"
    p.write_text(json.dumps({"area": "lower", "pattern": "1", "shift_mm": [4.0, -2.0], "cells": [], "joints": []}))

    def geo(area, code, shift=(0.0, 0.0)):
        got.append(tuple(shift))
        return {1: np.array([[0, 0], [10, 0], [10, 5], [0, 5]], float)}, []
    DVW.load(str(p), geometry=geo)
    assert got == [(4.0, -2.0)]
