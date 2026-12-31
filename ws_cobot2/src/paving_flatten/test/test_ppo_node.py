"""인도 전체 요청을 PPO 로 하는지, 답의 형식, 정지: docs/branches/ppo-통합용.md"""
import time

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("dsr_msgs2.srv")
pytest.importorskip("onrobot_rg_msgs.srv")

import test_serve_node
from paving_flatten import ppo_node, serve_node
from paving_flatten.ppo_sweep import approach, grasp
from test_camera_pick import Bench
from test_flatten_node import grips
from test_grasp import PICK
from test_pick_node import Dock
from test_region_node import HOME, at, both, once
from world import VIEW

ASK = dict(kind="fix", area="lower")
WRONG = dict(find="false", pick=[573.4, -222.3, 54.92, 170.6, 179.02, 82.32], image=Dock.images, info=Dock.info, depth=Dock.depths)      # launch 가 v2 용으로 주는 값


def serve(tmp_path, monkeypatch, script, more=None):
    """받침까지 있는 시험용 세계에서 한 번만 쓰게 한다."""
    monkeypatch.setattr(test_serve_node, "Robot", type("Both", (Bench,), dict(image=Dock.images)))
    monkeypatch.setattr(grasp.find, "__defaults__", ((0.0, 0.0, 0.0), True))       # 가상 카메라에는 기준 사진의 어긋남이 없다
    monkeypatch.setitem(ppo_node.SAME, "pick", PICK)
    monkeypatch.setitem(ppo_node.SAME, "max_strokes", 1)
    return test_serve_node.serve(tmp_path, monkeypatch, script, more=WRONG | (more or dict(area="lower", bed=tmp_path / "bed.json")))


@pytest.fixture(autouse=True)
def torch_here():
    pytest.importorskip("torch")


def test_only_whole_sidewalks():
    """PPO 는 인도 전체만 한다. 메꾸기(영역, 피할 블록, 높이)와 판정은 v2 가 한다."""
    assert ppo_node.whole(dict(ASK, last=10))
    for more in (dict(region=at(150, 40, 140, 80)), dict(exclude=[at(37, 40, 74, 80)]), dict(d=7.0), dict(kind="check"), dict(area=None)):
        assert not ppo_node.whole(dict(ASK, **more))


def test_whole_sidewalk_by_ppo(tmp_path, monkeypatch):
    """launch 값과 상관없이 카메라로 찾아 집고, 쓰고, 다시 찍어 답한다. HMI 가 쓰는 값이 모두 있고, 스크래퍼를 반납하고 찍는 자리로 돌아온다."""
    def script(send, wait, w):
        send(dict(ASK, req_id="a"))
        wait(lambda m: m["req_id"] == "a" and m["state"] in serve_node.ENDED)
    got, w = serve(tmp_path, monkeypatch, script)
    mine = [g[0] for g in got]
    end, judged, swept = mine[-1], [m for m in mine if m.get("phase") == "judge"], [m for m in mine if m.get("phase") == "sweep"]
    assert end["state"] in ("done", "failed") and end["method"] == "ppo" and end["strokes"] == 1 and not end["holding"] and not end["blocked"], end
    assert end["pass"] or end["reason"] == serve_node.SAID["limit"], end
    assert {"judged_mm2", "worst_mm", "target_z", "limit"} <= set(end)
    assert judged[0]["measured"] and judged[-1]["measured"] and judged[-1]["strokes"] == 1
    assert np.shape(judged[0]["map"]["d"]) == (38, 10) and judged[0]["map"]["cell"] == 8
    assert len(swept[0]["next"]) == 4 and np.shape(swept[0]["expect"]["d"]) == (38, 10)
    assert grips(w) == ["450", "c", "450"] and np.allclose(w.pose, VIEW, atol=0.05)


def test_stop_in_place(tmp_path, monkeypatch):
    """쥔 채 정지하면 그 자리에서 멈추고, 다음 요청은 사람이 확인할 때까지 거절한다."""
    def script(send, wait, w):
        send(dict(ASK, req_id="a"))
        end = time.monotonic() + 120
        while grips(w) != ["450", "c"] and time.monotonic() < end:
            time.sleep(0.01)
        time.sleep(1.5)
        send(dict(kind="stop", req_id="s"))
        m = wait(lambda m: m["req_id"] == "a" and m["state"] in serve_node.ENDED, 20)[0]
        assert m["state"] == "failed" and "정지" in m["reason"] and m["blocked"]
        send(dict(ASK, req_id="b"))
        assert "다시 켤 것" in wait(lambda m: m["req_id"] == "b", 10)[0]["reason"]
    _, w = serve(tmp_path, monkeypatch, script)
    assert grips(w) == ["450", "c"] and w.calls[-1] == ("stop", 1)


def test_no_policy_no_motion(tmp_path, monkeypatch):
    """정책을 쓸 수 없으면 움직이기 전에 이유를 답한다."""
    def script(send, wait, w):
        send(dict(ASK, req_id="a"))
        m = wait(lambda m: m["req_id"] == "a" and m["state"] in serve_node.ENDED, 60)[0]
        assert m["state"] == "failed" and "PPO 를 쓸 수 없어" in m["reason"] and not m["blocked"]
    more = dict(area="lower", bed=tmp_path / "bed.json", policy=tmp_path / "none.pt")
    _, w = serve(tmp_path, monkeypatch, script, more=more)
    assert not w.calls


def test_upper_from_areas(tmp_path, monkeypatch):
    """위쪽 인도의 자리와 찍는 자세는 areas.json 에서 읽는다."""
    more = both(tmp_path, monkeypatch, "upper")

    def script(send, wait, w):
        send(dict(kind="fix", area="upper", req_id="a"))
        m = wait(lambda m: m["req_id"] == "a" and m["state"] in serve_node.ENDED)[0]
        assert m["method"] == "ppo" and m["strokes"] == 1, m
    got, w = serve(tmp_path, monkeypatch, script, more=more)
    c = next(g[0]["map"]["geom"]["center"] for g in got if g[0].get("map"))
    assert np.hypot(*np.subtract(c, HOME["upper"][0].center)) < 6 and np.allclose(w.pose, HOME["upper"][1], atol=0.05)


def test_same_as_real_runs():
    """2026-12-30 에 합격한 실기의 값 그대로다."""
    want = dict(mode="rolling", measure=True, find=True, descent_speed=20.0, sweep_speed=30.0, max_strokes=15, clear=2.4, edges=False, pipeline=False, held=False,
                pick=[573.87, -222.85, 55.92, 171.80, 179.02, 82.32])
    assert ppo_node.SAME == want


def test_slipped_blade_is_grasped_again(tmp_path, monkeypatch):
    """12-31 사용자: 날이 밀려 잴 수 없으면 포기하지 않고 스크래퍼를 꽂았다가 카메라로 다시 찾아 잡고 이어서 쓴다."""
    monkeypatch.setattr(approach.Approach, "gap_seen", once(approach.Approach.gap_seen, approach.Unseen))

    def script(send, wait, w):
        send(dict(ASK, req_id="a"))
        wait(lambda m: m["req_id"] == "a" and m["state"] in serve_node.ENDED)
    got, w = serve(tmp_path, monkeypatch, script)
    end = got[-1][0]
    assert end["state"] in ("done", "failed") and end["strokes"] == 1 and not end["holding"] and not end["blocked"], end
    assert grips(w) == ["450", "c", "450", "450", "c", "450"] and np.allclose(w.pose, VIEW, atol=0.05)
