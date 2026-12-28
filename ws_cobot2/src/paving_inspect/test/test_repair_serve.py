"""repair_serve 요청 → 실행 인자 (12-28 chan). ROS·로봇 없음."""
import pytest

from paving_inspect.repair_serve import build_cmd


def test_build_cmd():
    c = build_cmd({"area": "lower", "cell": 7, "pattern": "VVVHHH", "seq": 3}, "-p unseen_ok:=true")
    assert c[:4] == ["ros2", "run", "paving_inspect", "repair"]
    for a in ("area:=lower", "cell:=7", "seq:=3", "pattern:=VVVHHH", "unseen_ok:=true"):
        assert a in c


@pytest.mark.parametrize("req", [{"area": "mid", "cell": 1}, {"area": "upper", "cell": 0},
                                 {"area": "upper", "cell": 2, "pattern": "1; rm"}])
def test_bad_request(req):
    with pytest.raises(ValueError):
        build_cmd(req)
