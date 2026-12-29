"""probe_z 의 stay: 닿으면 그 자리에 있고, 못 닿으면 전처럼 위로 (가짜 두산 함수)."""
from types import SimpleNamespace

import pytest

from paving_common.robot_io import RobotIO

P = dict(probe_vel=10.0, contact_n=5.0, timeout_s=1.0, settle_s=0.0, approach_vel=30, approach_acc=30, stiffness=[1] * 6)


@pytest.mark.parametrize('stay,touch,back,free', [(True, True, False, False), (False, True, True, False), (None, True, True, False), (True, False, True, False),
                                                  (False, False, False, True), (False, True, True, True)])      # free: 안 막혔을 때만 그 자리에 (12-29)
def test_stays_only_when_it_touched(stay, touch, back, free):
    force = iter([0.0] + [9.0 if touch else 0.0] * 50)
    dr = SimpleNamespace(DR_BASE=0, DR_MV_MOD_ABS=0, set_ref_coord=lambda *a: None, task_compliance_ctrl=lambda *a: None, release_compliance_ctrl=lambda: None,
                         amovel=lambda *a, **k: None, get_tool_force=lambda r: [0, 0, next(force)], check_motion=lambda: 0)
    r = RobotIO.__new__(RobotIO)
    moves = []
    r.dr, r.ws, r.log = dr, SimpleNamespace(check=lambda p: None), SimpleNamespace(info=lambda m: None, warn=lambda m: None)
    r.posx, r._move_stop = lambda *a: a, lambda: None
    r.movel = lambda p, *a: moves.append(p[2])
    r.current_pos = lambda: [0, 0, 20.0 if touch else 10.0, 0, 180, 0]
    q = r.probe_z(0, 0, 45.0, 10.0, [0, 180, 0], P if stay is None else dict(P, stay=stay, stay_free=free))
    assert q.ok == touch and moves == ([45.0, 45.0] if back else [45.0])
