"""F4-3: docs/parts/flatten/sand-sim.md"""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from paving_flatten import gripper, planner
from paving_flatten.height_map import posx_to_matrix
from paving_flatten.site import Area

BLADE, HIGH = 47.3, 9.7              # 1차 V5 스크래퍼, 카메라 높이 - 로봇 높이


def test_f4_3_stroke_as_gripper_pose():
    area = Area(304.79, 80.21, (509.6, -116.1), 1.1)
    for act in planner.candidates(np.random.default_rng(0), 22.5, 200):
        yaw, tilt = np.radians([act[4], act[7]])
        side = np.array([[37.5], [-37.5]]) * [np.sin(yaw), np.cos(yaw), np.tan(tilt)]          # 시뮬레이션이 보는 날 양 끝
        for tip, pose in zip((act[[0, 1, 5]], act[[2, 3, 6]]), gripper.from_stroke(act, area)):
            ends = posx_to_matrix(pose) @ [[-37.5, 37.5], [0, 0], [BLADE, BLADE], [1, 1]]      # 로봇 자세에서 계산한 날 양 끝
            ends = area.to_local(ends[:3].T) + [0, 0, HIGH] - tip                              # 카메라 높이로
            assert min(np.abs(ends - side).max(), np.abs(ends[::-1] - side).max()) <= 0.05     # 날은 앞뒤가 같다


def test_f4_3_same_grip_as_phase_1():
    pose = gripper.from_stroke((20, 40, 280, 40, 0, 22, 22, 0), Area(304.79, 80.21, (509.6, -116.1), 0.0))[0]
    now, before = (Rotation.from_euler("ZYZ", a, degrees=True) for a in (pose[3:], (171.80, 179.02, 82.32)))   # 1차 flat_precise.py 의 쓸기 자세
    assert np.degrees((now.inv() * before).magnitude()) <= 1.5 and pose[2] == pytest.approx(22 + BLADE - HIGH)


@pytest.mark.parametrize("yaw", [-60.0, -29.0, 0.0, 40.0, 90.0])
def test_blade_side_puts_tip_on_plan(yaw):
    """2026-12-24 실측: 쥔 날끝이 공구 기준 (-1.2, -3.9) mm 벗어남. 그 자세에서 날끝을 다시 계산하면 계획한 자리여야 한다."""
    area, side = Area(304.79, 80.21, (509.6, -116.1), 1.1), (-1.2, -3.9)
    act = [80.0, 40.0, 200.0, 42.0, yaw, 24.0, 25.0, 0.7]
    for pose, (u, v, h) in zip(gripper.from_stroke(act, area, side=side), ((80, 40, 24), (200, 42, 25))):
        tip = (posx_to_matrix(pose) @ [*side, BLADE, 1])[:3]
        assert np.allclose(tip, [*area.to_base((u, v)), h - HIGH], atol=1e-6)
    assert gripper.from_stroke(act, area) == gripper.from_stroke(act, area, side=(0.0, 0.0))
