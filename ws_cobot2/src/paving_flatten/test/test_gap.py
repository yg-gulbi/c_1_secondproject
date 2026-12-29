"""F7-5 날끝 찾기, F8-1 벽 찾기, F8-4 날과 벽의 간격, F8-6 틀린 자리 고치기. 간격을 정확히 아는 가상 영상으로 본다."""
from functools import lru_cache

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

import scene
from paving_flatten import blade, gripper, walkway
from paving_flatten.height_map import posx_to_matrix
from paving_flatten.site import Area

DRAWN = Area(304.79, 80.21, (508.0, -118.8), 0.0)                    # 저장된 자리
A, B = walkway.inside(DRAWN)
U, V = DRAWN.length / 2, DRAWN.width / 2
PLANS = [(U - A + 1 + 3.4, V, 0.0), (U, V - B + 1 + 37.5, 0.0), (U, V + B - 1 - 3.4, 90.0), (U + A - 1 - 37.5, V, 90.0)]    # 날의 앞면이나 끝이 벽 하나와 1 mm 떨어지는 네 자리
UP = 45.0                                                            # 날을 내리기 전 높이 (카메라 높이). 벽보다 약 13 mm 위


@lru_cache(maxsize=None)
def case(seed):
    """저장된 인도 자리 2 mm 와 0.5도, 카메라 장착값 1.5 mm 와 0.3도, 쥔 날끝 5 mm 와 4도까지 틀어 놓고 날을 계획한 자리 위로 보낸다."""
    r = np.random.default_rng(seed)
    turn = r.uniform(0, 2 * np.pi)
    real = Area(DRAWN.length, DRAWN.width, (DRAWN.center[0] + 2 * np.cos(turn), DRAWN.center[1] + 2 * np.sin(turn)), r.choice([-.5, .5]))
    E = np.eye(4)
    E[:3, :3] = Rotation.from_rotvec(np.radians(r.uniform(-.3, .3, 3))).as_matrix()
    E[:3, 3] = [*r.uniform(-1.5, 1.5, 2), gripper.CAMERA_HIGH + r.uniform(-.5, .5)]
    tip = np.array([r.uniform(-1.5, 1.5), r.uniform(-5, 0), gripper.BLADE + r.uniform(-1, 3), blade.TILT + r.uniform(-2, 2), r.uniform(-.5, .5), r.uniform(-1, 1)])
    u, v, yaw = PLANS[seed % 4]
    pose = posx_to_matrix(gripper.from_stroke((u, v, u, v, yaw, UP, UP, 0.0), DRAWN)[0])
    image = scene.draw(real, pose, scene.HANDEYE @ E, tip, high=gripper.CAMERA_HIGH, seed=seed)
    area, seen = walkway.find(image, scene.K, pose @ scene.HANDEYE, DRAWN)
    p, look = blade.find(image, scene.K, scene.HANDEYE)
    return image, pose, real, tip, area, p, seen, look


@pytest.mark.parametrize("seed", range(20))
def test_f8_4_gap_from_one_photo(seed):
    """F8-4 (가상): 저장된 자리, 카메라 장착값, 쥔 날끝이 모두 틀려도 잰 간격의 오차가 1 mm 미만."""
    _, pose, real, tip, area, p, _, _ = case(seed)
    error = blade.gaps(p, pose, area) - blade.gaps(tip, pose, real)
    assert np.abs(error).max() < 1.0, np.round(error, 2)


@pytest.mark.parametrize("seed", range(20))
def test_f8_6_aim_makes_the_planned_gap(seed):
    """F8-6 (가상): 사진 한 장으로 고친 뒤 그대로 내리면 간격이 0 mm 보다 크고 2 mm 보다 작다 (계획은 1 mm)."""
    _, pose, real, tip, area, p, _, _ = case(seed)
    u, v, yaw = PLANS[seed % 4]
    new = blade.aim(p, pose, area, (u, v), yaw)
    left = blade.gaps((*tip[:3], 0, 0, tip[5]), new, real)[[0, 2, 3, 1][seed % 4]]      # 똑바로 쥐었을 때의 두께로 본 그 벽과의 간격
    assert 0 < left < 2, round(left, 2)
    assert np.allclose(new[2], pose[2])                              # 높이와 기울기는 바꾸지 않는다


def test_f7_5_tip_from_one_photo():
    """F7-5 (가상): 카메라 장착값이 맞을 때 날끝의 옆 위치 오차 0.5 mm 이하."""
    E = np.eye(4)
    E[2, 3] = gripper.CAMERA_HIGH
    for seed, tip in enumerate(((0, -2.5, 47.3, -4, 0, 0), (1, -4, 49.3, -2, .3, .5), (-1, 0, 46.3, -6, -.3, -.5))):
        pose = posx_to_matrix(gripper.from_stroke((U, V, U, V, 90.0, UP, UP, 0.0), DRAWN)[0])
        p, _ = blade.find(scene.draw(DRAWN, pose, scene.HANDEYE @ E, np.array(tip, float), high=gripper.CAMERA_HIGH, seed=seed), scene.K, scene.HANDEYE)
        assert np.abs(p[:2] - tip[:2]).max() < 0.5, np.round(p, 2)


@pytest.mark.parametrize("u, yaw", [(7.0, -3.0), (6.0, -1.0), (298.0, 3.0)])
def test_f8_4_studs_behind_the_scraper(u, yaw):
    """F8-4 (가상): 끝 벽 옆에서 시작하면 끝 벽의 돌기가 쥔 스크래퍼에 가린다. 가린 돌기를 보이지 않는 벽으로 세지 않는다."""
    pose, tip = posx_to_matrix(gripper.from_stroke((u, 40.0, u, 40.0, yaw, UP, UP, 0.0), DRAWN)[0]), np.array([-.5, -2.5, 47.3, 0, 0, .5])
    image = scene.draw(DRAWN, pose, scene.HANDEYE, tip)
    found, _ = walkway.find(image, scene.K, pose @ scene.HANDEYE, DRAWN, hide=blade.cover(scene.K, scene.HANDEYE))
    assert np.hypot(*np.subtract(found.center, DRAWN.center)) < 0.3


@pytest.mark.parametrize("tilt", [-13.5, -9.0, 9.0])
def test_f8_4_turned_scraper(tilt):
    """많이 밀어 스크래퍼가 손 안에서 돌아가도 (2026-12-24 20:28 에 -13.5도) 날끝을 찾는다."""
    E = np.eye(4)
    E[2, 3] = gripper.CAMERA_HIGH
    for seed in range(3):
        pose = posx_to_matrix(gripper.from_stroke((60.0 + 80 * seed, 40.0, 200.0, 40.0, -2.0, UP, UP, 0.0), DRAWN)[0])
        tip = np.array([-0.8, 3.9 if tilt < -10 else -2.0, 47.3, tilt, 0.1, 0.8])
        p, _ = blade.find(scene.draw(DRAWN, pose, scene.HANDEYE @ E, tip, high=gripper.CAMERA_HIGH, seed=seed), scene.K, scene.HANDEYE)
        assert np.hypot(*(p - tip)[:2]) < 1.5, np.round(p - tip, 2)      # 기울기는 재지 않는다 (blade.TILT). 10도쯤 돌아가면 1 mm 남짓 틀린다


def test_f8_4_refuses_gravel_as_blade():
    """F8-4 (가상): 어느 자리, 어느 방향에서도 자갈과 벽을 쥔 날로 착각하지 않는다."""
    for du in (0, 40, -60):
        for yaw in (90.0, 70.0, 0.0):
            pose = posx_to_matrix(gripper.from_stroke((U + du, V, U + du, V, yaw, UP, UP, 0.0), DRAWN)[0])
            for seed in (0, 1):
                with pytest.raises(ValueError):
                    blade.find(scene.draw(DRAWN, pose, scene.HANDEYE, None, seed=seed), scene.K, scene.HANDEYE)


def test_f8_4_refuses_what_it_cannot_see():
    """F8-4 (가상): 스크래퍼가 없거나 벽이 보이지 않으면 간격을 내지 않는다."""
    pose = posx_to_matrix(gripper.from_stroke((U, V, U, V, 90.0, UP, UP, 0.0), DRAWN)[0])
    empty = scene.draw(DRAWN, pose, scene.HANDEYE, None)
    with pytest.raises(ValueError):
        blade.find(empty, scene.K, scene.HANDEYE)
    with pytest.raises(ValueError):
        walkway.find(np.random.default_rng(0).integers(0, 255, empty.shape, np.uint8), scene.K, pose @ scene.HANDEYE, DRAWN)
    for du, dv in ((0, 12), (0, -12), (0, 40)):                      # 저장된 자리가 크게 틀렸을 때 옆 돌기 줄을 인도로 착각하지 않는다
        with pytest.raises(ValueError):
            walkway.find(empty, scene.K, pose @ scene.HANDEYE, Area(DRAWN.length, DRAWN.width, (DRAWN.center[0] + du, DRAWN.center[1] + dv), 0.0))
