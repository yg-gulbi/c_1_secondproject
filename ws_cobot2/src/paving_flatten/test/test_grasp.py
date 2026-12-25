"""F7-1, F7-2, F7-6: docs/parts/flatten/pick-test.md. 가상 영상에서 스크래퍼를 틀어 놓고 찾는다."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

import dock_scene
from paving_flatten import grasp, gripper
from paving_flatten.height_map import posx_to_matrix

HANDEYE = np.array([[-1, 0, 0, 31.2], [0, -1, 0, 78.5], [0, 0, 1, -206.8], [0, 0, 0, 1.0]])
PICK = [573.4, -222.3, 55.92, 170.6, 179.02, 82.32]
VIEW = [539.2, -206.2, 274.7, 148.2, 179.94, 148.7]
NONE = (0.0, 0.0, 0.0)


def high():
    """카메라가 로봇보다 CAMERA_HIGH 만큼 높게 재는 장착값. 코드가 아는 자리는 HANDEYE 이고 실제 카메라는 그만큼 낮다."""
    E = np.eye(4)
    E[2, 3] = gripper.CAMERA_HIGH
    return HANDEYE @ E


def look(move, tcp, seed=0, frames=3, last=True, what={}, camera=None):
    G = posx_to_matrix(tcp)
    images, depths = dock_scene.draw(PICK, move, G @ (high() if camera is None else camera), seed=seed, frames=frames, what=what)
    return grasp.find(images, depths, dock_scene.K, G @ HANDEYE, PICK, NONE, last)


def error(pose, move):
    d = Rotation.from_matrix(posx_to_matrix(pose)[:3, :3].T @ Rotation.from_euler("z", move[2], degrees=True).as_matrix() @ posx_to_matrix(PICK)[:3, :3]).magnitude()
    return np.hypot(*np.subtract(pose[:2], np.add(PICK[:2], move[:2]))), np.degrees(d)


def above(pose):
    return [*pose[:2], 182.0, *pose[3:]]


@pytest.mark.parametrize("seed", range(10))
def test_f7_6_moved(seed):
    """5 mm, 5도까지 틀어 놓고, 멀리서 한 번, 바로 위에서 한 번 찾는다."""
    r = np.random.default_rng(seed)
    move = [*r.uniform(-5, 5, 2), r.uniform(-5, 5)]
    first, _ = look(move, VIEW, seed, last=False)
    assert error(first, move)[0] < grasp.APART
    pose, info = look(move, above(first), seed + 100)
    off, turn = error(pose, move)
    assert off < 1 and turn < 1, (move, off, turn, info["spread"])
    assert pose[2] == PICK[2] and np.allclose(pose[4:], PICK[4:])


def test_f7_1_repeat():
    got = np.array([look(NONE, above(PICK), s)[0] for s in range(10)])
    assert np.ptp(got[:, :2], axis=0).max() < 0.3 and np.ptp(got[:, 3]) < 1


@pytest.mark.parametrize("what", [dict(scraper=False), dict(scraper=False, roller=False)], ids=["롤러만", "빈 받침"])
@pytest.mark.parametrize("tcp", [VIEW, above(PICK)], ids=["멀리", "바로 위"])
def test_f7_2_nothing(what, tcp):
    with pytest.raises(ValueError, match="손잡이 높이의 물체"):
        look(NONE, tcp, what=what, last=tcp is not VIEW)


@pytest.mark.parametrize("move, why", [((24.0, 0, 0), "옮겨짐|크기"), ((0, -24.0, 0), "옮겨짐|크기"), ((0, 0, 14.0), "돌아가 있음|찾음|어긋남")])
def test_f7_2_too_far(move, why):
    with pytest.raises(ValueError, match=why):
        look(move, above(PICK))


def test_f7_2_out_of_sight():
    with pytest.raises(ValueError, match="화면 밖"):
        look(NONE, [300.0, 100.0, *VIEW[2:]])


def test_bias_turns_with_scraper():
    """기준 사진의 어긋남은 스크래퍼와 함께 돈다. 그만큼 어긋나게 보인 스크래퍼는 pick 으로 돌아온다."""
    bias, R = (-0.1, 0.7, 1.5), posx_to_matrix(PICK)[:3, :3]
    for move in ((0, 0, 0), (3, -4, 5)):
        W = Rotation.from_euler("z", move[2], degrees=True).as_matrix() @ R
        q = [*(np.add(PICK[:2], move[:2]) + (W @ [bias[0], bias[1], -grasp.TALL])[:2]), move[2] + bias[2]]
        assert np.allclose(error(grasp.to_pose(q, PICK, bias), move), 0, atol=1e-6)
