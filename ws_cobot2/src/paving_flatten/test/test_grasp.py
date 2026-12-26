"""F7-1, F7-2, F7-6: docs/parts/flatten/pick-test.md. 가상 영상에서 스크래퍼를 틀어 놓고 찾는다."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from scipy.special import erf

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


def test_f7_1_depth_and_color_sizes():
    """깊이 외곽은 도면과 비교하고 색 경계는 그 안쪽에 맞춘다."""
    assert np.allclose(np.ptp(np.vstack(grasp.SIDES), axis=0), [22.9, 29.0])
    # 실기에서 짧은 변이 27.46 mm까지 보였다. 색 경계와 비교하면 4.5 mm 허용 범위를 넘는다.
    z = grasp.expected(PICK)[2] + gripper.CAMERA_HIGH
    depth, T = np.full((2, 2), 100.0), np.eye(4)
    T[:3, 3] = [*PICK[:2], z - 100.0]
    K = np.array([[100 / 27.46, 0, 0.5], [0, 100 / 30, 0.5], [0, 0, 1]])
    _, info = grasp.rough(depth, K, T, PICK)
    assert np.allclose(info["size"], [27.46, 30.0])
    K[0, 0] = 100 / 28.46
    with pytest.raises(ValueError, match="물체 크기"):
        grasp.rough(depth, K, T, PICK)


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


def test_f7_1_first_edge_between_pixels():
    """한 화소 안에서 경계를 조금씩 옮긴다. 5화소 밖의 더 진한 선은 무시한다."""
    K = np.array([[300., 0, 80], [0, 300., 80], [0, 0, 1]])
    x = np.indices((160, 160))[1]
    args = (NONE, 100., [0.] * 6, K, np.eye(4), 8.)
    for shift in (-0.4, 0., 0.13, 0.31, 0.5, 0.72, 0.97):
        edge = 80 + 3 * 22.9 / 2 + shift
        u = x - edge
        gray = (erf(u / np.sqrt(2)) + 1.5 * erf((u - 5) / np.sqrt(2))).astype(np.float32)
        got = grasp.edges(gray, *args)
        assert got.shape == (grasp.POINTS, 3) and np.all(got[:, 0] == 1)
        assert np.max(np.abs(got[:, 1] - edge)) < 0.1
    assert grasp.edges(np.zeros_like(gray), *args).shape == (0, 3)


def test_f7_1_turn_between_frames():
    """사진마다 손잡이가 실제로 돌아가면 각도 차이로 거부한다."""
    G = posx_to_matrix(above(PICK))
    images, depths = [], []
    for turn in (-2, 0, 2):
        rgb, depth = dock_scene.draw(PICK, (0, 0, turn), G @ high())
        images.extend(rgb)
        depths.extend(depth)
    with pytest.raises(ValueError, match="사진마다"):
        grasp.find(images, depths, dock_scene.K, G @ HANDEYE, PICK, NONE)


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


def test_f7_1_height_estimate():
    """잡기 자세의 기울기를 반영하고, 3회 중 한 번 다른 값이 나와도 중앙값을 쓴다."""
    pick = PICK.copy()
    got = grasp.height_estimate([85.1, 87.2, 85.0], pick)
    assert got["median_top_mm"] == 85.1 and got["spread_mm"] == pytest.approx(2.2)
    assert got["expected_top_mm"] == pytest.approx(87.316826)
    assert got["delta_mm"] == pytest.approx(-2.216826)
    assert got["estimated_pick_z_mm"] == pytest.approx(53.703174)
    assert grasp.height_estimate([88.] * 3, pick)["estimated_pick_z_mm"] > pick[2]
    assert pick == PICK


@pytest.mark.parametrize("tops", [[], [85., 85.], [85., np.nan, 85.], [85., 85., np.inf]])
def test_f7_1_height_estimate_invalid(tops):
    with pytest.raises(ValueError, match="높이 3개"):
        grasp.height_estimate(tops, PICK)


def test_f7_1_reference_pose():
    """보정에 쓰지 않은 정지 영상의 윗면 좌표를 기본 보정값으로 잡기 자세로 바꾼다."""
    # 2026-12-26 find_scraper 123249_556591, 123733_984888을 현재 경계 검출기로 재계산한 face_at.
    for face in ([572.799155, -222.050336, 3.136436], [572.805540, -222.028583, 3.317732]):
        pose = grasp.to_pose(face, PICK)
        off, turn = error(pose, NONE)
        assert off <= 0.3 and turn <= 0.5
        assert pose[2] == PICK[2] and pose[4:] == PICK[4:]


def test_bias_turns_with_scraper():
    """기준 사진의 어긋남은 스크래퍼와 함께 돈다. 그만큼 어긋나게 보인 스크래퍼는 pick 으로 돌아온다."""
    bias, R = (-0.1, 0.7, 1.5), posx_to_matrix(PICK)[:3, :3]
    for move in ((0, 0, 0), (3, -4, 5)):
        W = Rotation.from_euler("z", move[2], degrees=True).as_matrix() @ R
        q = [*(np.add(PICK[:2], move[:2]) + (W @ [bias[0], bias[1], -grasp.TALL])[:2]), move[2] + bias[2]]
        assert np.allclose(error(grasp.to_pose(q, PICK, bias), move), 0, atol=1e-6)
