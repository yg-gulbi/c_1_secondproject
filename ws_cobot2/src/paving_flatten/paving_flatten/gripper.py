"""로봇 자세를 그리퍼 기준점 GripperDA_v1 (플랜지에서 228 mm) 하나로 읽고 만든다 (mm, 도, ROS 의존 없음).

날끝용 기준점(TCP)을 로봇에 따로 두지 않는다. 바꾼 뒤 되돌리지 못하면 다음 작업의 높이가 틀어진다.
"""
import warnings

import numpy as np
from scipy.spatial.transform import Rotation

from .height_map import posx_to_matrix

LENGTH = 228.0
BLADE = 47.3                     # 기준점에서 날끝까지. 1차와 같은 V5 스크래퍼 (플랜지에서 275.3)
CAMERA_HIGH = 9.7                # 카메라로 잰 높이가 로봇 높이보다 이만큼 크다. 2026-12-23 에 세 가지로 구한 8.7, 9.8, 10.7 의 평균


def from_flange(flange):
    """플랜지 자세 posx -> 그리퍼 자세 posx. 로봇에 지금 설정된 TCP 와 무관하다."""
    T = posx_to_matrix(flange)
    return [*(T[:3, 3] + LENGTH * T[:3, 2]).tolist(), *flange[3:6]]


def from_stroke(act, area, blade=BLADE, high=CAMERA_HIGH, side=(0.0, 0.0)):
    """쓸기 한 번(날끝, 인도 좌표, 카메라로 잰 높이) -> 시작과 끝의 그리퍼 자세 posx.

    스크래퍼나 잡는 위치가 바뀌면 blade 를, 카메라 보정이 바뀌면 high 를 다시 잰다.
    side: 쥔 날끝이 기준점에서 벗어난 양 (공구 x = 날을 따라, 공구 y = 날 앞뒤). 그만큼 반대로 보내 날끝이 계획한 길을 지나게 한다.
    """
    u0, v0, u1, v1, yaw, h0, h1, tilt = act
    y, k = np.radians([yaw, tilt])
    along = np.array([np.sin(y) * np.cos(k), np.cos(y) * np.cos(k), np.sin(k)])     # 날의 +v 쪽 끝 방향 (u, v, 위)
    down = along * along[2] - [0, 0, 1]
    down /= np.linalg.norm(down)
    x = along if yaw < 0 else -along                                                # 날은 앞뒤가 같으므로 6번 축이 덜 도는 쪽으로 쥔다
    R = Rotation.from_euler("z", area.yaw, degrees=True).as_matrix() @ np.column_stack(
        [x, np.cross(down, x), down])                                               # 1차처럼 날이 공구 x 축에 나란하다
    with warnings.catch_warnings():                                                 # 공구가 수직이면 셋째 각을 0 으로 둔다
        warnings.simplefilter("ignore")
        abc = Rotation.from_matrix(R).as_euler("ZYZ", degrees=True).tolist()
    return [[*(np.append(area.to_base((u, v)), h - high) - R @ [*side, blade]).tolist(), *abc] for u, v, h in ((u0, v0, h0), (u1, v1, h1))]
