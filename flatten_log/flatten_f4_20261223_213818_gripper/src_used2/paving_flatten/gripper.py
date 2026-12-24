"""로봇 자세를 그리퍼 기준점 GripperDA_v1 (플랜지에서 228 mm) 하나로 읽고 만든다 (mm, 도, ROS 의존 없음).

날끝용 기준점(TCP)을 로봇에 따로 두지 않는다. 바꾼 뒤 되돌리지 못하면 다음 작업의 높이가 틀어진다.
"""
import warnings

import numpy as np
from scipy.spatial.transform import Rotation

from .height_map import posx_to_matrix

LENGTH = 228.0


def from_flange(flange):
    """플랜지 자세 posx -> 그리퍼 자세 posx. 로봇에 지금 설정된 TCP 와 무관하다."""
    T = posx_to_matrix(flange)
    return [*(T[:3, 3] + LENGTH * T[:3, 2]).tolist(), *flange[3:6]]


def from_stroke(act, area, drop):
    """쓸기 한 번(날끝, 인도 좌표) -> 시작과 끝의 그리퍼 자세 posx. 날 높이는 로봇 BASE 기준이어야 한다.

    drop: 그리퍼 기준점에서 날끝까지 (mm). 1차 V5 스크래퍼는 47.3. 스크래퍼나 잡는 위치가 바뀌면 다시 잰다.
    """
    u0, v0, u1, v1, yaw, h0, h1, tilt = act
    y, k = np.radians([yaw, tilt])
    along = np.array([np.sin(y) * np.cos(k), np.cos(y) * np.cos(k), np.sin(k)])     # 날의 +v 쪽 끝 방향 (u, v, 위)
    down = along * along[2] - [0, 0, 1]
    down /= np.linalg.norm(down)
    R = Rotation.from_euler("z", area.yaw, degrees=True).as_matrix() @ np.column_stack(
        [-along, np.cross(down, -along), down])                                     # 1차처럼 날이 공구 x 축에 나란하다
    with warnings.catch_warnings():                                                 # 공구가 수직이면 셋째 각을 0 으로 둔다
        warnings.simplefilter("ignore")
        abc = Rotation.from_matrix(R).as_euler("ZYZ", degrees=True).tolist()
    return [[*(np.append(area.to_base((u, v)), h) - drop * R[:, 2]).tolist(), *abc] for u, v, h in ((u0, v0, h0), (u1, v1, h1))]
