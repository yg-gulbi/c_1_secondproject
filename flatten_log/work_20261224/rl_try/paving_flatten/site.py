"""도면의 인도 크기와 현장에서 맞춘 위치로 시공 구역을 정한다 (mm, 도, ROS 의존 없음).

인도 좌표 u: 로봇 쪽 벽에서 길이 방향, v: -Y 쪽 벽에서 폭 방향.
"""
import json
from dataclasses import dataclass, replace

import numpy as np


@dataclass(frozen=True)
class Area:
    length: float
    width: float
    center: tuple            # 인도 가운데의 BASE X, Y
    yaw: float               # BASE X 에서 반시계 방향

    def _rot(self):
        c, s = np.cos(np.radians(self.yaw)), np.sin(np.radians(self.yaw))
        return np.array([[c, -s], [s, c]])

    def to_local(self, points):
        """BASE 점 -> (u, v, 높이)."""
        uv = (points[:, :2] - self.center) @ self._rot() + (self.length / 2, self.width / 2)
        return np.column_stack([uv, points[:, 2]])

    def to_base(self, uv):
        return (np.asarray(uv, float) - (self.length / 2, self.width / 2)) @ self._rot().T + self.center


def load(path, name="upper"):
    with open(path) as f:
        d = json.load(f)
    a = d["areas"][name]
    return Area(d["drawing"]["length_mm"], d["drawing"]["width_mm"], tuple(a["center"]), a["yaw_deg"])


def register(area, found, tol=5.0):
    """카메라로 찾은 경계(paving_vision.bed.find_bed 결과)에 도면을 맞춘다. 크기는 도면 값을 유지한다.

    찾은 크기가 도면과 tol 넘게 다르면 다른 구역을 봤거나 잘못 찾은 것이므로 멈춘다.
    """
    dl = found["x1"] - found["x0"] - area.length
    dw = found["y1"] - found["y0"] - area.width
    if not (abs(dl) <= tol and abs(dw) <= tol):
        raise ValueError(f"도면과 크기가 다름: 길이 {dl:+.1f}, 폭 {dw:+.1f} mm. 작업자 확인 필요")
    center = ((found["x0"] + found["x1"]) / 2, (found["y0"] + found["y1"]) / 2)
    return replace(area, center=center, yaw=float(found.get("yaw", 0.0)))
