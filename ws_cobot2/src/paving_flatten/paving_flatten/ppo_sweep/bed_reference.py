"""정지 촬영한 깊이 지도에서 색영상의 벽 탐색 기준을 얻는다. 날과의 간격은 따로 잰다."""
import numpy as np

from .site import Area

DRAWING_MM = (304.79, 80.21)    # config/site.json. 등록한 구역은 도면 치수를 유지한다.
SIZE_TOL_MM = 5.0               # site.register의 도면 대비 길이·폭 허용 오차
MAX_SHIFT_MM = 5.0              # flatten_node.FAR. 더 큰 이동을 요구하는 관측은 쓰지 않는다.


def reference(info):
    """이번 쓸기 직전 shoot에서 정지와 새 촬영 시각을 확인한 HeightMapNode의 info를 받는다."""
    if (not isinstance(info, dict) or info.get("valid") is not True or info.get("plan_ready") is not True
            or info.get("placed_by") != "bed" or info.get("T_color_cloud_from") != "카메라 공장 보정값"):
        raise ValueError("등록한 구역의 공장 보정 정지 지도가 필요함")

    def field(key, shape=()):
        x = np.asarray(info.get(key))
        if x.shape != shape or x.dtype.kind not in "iuf" or not np.isfinite(x).all():
            raise ValueError(f"정지 지도 {key} 누락 또는 오류")
        return x.astype(float)

    start, end = field("stamp", (2,))
    frames = info.get("frames")
    if not isinstance(frames, (int, np.integer)) or frames < 2 or not 0 < start < end:
        raise ValueError("정지 지도의 촬영 시각 또는 장수 오류")
    if field("occluded") != 0:
        raise ValueError("정지 지도에 가려진 곳이 있음")

    size = field("size", (2,))
    faces = field("bed_faces", (3, 2))        # 양 끝 벽, 로봇 쪽 절반의 양옆 벽, 먼 쪽 절반의 양옆 벽
    shift = field("bed_shift", (3,))
    if not np.allclose(size, DRAWING_MM, rtol=0, atol=1e-6) or np.abs(faces.sum(axis=1)).max() > SIZE_TOL_MM:
        raise ValueError("정지 지도의 벽 사이 길이 또는 폭이 도면과 맞지 않음")
    if not np.allclose(shift, (faces[:, 0] - faces[:, 1]) / 2, rtol=0, atol=1e-6):
        raise ValueError("정지 지도의 벽 위치와 이동량이 일치하지 않음")
    if np.hypot(shift[0], shift[1:]).max() > MAX_SHIFT_MM or np.ptp(shift[1:]) > MAX_SHIFT_MM:
        raise ValueError("정지 지도의 벽 이동량 또는 양쪽 절반의 위치 차이가 큼")

    # 벽 양쪽의 중앙으로 이동한다. 자갈 높이에 따라 흔들리는 두 절반의 차이로 yaw를 바꾸지 않는다.
    area = Area(*size.tolist(), tuple(field("center", (2,)).tolist()), float(field("yaw")))
    center = area.to_base(size / 2 + [shift[0], shift[1:].mean()])
    return Area(area.length, area.width, tuple(center.tolist()), area.yaw)
