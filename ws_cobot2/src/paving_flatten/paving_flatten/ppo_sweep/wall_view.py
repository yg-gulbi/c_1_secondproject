"""정지 높이 지도를 만드는 동안 같은 카메라의 색영상과 보정 정보를 함께 받는다."""
from collections import deque

import cv2
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

ROUNDING_NS = 1000     # 지도 시각은 실수 초로 저장되므로 경계에서 1 µs까지 반올림을 허용한다.


class WallView:
    def __init__(self, node):
        topic = node.declare_parameter("image", "/camera/color/image_raw").value
        info = node.declare_parameter("info", "/camera/color/camera_info").value
        self.frame = node.color_frame
        self.images, self.infos = deque(maxlen=8), deque(maxlen=8)
        kind = CompressedImage if topic.endswith("/compressed") else Image
        node.create_subscription(kind, topic, lambda m: self.images.append(m), qos_profile_sensor_data)
        node.create_subscription(CameraInfo, info, lambda m: self.infos.append(m), qos_profile_sensor_data)

    def _stamp(self, msg):
        s = msg.header.stamp
        if not self.frame or msg.header.frame_id != self.frame or s.sec < 0 or s.nanosec >= 10**9:
            return -1
        return s.sec * 10**9 + s.nanosec

    def get(self, info):
        """깊이 촬영 구간 안에서 시각과 프레임이 일치한 마지막 한 장만 BGR로 변환한다."""
        from .gap_node import ImageUnavailable, picture

        interval = np.asarray(info.get("stamp") if isinstance(info, dict) else None)
        if (interval.shape != (2,) or interval.dtype.kind not in "iuf"
                or not 0 < interval[0] < interval[1] < 2**31):
            raise ValueError("깊이 지도 촬영 시각 오류")
        start, end = (round(float(t) * 1e9) for t in interval)
        calibration = {self._stamp(msg): msg for msg in self.infos}
        for msg in reversed(self.images):
            stamp = self._stamp(msg)
            if stamp <= 0 or stamp not in calibration or not start - ROUNDING_NS <= stamp <= end + ROUNDING_NS:
                continue
            camera = calibration[stamp]
            K = np.array(camera.k, float).reshape(3, 3)
            if (not np.isfinite(K).all() or min(K[0, 0], K[1, 1]) <= 0 or not np.allclose(K[2], [0, 0, 1])
                    or not 0 <= K[0, 2] < camera.width or not 0 <= K[1, 2] < camera.height):
                raise ValueError("색 카메라 내부 보정값 오류")
            try:
                image = picture(msg)
            except (ImageUnavailable, cv2.error, TypeError, ValueError) as e:
                raise ValueError(f"색영상 변환 실패: {e}") from e
            if image is None or image.shape != (camera.height, camera.width, 3):
                raise ValueError("색영상 해상도와 보정 정보가 다름")
            return image, K, stamp
        raise ValueError("깊이 촬영 구간에 색영상과 같은 시각의 카메라 정보가 없음")
