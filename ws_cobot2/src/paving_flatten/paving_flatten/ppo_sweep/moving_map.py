"""이동 중 쓸기 후보를 미리 고르기 위한 부분 지도. 정지 촬영이나 안전 판정에는 쓰지 않는다."""
import numpy as np
from scipy.spatial.transform import Rotation

from .sand_sim import CELL, SHAPE

TTL = 0.3             # 관측의 유효 시간 (초)
MIN_DEPTH = 250.0    # 날 근처에서 깊이를 믿기 어려운 거리 (mm, 설계 문서 모듈 4)


def pose_at(history, stamp):
    """촬영 시각(초)을 사이에 둔 두 (시각, TCP posx)로 BASE←TCP를 보간한다. 외삽하지 않는다."""
    if len(history) < 2 or not np.isfinite(stamp):
        return None
    t = np.array([s for s, _ in history], float)
    if not np.isfinite(t).all() or not (np.diff(t) > 0).all() or not t[0] <= stamp <= t[-1] or t[-1] - stamp > TTL:
        return None
    i = max(1, np.searchsorted(t, stamp))
    dt = t[i] - t[i - 1]
    if dt > 0.1:
        return None
    a, b = (np.asarray(history[j][1], float) for j in (i - 1, i))
    if any(p.shape != (6,) or not np.isfinite(p).all() for p in (a, b)):
        return None
    # ZYZ는 같은 자세가 180도 부근에서 여러 각으로 표현된다. 상대 회전의 최단 경로를 쓴다.
    first, last = Rotation.from_euler("ZYZ", [a[3:], b[3:]], degrees=True)
    turn = (first.inv() * last).as_rotvec()
    # 12월 27일 쓸기와 상승 중 연속 표본 간 최대 62 ms, 97 mm/s. 큰 도약은 버린다.
    if np.linalg.norm(b[:3] - a[:3]) > 120 * dt or np.linalg.norm(turn) > np.radians(45) * dt:
        return None
    f = (stamp - t[i - 1]) / dt
    T = np.eye(4)
    T[:3, :3] = (first * Rotation.from_rotvec(f * turn)).as_matrix()
    T[:3, 3] = a[:3] + f * (b[:3] - a[:3])
    return T


class MovingMap:
    """쓸기마다 새로 생성한다. 칸마다 최근에 보인 중앙값을 유지하고 가려지면 즉시 지운다."""

    def __init__(self, area, z_max, device):
        # height_map.build와 같은 벽 여유 3 mm, 같은 칸 중심을 쓴다. 벽 옆을 복제하지 않는다.
        size = np.array([area.length, area.width])
        if not np.isfinite([*size, *area.center, area.yaw, z_max]).all() or z_max <= 0:
            raise ValueError("구역 또는 높이 한도 오류")
        shape = ((size - 6) // CELL).astype(int)
        start = np.ceil((size / CELL - shape - 1) / 2).astype(int)
        if np.any(shape <= 0) or np.any(start + shape > SHAPE):
            raise ValueError("이동 지도 크기 오류")
        self.inner = tuple(slice(i, i + n) for i, n in zip(start, shape))
        self.local = np.eye(4)
        self.local[:3, :3] = Rotation.from_euler("z", -area.yaw, degrees=True).as_matrix()
        self.local[:2, 3] = shape * CELL / 2 - self.local[:2, :2] @ area.center
        self.device, self.z_max = device, z_max
        self.stamp = -np.inf
        self.z = np.full(SHAPE, np.nan, dtype=np.float32)
        self.seen = np.full(SHAPE, -np.inf)

    def update(self, points, T_base_cloud, stamp):
        """깊이 카메라 점 (N×3 mm), 촬영 시각의 변환, 시각(초) → (부분 지도 mm, 관측 마스크)."""
        import torch                         # ROS에서 pose_at만 쓰면 PyTorch가 필요 없다

        T = np.asarray(T_base_cloud, float)
        if T.shape != (4, 4) or not np.isfinite(T).all() or not np.allclose(T[3], [0, 0, 0, 1]):
            raise ValueError("카메라 변환 오류")
        R = T[:3, :3]
        if not np.allclose(R.T @ R, np.eye(3), atol=1e-5) or np.linalg.det(R) <= 0:
            raise ValueError("카메라 회전 오류")
        if not np.isfinite(stamp) or stamp <= self.stamp:
            raise ValueError("촬영 시각 오류")
        points = np.ascontiguousarray(points, dtype=np.float32)
        if points.ndim != 2 or points.shape[1] != 3:
            raise ValueError("점 배열 크기 오류")
        x = torch.as_tensor(points, device=self.device)
        local = torch.as_tensor(self.local @ T, dtype=x.dtype, device=self.device)
        u, v, h = (x @ local[:3, :3].T + local[:3, 3]).T
        nx, ny = self.z[self.inner].shape
        inside = (x[:, 2] > 0) & torch.isfinite(h) & (u >= 0) & (v >= 0) & (u < nx * CELL) & (v < ny * CELL)
        k = (u[inside] / CELL).long() * ny + (v[inside] / CELL).long()
        h = h[inside]
        hidden = (x[inside, 2] <= MIN_DEPTH) | (h > self.z_max) | (h < 0)
        blocked = torch.bincount(k[hidden], minlength=nx * ny) > 0
        k, h = k[~hidden], h[~hidden]
        # 높이순 정렬 후 같은 칸끼리 모으면 짝수 개일 때도 가운데 두 점을 찾을 수 있다.
        order = h.argsort()
        ordered = h[order[k[order].argsort(stable=True)]]
        count = torch.bincount(k, minlength=nx * ny)
        ok = (count >= 3) & ~blocked
        end, n = count.cumsum(0)[ok], count[ok]
        frame = h.new_full((nx * ny,), torch.nan)
        frame[ok] = (ordered[end - 1 - (n - 1) // 2] + ordered[end - 1 - n // 2]) / 2
        frame = frame.reshape(nx, ny).cpu().numpy()
        blocked = blocked.reshape(nx, ny).cpu().numpy()
        newest = np.isfinite(frame)
        self.seen[self.inner][blocked] = -np.inf
        self.seen[self.inner][newest] = stamp
        self.z[self.inner][newest] = frame[newest]
        self.z[stamp - self.seen > TTL] = np.nan
        self.stamp = stamp
        return self.z.copy(), np.isfinite(self.z)
