"""포인트클라우드(인도 좌표 u, v 와 BASE 높이, mm) -> 인도 바닥 높이 지도 (ROS 의존 없음).

높이는 실제 BASE 높이다. 1차 기록의 TCP Z 가 아니며 로봇 명령으로 바로 쓰지 않는다.
"""
from dataclasses import dataclass, replace

import numpy as np
from scipy.ndimage import distance_transform_edt, label
from scipy.spatial.transform import Rotation

OK, MISSING, OCCLUDED = 0, 1, 2
GHOST_Z, GHOST_MM2 = 150.0, 100.0        # 허깨비 점: 모두 이보다 높고, 이보다 좁고, 지도 가장자리에 안 닿은 덩어리 (12-29 실제: 위쪽 인도 자갈 위 250 mm 에 56 mm2)


def posx_to_matrix(p):
    """두산 posx (X, Y, Z, ZYZ 각도) -> 4x4."""
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler("ZYZ", p[3:6], degrees=True).as_matrix()
    T[:3, 3] = p[:3]
    return T


def transform(points, T):
    return points @ T[:3, :3].T + T[:3, 3]


@dataclass
class HeightMap:
    z: np.ndarray            # [u 칸, v 칸] 높이 mm, 모르는 칸은 nan
    state: np.ndarray        # OK / MISSING / OCCLUDED
    area: tuple
    cell: float
    min_known: float

    @property
    def known(self):
        return float((self.state == OK).mean())

    @property
    def valid(self):
        return self.known >= self.min_known

    @property
    def u(self):
        return self.area[0] + (np.arange(self.z.shape[0]) + 0.5) * self.cell

    @property
    def v(self):
        return self.area[2] + (np.arange(self.z.shape[1]) + 0.5) * self.cell


def build(points, length, width, margin=3.0, cell=2.0, z_max=45.0, min_points=3, max_high=0.2, min_known=0.8):
    """z_max 보다 높은 점이 max_high 넘게 섞인 칸은 가림, 점이 min_points 미만이면 결측.

    벽에서 margin 이상 안쪽을 온전한 칸으로만 나눈다. 남는 폭은 양쪽 벽에 고르게 둔다.
    """
    nx, ny = int((length - 2 * margin) // cell), int((width - 2 * margin) // cell)
    x0, y0 = (length - nx * cell) / 2, (width - ny * cell) / 2
    area = x0, x1, y0, y1 = x0, x0 + nx * cell, y0, y0 + ny * cell
    p = points[np.isfinite(points).all(axis=1)]
    p = p[(p[:, 0] >= x0) & (p[:, 0] < x1) & (p[:, 1] >= y0) & (p[:, 1] < y1)]
    k = ((p[:, 0] - x0) // cell).astype(int) * ny + ((p[:, 1] - y0) // cell).astype(int)
    high = p[:, 2] > z_max
    total = np.bincount(k, minlength=nx * ny)
    n_high = np.bincount(k[high], minlength=nx * ny)
    ghost = ghosts(k[high], p[high, 2], nx, ny, cell)
    if ghost.any():                                  # 카메라가 잘못 잰 점은 없던 것으로 하고, 그 칸은 나머지 점으로 잰다
        drop = high & ghost[k]
        k, p, high = k[~drop], p[~drop], high[~drop]
        total, n_high = np.bincount(k, minlength=nx * ny), np.bincount(k[high], minlength=nx * ny)

    k, z = k[~high], p[~high, 2]
    order = np.lexsort((z, k))                        # 칸별로 모으고 높이순 -> 중앙값을 한 번에
    k, z = k[order], z[order]
    n = np.bincount(k, minlength=nx * ny)
    start = np.cumsum(n) - n
    occluded = n_high > max_high * np.maximum(total, 1)
    ok = (n >= min_points) & ~occluded
    out = np.full(nx * ny, np.nan)
    out[ok] = (z[start[ok] + (n[ok] - 1) // 2] + z[start[ok] + n[ok] // 2]) / 2
    state = np.where(ok, OK, np.where(occluded, OCCLUDED, MISSING))
    return HeightMap(out.reshape(nx, ny), state.reshape(nx, ny), area, cell, min_known)


def ghosts(k, z, nx, ny, cell):
    """높은 점 (칸 번호 k, 높이 z) 가운데 허공에 작게 따로 뜬 덩어리의 칸. 손이나 줄은 넓거나 가장자리까지 이어져 있어 남는다."""
    low = np.full(nx * ny, np.inf)
    np.minimum.at(low, k, z)
    low, out = low.reshape(nx, ny), np.zeros((nx, ny), bool)
    spots, n = label(np.isfinite(low), np.ones((3, 3)))
    for i in range(1, n + 1):
        m = spots == i
        edge = m[0].any() or m[-1].any() or m[:, 0].any() or m[:, -1].any()
        out |= m & (not edge and m.sum() * cell ** 2 <= GHOST_MM2 and low[m].min() > GHOST_Z)
    return out.ravel()


def small(mask, cell):
    """mask 가운데 GHOST_MM2 이하로 작은 덩어리만."""
    spots, n = label(mask, np.ones((3, 3)))
    size = np.bincount(spots.ravel(), minlength=n + 1) * cell ** 2
    return mask & (size[spots] <= GHOST_MM2)


def under(hm, area, rects, more=2.0):
    """BASE 네모 (피할 블록) 들이 둘레 more mm 까지 덮는 칸."""
    U, V = np.meshgrid(hm.u, hm.v, indexing="ij")
    p, m = area.to_base(np.stack([U, V], -1).reshape(-1, 2)), np.zeros(U.size, bool)
    for r in rects:
        q = r.to_local(np.column_stack([p[:, :2], np.zeros(len(p))]))
        m |= (q[:, 0] > -more) & (q[:, 0] < r.length + more) & (q[:, 1] > -more) & (q[:, 1] < r.width + more)
    return m.reshape(U.shape)


def plan_grid(hm, shape, cell, skip=None):
    """쓸기 계획에 넘길 인도 전체 지도. 모르는 곳이 있으면 ValueError.

    한 칸짜리 빈 곳만 둘레 칸의 중앙값으로 메우고, 재지 않은 벽 옆은 가장 가까운 칸의 값을 쓴다.
    skip: 피할 블록이 덮은 칸. 블록 사이 틈은 못 재는 칸이 늘 있어 (12-29 저장 사진 14장 모두) 가까운 칸의 값으로 둔다.
    블록 위에 작게 뜬 허깨비 점(실제 사진에서 4~40 mm²)도 같다. 손처럼 넓게 가린 곳은 그대로 거절.
    """
    if not hm.valid:
        raise ValueError(f"높이 지도 무효: 확인된 칸 {hm.known:.0%}")
    z = hm.z.copy()
    if skip is not None and (lost := skip & ((hm.state == MISSING) | small(hm.state == OCCLUDED, hm.cell))).any():
        near = distance_transform_edt(~np.isfinite(hm.z), return_distances=False, return_indices=True)
        z[lost] = hm.z[tuple(near)][lost]
        hm = replace(hm, z=z.copy(), state=np.where(lost, OK, hm.state))
    pad = np.pad(hm.z, 1, constant_values=np.nan)
    for i, j in np.argwhere(~np.isfinite(hm.z)):
        near = pad[i:i + 3, j:j + 3]
        near = near[np.isfinite(near)]
        if hm.state[i, j] == OCCLUDED or len(near) < 5:
            raise ValueError(f"재측정 필요: u {hm.u[i]:.0f}, v {hm.v[j]:.0f} mm 부근")
        z[i, j] = np.median(near)
    i, j = (np.clip(np.floor(((np.arange(n) + 0.5) * cell - lo) / hm.cell).astype(int), 0, m - 1)
            for n, lo, m in zip(shape, (hm.area[0], hm.area[2]), z.shape))
    return z[np.ix_(i, j)]


def bed_shift(wide, pad, length, width):
    """찍은 벽이 구역의 네모에서 옮겨진 양 mm (u, 로봇 쪽 절반의 v, 먼 쪽 절반의 v). 벽 옆 자갈이 높아 알 수 없으면 nan. wide 는 bed_faces 와 같다."""
    f = bed_faces(wide, pad, length, width)
    return (f[:, 0] - f[:, 1]) / 2


def bed_faces(wide, pad, length, width):
    """찍은 벽이 구역의 네모보다 안쪽에 있는 양 mm [[u=0 벽, u 끝 벽], 로봇 쪽 절반의 [v=0 벽, v 끝 벽], 먼 쪽 절반의 [v=0 벽, v 끝 벽]]. 알 수 없으면 nan.

    wide: 구역 둘레 pad mm 까지 넣어 margin=0 으로 build 한 지도. 벽은 바깥 6~12 mm, 자갈은 안쪽 9~15 mm 높이로 본다.
    """
    u, v, t = wide.u - pad, wide.v - pad, np.arange(-12, 15.1, 1.5)

    def face(z, s):                                                    # z[줄, 칸]. 벽과 자갈 높이의 가운데를 지나는 자리
        i = np.argsort(s)
        i = i[(s[i] > -13) & (s[i] < 16)]
        z = z[np.isfinite(z[:, i]).mean(1) > 0.8][:, i]                # 점이 없는 칸이 조금 섞인 줄은 이웃 칸으로 잇는다
        h = np.array([np.interp(t, s[i][np.isfinite(r)], r[np.isfinite(r)]) for r in z]).reshape(-1, len(t))
        wall, low = np.median(h[:, :5], 1), np.median(h[:, -5:], 1)
        h, half = h[wall - low >= 4], ((wall + low) / 2)[wall - low >= 4]
        k = np.argmax(h < half[:, None], 1)
        h, half, k = h[k > 0], half[k > 0], k[k > 0]
        if len(h) < 10:
            return np.nan
        a, b = h[np.arange(len(h)), k - 1], h[np.arange(len(h)), k]
        return np.median(t[k - 1] + 1.5 * (a - half) / (a - b))

    inner = (v > 10) & (v < width - 10)
    out = [[face(wide.z[:, inner].T, u), face(wide.z[:, inner].T, length - u)]]
    for part in ((u > 10) & (u < length / 2), (u > length / 2) & (u < length - 10)):
        out.append([face(wide.z[part], v), face(wide.z[part], width - v)])
    return np.array(out)
