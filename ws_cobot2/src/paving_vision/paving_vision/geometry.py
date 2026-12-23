"""픽셀·깊이 -> 로봇 BASE 좌표 (mm, deg)."""
import cv2
import numpy as np
from scipy.spatial.transform import Rotation


def posx_to_matrix(p):
    """두산 posx (X, Y, Z, ZYZ 오일러각) -> 4x4."""
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler("ZYZ", p[3:6], degrees=True).as_matrix()
    T[:3, 3] = p[:3]
    return T


def deproject(uv, z, K):
    return np.array([(uv[0] - K[0, 2]) * z / K[0, 0], (uv[1] - K[1, 2]) * z / K[1, 1], z])


def on_plane(uv, K, T, plane_z):
    """픽셀 시선이 BASE 의 수평면 Z=plane_z 와 만나는 점."""
    d = T[:3, :3] @ deproject(uv, 1.0, K)
    return T[:3, 3] + d * (plane_z - T[2, 3]) / d[2]


def locate(det, depth, K, T):
    """블록 하나의 윗면 중심·각도·크기. 윗면 깊이가 부족하면 None. T = BASE->카메라."""
    mask = np.zeros(depth.shape, np.uint8)
    shrunk = det.center + (det.box - det.center) * 0.6
    cv2.fillConvexPoly(mask, shrunk.astype(int), 1)
    v, u = np.nonzero(mask)
    z = depth[v, u].astype(float)
    ok = z > 0
    if ok.sum() < 0.5 * len(z) or not ok.any():
        return None
    u, v, z = u[ok], v[ok], z[ok]
    cam = np.stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z])
    top_z = float(np.median((T[:3, :3] @ cam)[2] + T[2, 3]))

    c = on_plane(det.center, K, T, top_z)
    e1 = on_plane(det.center - det.half_axis, K, T, top_z)
    e2 = on_plane(det.center + det.half_axis, K, T, top_z)
    area = cv2.contourArea(np.float32([on_plane(p, K, T, top_z)[:2] for p in det.box]))
    length = float(np.linalg.norm(e2 - e1))
    return {"x": float(c[0]), "y": float(c[1]), "top_z": top_z,
            "angle": float(np.degrees(np.arctan2(e2[1] - e1[1], e2[0] - e1[0])) % 180),
            "length": length, "width": float(area / length), "defective": det.defective}


def merge_frames(frames, radius=15.0, min_ratio=0.6):
    """여러 프레임의 결과를 블록별로 묶어 중앙값을 낸다. 일부 프레임에만 나온 것은 버린다."""
    groups = []
    for blocks in frames:
        for b in blocks:
            for g in groups:
                if np.hypot(b["x"] - g[0]["x"], b["y"] - g[0]["y"]) < radius:
                    g.append(b)
                    break
            else:
                groups.append([b])
    out = []
    for g in groups:
        if len(g) < min_ratio * len(frames):
            continue
        m = {k: float(np.median([b[k] for b in g])) for k in ("x", "y", "top_z", "length", "width")}
        ref = g[0]["angle"]          # 0/180 도 경계에서 평균이 깨지지 않게 기준과의 차로 계산
        diff = [(b["angle"] - ref + 90) % 180 - 90 for b in g]
        m["angle"] = float((ref + np.median(diff)) % 180)
        m["spread_xy"] = float(max(np.hypot(b["x"] - m["x"], b["y"] - m["y"]) for b in g))
        m["defective"] = sum(b["defective"] for b in g) * 2 > len(g)
        m["frames"] = len(g)
        out.append(m)
    return sorted(out, key=lambda b: (b["x"], b["y"]))
