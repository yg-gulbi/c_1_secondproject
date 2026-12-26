"""시험용 색·깊이 영상. 깊이에는 손잡이 외곽, 색에는 둥근 모서리 안쪽에 보이는 윗면의 경계를 그린다."""
import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from paving_flatten import grasp
from paving_flatten.height_map import posx_to_matrix

K = np.array([[909.516, 0, 654.053], [0, 908.819, 367.821], [0, 0, 1]])
SLIP = 9                                                                        # 깊이를 색에 맞춘 영상이 아래로 밀려 있는 화소. 실제 영상에서 약 4 mm 다르다
WOOD = 8.0                                                                      # 나무판 높이 (로봇 높이)


def boxes(pick, move, scraper=True, roller=True, *, color=False):
    """(가운데 BASE xyz, 회전, 크기의 절반, 윗면 밝기). move: 실제로 옮겨지고 돌아간 양 (BASE mm, mm, 도)."""
    R = Rotation.from_euler("z", move[2], degrees=True).as_matrix() @ posx_to_matrix(pick)[:3, :3]
    at = np.array([*(np.array(pick[:2]) + move[:2]), pick[2]])
    out = []

    def add(x, y, low, high, half, shade, R=R, at=at):                          # low, high: 날끝에서의 높이. 공구 z 는 아래로
        out.append((at + R @ [x, y, 47.3 - (low + high) / 2], R, np.array([*half, (high - low) / 2]), shade))
    add(0, 0, -8, 27.5, (47, 28), 50)
    if scraper:
        # 치수는 검출기와 독립적으로 둔다. 깊이는 V5 도면, 색은 12월 26일 근접 사진 20장의 실측값이다.
        half = (22.93 / 2, 29.02 / 2) if color else (11.8, 15)
        add(0, 0, 27.5, 69, half, 58)
    if roller:
        R0 = posx_to_matrix(pick)[:3, :3]
        place = np.array([508.2, -201.0, pick[2]])
        add(0, 0, -8, 105, (11.8, 15), 62, R0, place)
        add(0, 0, -8, 60, (24, 32), 90, R0, place)
    return out


def ray(v, u, T):
    v, u = np.broadcast_arrays(v, u)
    d = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(np.shape(u))], -1)
    return d @ T[:3, :3].T


def trace(d, o, things):
    """광선마다 (카메라 z 거리, 밝기)."""
    far = (WOOD - o[2]) / d[..., 2]
    p = o + far[..., None] * d
    shade = 165 + 12 * np.sin(p[..., 0] / 9) * np.sin(p[..., 1] / 31)             # 밝은 나무
    for c, R, half, light in things:
        a, b = (o - c) @ R, d @ R
        with np.errstate(divide="ignore", invalid="ignore"):
            t = np.stack([(-half - a) / b, (half - a) / b])
        near, out = t.min(0), t.max(0).min(-1)
        side, enter = near.argmax(-1), near.max(-1)
        hit = (enter < out) & (enter < far)
        far = np.where(hit, enter, far)
        shade = np.where(hit, np.take(light * np.array([0.72, 0.85, 1.0]), side), shade)     # 옆면은 윗면보다 어둡다
    return far, shade


def draw(pick, move, T, high=0.0, seed=0, frames=1, what={}):
    """반환 (색 영상들, 깊이 영상들). T: 실제 카메라 자세 4x4 (로봇 높이). high: 깊이 카메라가 높게 재는 양."""
    rng, things = np.random.default_rng(seed), boxes(pick, move, **what)
    v, u = np.indices((720, 1280))
    z, shade = trace(ray(v, u, T), T[:3, 3], things)
    c = grasp.seen((pick[0] + move[0], pick[1] + move[1], 0), pick[2] + 21.7, np.zeros((1, 2)), pick, K, T)[0]
    x0, y0 = np.clip(np.round(c).astype(int) - 90, 0, (1280, 720))
    x1, y1 = np.clip(np.round(c).astype(int) + 90, 0, (1280, 720))
    if x1 - x0 > 2 and y1 - y0 > 2:                                              # 손잡이 둘레는 한 화소를 25개로 나눠 경계를 정확하게 둔다
        s = (np.arange(5) + 0.5) / 5 - 0.5
        color_boxes = boxes(pick, move, color=True, **what)
        fine = trace(ray(np.add.outer(np.arange(y0, y1), s).ravel()[:, None], np.add.outer(np.arange(x0, x1), s).ravel()[None], T), T[:3, 3], color_boxes)[1]
        shade[y0:y1, x0:x1] = fine.reshape(y1 - y0, 5, x1 - x0, 5).mean((1, 3))
    shade = cv2.GaussianBlur(shade.astype(np.float32), (0, 0), 0.9)
    flat = cv2.GaussianBlur(z.astype(np.float32), (0, 0), 3.0)                   # 깊이는 가장자리가 둥글게 뭉개진다
    images, depths = [], []
    for _ in range(frames):
        images.append(np.clip(shade[..., None] + rng.normal(0, 2.0, (720, 1280, 3)), 0, 255).astype(np.uint8))
        wave = cv2.resize(rng.normal(0, 1.5, (45, 80)).astype(np.float32), (1280, 720), interpolation=cv2.INTER_CUBIC)      # 이웃한 화소가 함께 흔들린다
        d = np.round(flat - high + wave + rng.normal(0, 0.5, flat.shape)).astype(np.uint16)
        d[rng.random(d.shape) < 0.02] = 0
        depths.append(np.roll(d, SLIP, 0))
    return images, depths
