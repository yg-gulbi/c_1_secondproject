"""요청한 영역을 높이 지도의 칸으로 바꾸고, 목표 높이와 비교해 판정한다 (mm, 도, mL, ROS 의존 없음). docs/parts/flatten/design-v2.md

지도 좌표 (u, v) 는 연석 안쪽 네모에 맞춘다. 연석이 없는 곳이면 영역에 맞추고 둘레 AROUND 까지 넣는다 (field).
"""
import json
from dataclasses import dataclass, replace

import numpy as np
from scipy import ndimage

from . import sand_sim as sim
from .planner import LIMIT
from .site import Area

DEPTHS = (0.0, 20.0)                                                   # d: 연석 윗면에서 목표 자갈면까지 (mm). 받을 수 있는 범위. 주지 않으면 영역의 평균 높이로 고른다 (goal)
N, RIM = 12, 3                                                         # 받을 수 있는 가장 좁은 영역 24 mm (블록 폭), 연석·블록 옆 띠 6 mm (칸)
JUDGE = 4                                                              # 판정하고 쓸기를 고르는 네모 8 mm (칸, 2026-12-31 사용자 결정, 전 24 mm)
EASY = 0.5                                                             # 연석·블록 옆 6 mm 띠는 네모보다 이만큼 (mm) 느슨하게 본다: 네모 3.0, 띠 3.5 (2026-12-31 사용자 결정). 날이 벽에서 2.5 mm 떨어져 지나 거기 자갈은 덜 밀린다
AROUND = 80.0                                                          # 영역 밖에서 자갈을 가져오거나 내보내는 거리 (mm)
BAND, CORNER = (1.0, 14.0), 12.0                                       # 연석 윗면으로 보는 띠 (안쪽 면에서 바깥으로 mm)와 빼는 모서리
LENGTH, WIDTH = 0.0, 90.0                                              # 날 각도. 0 이면 길이 방향, 90 이면 폭 방향으로 민다
ML = sim.CELL ** 2 / 1000                                              # 한 칸에서 높이 1 mm 의 부피 (mL)


@dataclass(frozen=True)
class Robot:
    """로봇과 도구의 값. 로봇이 바뀌면 config/robot.json 만 고친다. 근거는 design-v2.md 의 입력."""
    near: float = 375.0                                                # 로봇 베이스에서 날 가운데까지 갈 수 있는 거리
    far: float = 696.0
    angles: tuple = (-180.0, 180.0)                                    # 갈 수 있는 방향 (BASE X 에서 반시계)
    moves: bool = False                                                # 영역의 길이 방향으로 옮겨 다니며 일하는 로봇인지
    blade: float = 75.0
    thick: float = 5.0
    clear: float = 1.5                                                 # 날과 연석·블록 사이
    push: float = 10.0                                                 # 한 번에 미는 양 (mL). 실제 로봇이 쓰는 한도 (choose.GENTLE) 와 같다
    low: float = 17.0                                                  # 날끝의 가장 낮은 높이 (카메라 높이)
    finish: float = 0.5                                                # 마무리 정확도. 임시값, 실제 로봇에서 잰 뒤 바꾼다

    def reaches(self, xy):
        """BASE (x, y) 가 작업 범위 안인지."""
        x, y = np.moveaxis(np.asarray(xy, float), -1, 0)
        r, (a, b) = np.hypot(x, y), self.angles
        return (r >= self.near) & (r <= self.far) & ((np.degrees(np.arctan2(y, x)) - a) % 360 <= b - a)

    def params(self, **more):
        return replace(sim.Params(blade=self.blade, half_thick=self.thick / 2, clear=self.clear), **more)


def robot(path):
    """설정 파일 → Robot. 모르는 이름이 있으면 ValueError. note 는 설명."""
    with open(path) as f:
        d = {k: tuple(v) if isinstance(v, list) else v for k, v in json.load(f).items() if k != "note"}
    try:
        return Robot(**d)
    except TypeError as e:
        raise ValueError(f"로봇 설정의 이름이 틀림: {e}") from None


def request(d):
    """HMI 요청 → (영역, 제외할 블록들, d 또는 None). 네모는 BASE 의 Area. 맞지 않으면 ValueError."""
    def rect(r):
        try:
            a = Area(float(r["length"]), float(r["width"]), tuple(float(x) for x in r["center"]), float(r.get("yaw", 0.0)))
        except (KeyError, TypeError, ValueError) as e:
            raise ValueError(f"네모를 읽지 못함 (center, length, width, yaw 가 있어야 함): {r} ({e!r})") from None
        if len(a.center) != 2 or not np.isfinite([a.length, a.width, a.yaw, *a.center]).all() or min(a.length, a.width) <= 0:
            raise ValueError(f"네모의 값이 틀림: {r}")
        return a
    if "region" not in d:
        raise ValueError("요청에 영역(region)이 없음")
    area, depth = rect(d["region"]), None if d.get("d") is None else float(d["d"])
    if min(area.length, area.width) < N * sim.CELL:
        raise ValueError(f"영역이 {N * sim.CELL:.0f} mm 보다 좁음: {area.length:.0f} x {area.width:.0f} mm")
    if depth is not None and not DEPTHS[0] <= depth <= DEPTHS[1]:
        raise ValueError(f"d {depth:g} mm 가 {DEPTHS[0]:.0f}~{DEPTHS[1]:.0f} mm 밖")
    return area, [rect(r) for r in d.get("exclude") or []], depth


def curb_top(points, area):
    """연석 윗면의 높이. points: 인도 좌표 (u, v, 높이) 의 원본 점들. 잴 수 없으면 ValueError."""
    u, v, h = np.asarray(points, float).T
    lo, hi = BAND
    band = lambda x, size, y, long: ((-x >= lo) & (-x <= hi) | (x - size >= lo) & (x - size <= hi)) & (y >= CORNER) & (y <= long - CORNER)
    k = (band(u, area.length, v, area.width) | band(v, area.width, u, area.length)) & np.isfinite(h)
    if k.sum() < 100:
        raise ValueError(f"연석 윗면의 점이 {k.sum()}개뿐임")
    return float(np.median(h[k]))


def local(rect, area):
    """BASE 네모 → 지도 좌표의 (u, v, 길이 절반, 폭 절반, 각도)."""
    return (*area.to_local(np.array([[*rect.center, 0.0]]))[0, :2], rect.length / 2, rect.width / 2, rect.yaw - area.yaw)


def grid(shape):
    return np.meshgrid(*((np.arange(n) + 0.5) * sim.CELL for n in shape), indexing="ij")


def inside(rect, shape):
    """칸의 가운데가 네모 (local) 안에 있는지."""
    U, V = grid(shape)
    u, v, a, b, yaw = rect
    c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    return (np.abs((U - u) * c + (V - v) * s) <= a) & (np.abs((V - v) * c - (U - u) * s) <= b)


def apart(u, v, half_u, half_v, rect):
    """지도에 나란한 네모(가운데 u, v, 절반 크기)와 돌린 네모 사이의 거리의 아래쪽 한계. 음수면 겹친다 (분리축)."""
    x, y, a, b, yaw = rect
    c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    du, dv, C, S = u - x, v - y, abs(c), abs(s)
    return np.max([np.abs(du) - half_u - a * C - b * S, np.abs(dv) - half_v - a * S - b * C,
                   np.abs(du * c + dv * s) - a - half_u * C - half_v * S, np.abs(dv * c - du * s) - b - half_u * S - half_v * C], 0)


def covered(blocks, shape):
    """블록이 조금이라도 덮은 칸."""
    m = np.zeros(shape, bool)
    for r in blocks:
        m |= apart(*grid(shape), sim.CELL / 2, sim.CELL / 2, r) < -1e-6
    return m


def boxes(z, a, b):
    """a x b 칸 네모마다의 합 [..., 자리]. 네모가 모두 안에 들어가는 자리만."""
    c = np.pad(z, [(0, 0)] * (z.ndim - 2) + [(1, 0), (1, 0)]).cumsum(-2).cumsum(-1)
    return c[..., a:, b:] - c[..., :-a, b:] - c[..., a:, :-b] + c[..., :-a, :-b]


@dataclass
class Task:
    """쓸 칸과 목표 높이."""
    area: Area                                                         # 지도의 네모 (BASE)
    robot: Robot
    target: float                                                      # 목표 높이
    region: np.ndarray                                                 # 고를 칸. 닿지 않는 곳은 뺐다
    lost: np.ndarray                                                   # 영역이지만 날이 덮을 수 없는 칸
    ground: np.ndarray                                                 # 자갈이 있는 칸 (블록이 덮지 않은 칸)
    blocks: list                                                       # 블록 (local)
    lanes: tuple                                                       # 길이 방향, 폭 방향으로 미는 날이 덮을 수 있는 칸
    curbs: tuple = (True,) * 4                                         # 지도의 네 변 (u=0, u 끝, v=0, v 끝) 이 연석인지. 아니면 자갈이 이어진다
    done: tuple = None                                                 # 끝난 구역 (시작, 끝) 길이 방향 mm. 이 안에서 끝나는 쓸기는 하지 않는다
    room: tuple = None                                                 # 옮겨 다니는 로봇이 지금 자리에서 닿는 길이 (시작, 끝) mm
    size: int = JUDGE                                                  # 재는 네모 한 변 (칸). 판정은 늘 8 mm 이고, route.plan 이 고를 쓸기가 없을 때만 24 mm 로 바꿔 고른다

    def __post_init__(self):
        g = np.pad(self.ground, 1)                                     # 둘레 한 칸: 연석이면 막힘
        g[0], g[-1], g[:, 0], g[:, -1] = (not k for k in self.curbs)
        free = ndimage.binary_erosion(g, np.ones((3, 3)), border_value=1)                   # 날이 닿지 않는 연석·블록 옆 한 칸을 뺀 곳
        self.todo = self.region & free[1:-1, 1:-1]
        self.full = boxes(self.todo, self.size, self.size) == self.size ** 2       # 판정하는 네모 (8 mm)
        self.side = []                                                 # 그 한 칸에 붙은 6 x 8 mm 띠 (길이 쪽 끝, 폭 쪽 끝)
        for r, w in ((self.todo, ~free), (self.todo.T, ~free.T)):
            wall = boxes(w[:, 1:-1], 1, self.size) == self.size                # [i] 는 지도의 i - 1 번째 줄
            self.side.append((boxes(r, RIM, self.size) == RIM * self.size) & (wall[:-RIM - 1] | wall[RIM + 1:]))
        self.side[1] = self.side[1].T

    def part(self, mask, **more):
        """이 가운데 mask 칸만 고르는 일."""
        return replace(self, region=self.region & mask, **more)

    def near(self):
        """영역 밖에서 자갈을 주고받을 수 있는 칸."""
        return self.ground & ~self.region & (self.lanes[0] | self.lanes[1]) & (ndimage.distance_transform_edt(~self.region) * sim.CELL <= AROUND)

    def means(self, z):
        """판정하는 자리마다의 평균 높이 - 목표. (8 mm 네모, 길이 쪽 띠, 폭 쪽 띠) 이고 판정하지 않는 자리는 0."""
        return [np.where(ok, boxes(z - self.target, a, b) / (a * b), 0.0) for ok, a, b in ((self.full, self.size, self.size), (self.side[0], RIM, self.size), (self.side[1], self.size, RIM))]

    def worst(self, z):
        """목표에서 가장 많이 벗어난 양 [...]."""
        return np.max([np.abs(m).max((-2, -1), initial=0) for m in self.means(z)], 0)

    def flat(self, z, tol=LIMIT):
        """8 mm 네모는 tol, 연석·블록 옆 띠는 tol + EASY 안인지."""
        return all(float(np.abs(m).max(initial=0)) <= t for m, t in zip(self.means(z), (tol, tol + EASY, tol + EASY)))

    def judge(self, z, tol=LIMIT):
        """판정 결과. spots: 불합격 덩어리 (BASE x, y, 가장 크게 벗어난 양, 넓이), fill_mL 과 remove_mL: 불합격 자리의 칸들이 허용 범위를 벗어난 양 (팀 노션 03-4)."""
        worst, bad, fail = np.zeros(z.shape), np.zeros(z.shape, bool), np.zeros(z.shape, bool)
        for m, (a, b), t in zip(self.means(z), ((self.size, self.size), (RIM, self.size), (self.size, RIM)), (tol, tol + EASY, tol + EASY)):
            over = np.abs(m) > t
            i, j = np.nonzero(over)
            fail |= boxes(np.pad(over.astype(float), ((a - 1,) * 2, (b - 1,) * 2)), a, b) > 0.5
            for x, y, d in zip(i + a // 2, j + b // 2, m[i, j]):
                bad[x, y] = True
                worst[x, y] = d if abs(d) > abs(worst[x, y]) else worst[x, y]
        name, n = ndimage.label(ndimage.binary_dilation(bad, np.ones((3, 3)), 2))
        U, V = grid(z.shape)
        spots = []
        for k in (bad & (name == i + 1) for i in range(n)):
            x, y = self.area.to_base([U[k].mean(), V[k].mean()])
            spots.append(dict(x=round(float(x), 1), y=round(float(y), 1), dz=round(float(worst[k][np.abs(worst[k]).argmax()]), 2), area_mm2=int(k.sum() * sim.CELL ** 2)))
        fail = ndimage.binary_dilation(fail, np.ones((3, 3))) & self.region             # 판정에서 뺀 연석 옆 한 칸까지
        volume = lambda e: round(float(np.maximum(e, 0)[fail].sum() * ML), 2)
        w = self.means(z)
        top = max((m.flat[np.abs(m).argmax()] for m in w if m.size), key=abs, default=0.0)
        return dict(flat=self.flat(z, tol), worst_mm=round(float(top), 2), spots=sorted(spots, key=lambda s: -abs(s["dz"])), fill_mL=volume(self.target - tol - z), remove_mL=volume(z - self.target - tol),
                    lost_mm2=int(self.lost.sum() * sim.CELL ** 2), judged_mm2=int(self.region.sum() * sim.CELL ** 2))


def covers(ground, area, robot, way):
    """way 방향으로 미는 날이 덮을 수 있는 칸. 날 둘레가 clear 만큼 비고, 날 가운데가 작업 범위 안인 자리를 모두 모은다."""
    size = [int(np.ceil((x + 2 * robot.clear) / sim.CELL - 1e-9)) for x in (robot.thick, robot.blade)]
    size = size if way == LENGTH else size[::-1]
    fit = ndimage.binary_erosion(ground, np.ones(size))
    if not robot.moves:                                                # 옮겨 다니는 로봇은 자리마다 따로 본다 (flow.zones)
        u, v = ((np.arange(n) - k // 2 + k / 2) * sim.CELL for n, k in zip(ground.shape, size))
        fit &= robot.reaches(area.to_base(np.stack(np.meshgrid(u, v, indexing="ij"), -1)))
    return ndimage.binary_dilation(fit, np.ones(size))


def field(region):
    """연석이 없는 곳의 지도 네모: 영역과 둘레 AROUND."""
    return replace(region, length=region.length + 2 * AROUND, width=region.width + 2 * AROUND)


def task(area, region, blocks=(), target=0.0, robot=Robot(), curbs=(True,) * 4):
    """지도의 네모와 요청 → Task. 쓸 곳이 없으면 ValueError."""
    shape = int(area.length // sim.CELL), int(area.width // sim.CELL)
    blocks = [local(b, area) for b in blocks]
    ground = ~covered(blocks, shape)
    want = inside(local(region, area), shape)
    if not want.any():
        raise ValueError("영역이 인도 밖")
    if not (want & ground).any():
        raise ValueError("제외할 블록이 영역을 모두 덮음")
    lanes = tuple(covers(ground, area, robot, way) for way in (LENGTH, WIDTH))
    want, reach = want & ground, lanes[0] | lanes[1]
    gap = ground & ~want & ~ndimage.binary_opening(ground & ~want, np.ones((N, N)))    # 영역 옆의, 24 mm 네모가 들어가지 않는 좁은 틈은 영역에 넣는다
    gap &= ndimage.distance_transform_edt(~want) <= N
    t = Task(area, robot, target, (want | gap) & reach, want & ~reach, ground, blocks, lanes, curbs)
    if not t.full.any():
        raise ValueError("날이 들어가 판정할 수 있는 자리가 영역에 없음 (작업 범위 밖이거나 블록 사이가 좁음)")
    return t


def goal(task, z, top, depth=None):
    """목표 높이. depth 를 주면 연석 윗면 top - depth, 주지 않으면 지금 지도에서 고를 칸의 평균. 처음 찍은 지도에서 한 번만 정한다."""
    return float(z[task.region].mean()) if depth is None else float(top - depth)
