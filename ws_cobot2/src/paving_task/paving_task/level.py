"""놓을 칸의 땅이 솟았거나 파였는지 보고, 그 자리만 스크래퍼로 고를 쓸기를 정한다 (05-8, 2026-12-24 사용자). ROS 의존 없음.

높이 지도의 칸, 모래 계산, 로봇 자세 변환은 paving_flatten (영광) 것을 그대로 쓴다.
인도 좌표 u: 로봇 쪽 벽에서 길이 방향, v: -Y 쪽 벽에서 폭 방향 [mm]. 높이는 모두 카메라로 잰 값.
가로 블록 자리는 가로(길이 방향)로, 세로 블록 자리는 세로(폭 방향)로 쓴다. 세로 칸이 통째로 파이거나 솟으면 세로로는
옮겨 올 자갈이 길 위에 없으므로, 그때만 가로로 끌어온다.
"""
import math

import numpy as np
from paving_flatten import gripper, sand_sim as sim
from paving_flatten.site import Area
from scipy.ndimage import distance_transform_edt, uniform_filter

from . import plan as PL

HALF = {"V": (12.25, 37.5), "H": (37.5, 12.25)}         # 블록의 (u, v) 반 크기
OFF_MAX = 2.5           # 칸의 평균 높이가 설계보다 이만큼 넘게 높거나 낮으면 고름
TILT_MAX = 3.5          # 칸의 양 끝 높이가 이만큼 넘게 다르면 고름 (블록이 기욺)
HOLE_MAX = 2.5          # 칸 안에서 10 mm 크기로 이만큼 넘게 패인 자국도 메움 (12-24 사용자). 평범한 자갈은 대부분 2 안쪽, 손으로 판 곳은 4 안팎
CLEAR = 5.0             # 날과 벽 사이. 지도 폭 80 은 실제 안쪽 폭 77.8 보다 넓으므로 실제로는 약 4
BLOCK_CLEAR = 6.0       # 날과 놓인 블록 사이
DIG = 2.9               # 날이 제 높이보다 더 깊이 파는 양 (2026-12-24 실제 쓸기 4번)
LOWEST, HIGHEST = 19.0, 34.0            # 날 높이의 한계. 바닥 돌기 윗면이 16
PUSH_MAX = 15.0         # 한 번에 미는 자갈의 상한 [mL]
PICK = (573.37, -222.26, 55.83, 170.50, 179.01, 82.20)     # 받침에 꽂힌 스크래퍼를 쥐는 자세. 2026-12-24 오전 실제 쓸기 4번에서 읽은 값. 받침을 옮기면 다시 잴 것
HELD, HELD_TOL = 19.6, 2.0              # 스크래퍼를 쥔 손끝 폭
FORCE = 30.0            # 쓸거나 내려가다 힘이 이만큼 변하면 멈춤 [N]
CARRY = 182.0           # 스크래퍼를 들고 다니는 높이
TRIES = 3               # 쓸고 다시 재기를 이만큼 해도 안 되면 사람에게
BLADE_SIDE = (-1.2, -3.9)               # 쥔 날끝이 그리퍼 기준점에서 벗어난 양 (공구 x, y). 2026-12-24 오전에 사진으로 잼
N = np.array(sim.SHAPE) * sim.CELL


def area_of(bed):
    """놓을 자리 계산에 쓰는 인도(cells.bed) -> 쓸기 계산의 구역. 가운데를 맞춘다."""
    x = (bed["x"][0] + bed["x"][1]) / 2
    return Area(float(N[0]), float(N[1]), (x, bed["mid"][1] + (x - bed["mid"][0]) * math.tan(math.radians(PL.YAW))), PL.YAW)


def height_map(P, valid, area):
    """화소마다 BASE 좌표 P 에서 2 mm 칸의 높이 (중간값). 빈 칸은 가까운 칸 값. 너무 많이 비면 None."""
    q = area.to_local(P[valid].reshape(-1, 3))
    i, j = (np.floor(q[:, k] / sim.CELL).astype(int) for k in (0, 1))
    m = (i >= 0) & (i < sim.SHAPE[0]) & (j >= 0) & (j < sim.SHAPE[1])
    k, h = i[m] * sim.SHAPE[1] + j[m], q[m, 2]
    o = np.lexsort((h, k))
    k, h = k[o], h[o]
    n = np.bincount(k, minlength=sim.SHAPE[0] * sim.SHAPE[1])
    z = np.full(len(n), np.nan)
    first = np.cumsum(n) - n
    ok = n >= 2
    z[ok] = h[first[ok] + n[ok] // 2]
    z = z.reshape(sim.SHAPE)
    if np.isnan(z).mean() > 0.25:
        return None
    near = distance_transform_edt(np.isnan(z), return_distances=False, return_indices=True)
    return z[tuple(near)]


def spot(area, job):
    """그 칸 블록의 가운데 (u, v)."""
    return area.to_local(np.array([[job["fx"], job["fy"], 0.0]]))[0, :2]


def box(u0, u1, v0, v1):
    """그 네모 안에 가운데가 드는 칸."""
    u, v = ((np.arange(n) + 0.5) * sim.CELL for n in sim.SHAPE)
    return np.ix_((u > u0) & (u < u1), (v > v0) & (v < v1))


def cell_box(area, job, inset=6.0):
    """inset: 가장자리에서 빼는 폭. 벽·옆 블록과 만나는 곳은 깊이가 번져 5 mm 까지 높게 나옴."""
    (u, v), (a, b) = spot(area, job), HALF[job["dir"]]
    return box(u - a + inset, u + a - inset, v - b + inset, v + b - inset)


def check(z, area, job):
    """칸 하나의 땅: off 설계보다 높은 양, tilt 양 끝 높이 차이, hole 가장 깊은 작은 자국, bad 고치기 전에는 놓으면 안 되는지, dent 자국만 있는지."""
    h = z[cell_box(area, job)]
    ends = [abs(np.median(q[:max(len(q) // 3, 1)]) - np.median(q[-max(len(q) // 3, 1):])) for q in (h, h.T)]
    off, tilt = float(np.median(h)) - job["gravel"], float(max(ends))
    hole = float(np.median(h) - uniform_filter(z, 5, mode="nearest")[cell_box(area, job)].min())
    bad = abs(off) > OFF_MAX or tilt > TILT_MAX
    return {"off": off, "tilt": tilt, "hole": hole, "bad": bad, "dent": not bad and hole > HOLE_MAX}


def amount(z, area, jobs):
    """그 칸들을 설계 높이로 만들려면 더 넣어야 하는 자갈 [mL]. 음수면 걷어 낼 양."""
    return sum(float((j["gravel"] - z[cell_box(area, j, 0.0)]).sum()) for j in jobs) * sim.CELL ** 2 / 1000


def plan(z, area, jobs, front, rng, strokes=3):
    """그 칸 방향으로 먼저 계획하고, 모자라면 가로로 끌어오는 것까지 넣어 다시. 반환: ([쓸기(act 8개 값)], 예상 지도). 나아질 쓸기가 없으면 []."""
    def left(q):
        got = [check(q, area, j) for j in jobs]
        return sum(c["bad"] for c in got), sum(c["dent"] for c in got), max(abs(c["off"]) for c in got)
    acts, out = search(z, area, jobs, front, rng, strokes, jobs[0]["dir"])
    if jobs[0]["dir"] == "V" and sum(left(out)[:2]):
        more = search(z, area, jobs, front, rng, strokes, "VH")
        if left(more[1]) < left(out):
            acts, out = more
    return acts, out


def search(z, area, jobs, front, rng, strokes, way, n=600):
    """jobs: 이어서 놓을 같은 방향의 칸들 (땅을 고를 자리). front: 이미 놓인 블록의 뒷면 u (없으면 0).
    way: 쓰는 방향 "H" 길이 방향, "V" 폭 방향, "VH" 둘 다."""
    d, g = jobs[0]["dir"], jobs[0]["gravel"]
    p = sim.Params(clear=CLEAR, dig=DIG)
    z = z.copy()
    z[box(-1, front + 1, -1, 999)] = g                          # 놓인 블록 자리는 계산에서 뺌 (날도 안 들어감)
    walls = np.full(4, g + 9.5)
    u = np.array([spot(area, j)[0] for j in jobs])
    lo, hi = max(front, u.min() - HALF[d][0]), min(N[0], u.max() + HALF[d][0])
    want, rest = np.zeros(sim.SHAPE, bool), np.zeros(sim.SHAPE, bool)
    want[box(lo, hi, 2, N[1] - 2)] = True
    rest[box(hi, N[0], 2, N[1] - 2)] = True                     # 뒤쪽 빈 자리: 너무 망가뜨리지 않게만 봄
    want_w = want / want.sum() + (0.25 * rest / rest.sum() if rest.any() else 0.0)

    boxes = [cell_box(area, j) for j in jobs]

    def cost(q):
        e = uniform_filter(q - g, (1,) * (q.ndim - 2) + (5, 5), mode="nearest")      # 10 mm 폭으로 고른 높이
        dent = sum(np.maximum(b.mean((-2, -1)) - b.min((-2, -1)) - 1.0, 0) for b in (e[(..., *k)] for k in boxes))       # 작은 자국은 평균에 묻히므로 따로
        return np.sqrt((e ** 2 * want_w).sum((-2, -1))) + 0.3 * dent

    def tries(level, k, near=None, along=True):
        a = np.zeros((k, 8))
        if near is not None:
            a[:] = near + rng.normal(size=(k, 8)) * [8, 4, 8, 4, 0, .5, 0, 0]
            along = abs(near[4]) < 60
        elif along:                                          # 날을 비스듬히 두고 길이 방향으로
            a[:, 4] = rng.choice([-1, 1], k) * rng.uniform(27, 40, k)
            a[:, 0], a[:, 2] = rng.uniform(lo, min(hi + 90, N[0]), (2, k))
            a[:, 1] = N[1] / 2 + rng.uniform(-6, 6, k)
        else:                                                   # 날을 길이 방향으로 두고 폭 방향으로
            a[:, 4] = 90 + rng.uniform(-4, 4, k)
            a[:, 0] = rng.uniform(lo, min(hi + 40, N[0]), k)
            a[:, 1], a[:, 3] = rng.uniform(0, N[1], (2, k))
        if along:
            a[:, 3] = a[:, 1]
        else:
            a[:, 2] = a[:, 0]
        if near is None:
            a[:, 5] = level + rng.uniform(-1.5, 3.0, k)
        a[:, 6] = a[:, 5]
        return a

    def fit(a):
        """벽과 놓인 블록을 피하게 옮기고, 안 되는 것은 뺌."""
        r = np.radians(a[:, 4])
        half = p.blade / 2 * np.abs(np.sin(r)) + p.half_thick * np.abs(np.cos(r))
        a = sim.limit(a, p=p)
        if front > 0:
            for i in (0, 2):
                a[:, i] = np.maximum(a[:, i], front + BLOCK_CLEAR + half)
        same = np.abs(sim.limit(a, p=p) - a).max(1) < 0.01
        far = np.hypot(a[:, 2] - a[:, 0], a[:, 3] - a[:, 1])
        return a[same & sim.fits(a, p=p) & (far > 12) & (a[:, 5] >= LOWEST) & (a[:, 5] <= HIGHEST)]

    def rate(a):
        out, push = sim.sweep(bed.z, a, p)
        return np.where(push <= PUSH_MAX, cost(out), np.inf)

    bed, acts = sim.Bed(z, walls, p), []
    for _ in range(strokes):
        now = float(cost(bed.z))
        if not any(c["bad"] or c["dent"] for c in (check(bed.z, area, j) for j in jobs)):
            break
        a = np.concatenate([fit(tries(g + DIG, n, along=w == "H")) for w in way])
        if not len(a):
            break
        c = rate(a)
        for near in a[np.argsort(c)[:6]]:
            b = fit(tries(g, 40, near))
            if len(b):
                a, c = np.concatenate([a, b]), np.concatenate([c, rate(b)])
        best = [bed.push(a[i]) for i in np.argsort(c)[:5] if np.isfinite(c[i])]
        if not best:
            break
        k = int(np.argmin([cost(b.z) for b in best]))
        if float(cost(best[k].z)) > now - 0.15:                 # 더 쓸어도 거의 안 나아짐
            break
        acts.append(a[np.argsort(c)[k]])
        bed = best[k]
    return acts, bed.z


def poses(act, area):
    """쓸기 하나의 시작·끝 그리퍼 자세 posx (TCP GripperDA_v1)."""
    return gripper.from_stroke(act, area, side=BLADE_SIDE)
