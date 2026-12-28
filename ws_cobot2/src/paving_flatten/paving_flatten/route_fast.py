"""영역 보수의 쓸기 경로를 담금질로 찾는 계산을 C 로 한다 (route_fast.c). 로봇 명령은 만들지 않는다. docs/parts/flatten/fast-anneal.md

같은 C 소스를 처음 쓸 때 컴파일해 ~/.cache/paving_flatten 에 둔다. CPU 는 gcc, NVIDIA GPU 는 cuda.py 로 컴파일한다.
search: 담금질 여러 개를 한꺼번에 돌려 좋은 경로들을 낸다. push: sand_sim.Bed.push 와 같은 결과를 C 로 낸다.
gcc 를 쓸 수 없으면 Unusable 을 낸다. 부르는 쪽(route.py)이 이유를 남기고 파이썬 계산으로 넘어간다.
"""
import copy
import ctypes as ct
import hashlib
import os
import subprocess
import tempfile
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from functools import lru_cache

import numpy as np

from . import flow, planner, region, repair, sand_sim as sim

QUICK = 0.7                                                            # 전체 시간에서 조건 넷(FEW)으로 찾는 비율. 나머지는 모든 조건으로 이어서 찾는다. 0 이면 처음부터 모든 조건 (협동1 방식)
FEW = (0, 3, 9, 10)                                                    # route.CASES 가운데 파임 -0.3/+0.3, 비탈 12/16, 닿는 면 2/3 이 두 번씩 고르게 든 넷
HOT, WARM, COLD = 0.6, 0.2, 0.03                                       # 처음, 모든 조건으로 이어 갈 때, 마지막 온도 (점수의 단위)
TRIES, LOOKS = 32, 96                                                  # 쓸기를 조금 바꿀 때와 새로 뽑을 때, 빠른 계산으로 견주는 후보 수
MOVE = (15, 8, 15, 8, 0, 0.5, 0.5, 0.3)                                # 쓸기를 조금 바꾸는 크기 (mm, 도). 날 방향은 그대로 둔다
SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "route_fast.c")
GCC = ["-O3", "-march=native", "-fopenmp-simd", "-fno-math-errno", "-fno-trapping-math", "-ffinite-math-only", "-fno-signed-zeros", "-shared", "-fPIC"]
LOW = -1000.0                                                          # 벽 바깥 칸의 높이. sim.OUT (-10000) 이면 32비트에서 떨어진 양의 자릿수가 모자란다
lock = threading.Lock()


class Unusable(RuntimeError):
    """C 나 GPU 계산을 쓸 수 없다."""


# ---- 컴파일과 자료형
def cache(name):
    d = os.path.join(os.path.expanduser(os.environ.get("XDG_CACHE_HOME") or "~/.cache"), "paving_flatten")
    os.makedirs(d, exist_ok=True)
    return os.path.join(d, name)


def source():
    try:
        with open(SOURCE, "rb") as f:
            return f.read()
    except OSError as e:
        raise Unusable(f"C 소스를 읽지 못함: {e}") from None


def macros(shape, rim, cases, blade):
    """컴파일할 때 정하는 크기 (route_fast.c 의 첫머리)."""
    if repair.WIDE != (11, 21) or (region.N, region.RIM, sim.CELL, sim.STEP, repair.SAME) != (12, 3, 2.0, 1.25, 15.0):
        raise Unusable("파이썬 쪽 상수가 route_fast.c 와 다름")
    return dict(NU=shape[0], NV=shape[1], R=rim, CASES=cases, MAXN=repair.LAST, BLADE=int(blade / sim.CELL) + 5)


@lru_cache(8)
def library(sizes, double=False, lanes=0):
    """컴파일한 라이브러리와 자료형. lanes 를 주면 GPU 에서 도는 코드를 스레드 lanes 개로 흉내 낸다 (시험용)."""
    flags = GCC + [f"-D{k}={v}" for k, v in sizes] + (["-DDOUBLE", "-ffp-contract=off"] if double else []) + (["-DTEAM", f"-DNT={lanes}"] if lanes else [])
    so = cache(f"route_{hashlib.sha256(source() + ' '.join(flags).encode()).hexdigest()[:16]}_{os.uname().nodename}.so")      # -march=native 라 컴퓨터마다 따로
    with lock:
        if not os.path.isfile(so):
            fd, tmp = tempfile.mkstemp(suffix=".so", dir=os.path.dirname(so))
            os.close(fd)
            try:
                subprocess.run(["gcc", *flags, SOURCE, "-o", tmp, "-lm"], check=True, capture_output=True, text=True, timeout=120)
                os.replace(tmp, so)
            except (OSError, subprocess.SubprocessError) as e:
                raise Unusable(f"C 컴파일 실패: {(getattr(e, 'stderr', None) or str(e)).strip()[-300:]}") from None
            finally:
                if os.path.exists(tmp):
                    os.remove(tmp)
    lib, t = ct.CDLL(so), types(sizes, double)
    lib.sizes.restype, real, ptr = ct.c_size_t, t["real"], ct.c_void_p
    if (lib.sizes(0), lib.sizes(1)) != (ct.sizeof(t["Setup"]), ct.sizeof(t["Chain"])):
        raise Unusable("파이썬과 C 의 자료형 크기가 다름")
    lib.anneal.argtypes, lib.anneal.restype = [ptr, ptr, ptr, ct.c_int, ct.c_double, ptr], None
    if not lanes:
        for name, args, back in (("one_push", [ptr, ptr, ptr, ct.c_int, ptr], None), ("one_sweep", [ptr, ptr, ptr], real), ("one_rate", [ptr, ptr], real), ("one_spill", [ptr, ptr], real), ("one_lift", [ptr, ptr, ptr], None), ("one_allowed", [ptr, ptr, ct.c_int], ct.c_int)):
            f = getattr(lib, name)
            f.argtypes, f.restype = args, back
    return lib


@lru_cache(8)
def types(sizes, double=False):
    """route_fast.c 의 Setup, Chain 과 같은 자료형."""
    real, n = ct.c_double if double else ct.c_float, dict(sizes)
    new = lambda name, *fields: type(name, (ct.Structure,), dict(_fields_=[(k, t) for t, names in fields for k in names.split()]))
    Sand = new("Sand", (real, "dig shift tan"))
    Route = new("Route", (ct.c_int, "n"), (real, "cost"), (real * 8 * n["MAXN"], "raw act"))
    Chain = new("Chain", (Route, "now best"), (ct.c_ulonglong, "seed"), (ct.c_int, "ready tried taken worse looked"), (ct.c_int * (n["MAXN"] + 1), "flip"))
    Setup = new("Setup", (ct.c_void_p, "first floor far top todo near11 near21 full side0 side1 rule avoid blocks"), (ct.c_int, "rules avoids n_blocks left tries looks"),
                (real, "blade half clear side still level target cells edges most over spill had cost miss stop low reach0 reach1 angle0 angle1 room0 room1 done0 done1"),
                (real * 6, "base"), (real * 4, "box"), (real, "height"), (real * 8, "step"), (real, "hot cold"), (Sand, "sand"), (Sand * n["CASES"], "cases"), (ct.c_int, "still_robot"))
    return dict(real=real, dtype=np.float64 if double else np.float32, Sand=Sand, Route=Route, Chain=Chain, Setup=Setup, pointers=[k for k, t in Setup._fields_ if t is ct.c_void_p])


# ---- 파이썬의 값을 C 로
class Problem:
    """담금질 하나에 넘기는 값. arrays: Setup 의 포인터가 가리키는 배열들 (GPU 로는 이것을 옮긴다)."""

    def __init__(self, bed, p, sizes, double=False, stride=None):
        t = types(sizes, double)
        self.sizes, self.t, self.set, self.arrays, self.rim = sizes, t, t["Setup"](), {}, bed.inside[0].start
        self.stride, self.shift = stride or (bed.map.shape[1] + 7) // 8 * 8, 0.0 if double else LOW - sim.OUT
        self.out = bed.floor == sim.OUT
        f = np.where(np.isfinite(bed.floor), bed.floor, -1e9) + self.out * self.shift
        self.give(floor=self.wide(f, -1e9), first=self.wide(bed.map + self.out * self.shift, 0.0))
        self.fill(blade=p.blade, half=p.half_thick, clear=p.clear, side=p.spread * sim.STEP / sim.CELL ** 2, still=np.tan(np.radians(p.repose)))
        self.set.sand = self.sand(p)

    def sand(self, p):
        return self.t["Sand"](p.dig, p.shift, float(np.tan(np.radians(min(p.moving, p.repose)))))

    def wide(self, m, empty):
        """지도의 한 줄을 stride 칸으로 늘린 배열."""
        a = np.full((m.shape[0], self.stride), empty, self.t["dtype"])
        a[:, :m.shape[1]] = m
        return a

    def narrow(self, a):
        """C 의 지도 → Bed.map."""
        return a[:, :self.out.shape[1]].astype(float) - self.out * self.shift

    def give(self, **arrays):
        for k, a in arrays.items():
            self.arrays[k] = a = np.ascontiguousarray(a, self.t["dtype"])
            setattr(self.set, k, a.ctypes.data)

    def fill(self, **values):
        for k, v in values.items():
            setattr(self.set, k, type(getattr(self.set, k))(*v) if isinstance(v, (list, tuple, np.ndarray)) else v)


def problem(planner_, rule, double=False, stride=None, pick=None, hot=HOT):
    """route.Planner 의 일을 C 로 넘길 값. pick: route.CASES 가운데 쓸 조건의 번호 (비우면 모두), hot: 처음 온도."""
    from . import route
    q, t, p = planner_, planner_.task, planner_.p
    first, (nu, nv) = route.cases(q.bed), t.region.shape
    first = first if pick is None else [first[k] for k in pick]
    if np.ptp(q.had) > 1e-9:
        raise Unusable("조건마다 처음 지형이 다름")
    sizes = tuple(macros((nu, nv), q.bed.inside[0].start, len(first), p.blade).items())
    s = Problem(q.bed, p, sizes, double, stride)
    pad = lambda m: np.pad(m.astype(float), [(0, n - k) for n, k in zip((nu, nv), m.shape)])
    near = [np.where(t.todo, 1 / n, 0.0) for n in q.score.count]
    rect = lambda b: (*b[:4], np.cos(np.radians(b[4])), np.sin(np.radians(b[4])), 0, 0)
    table = lambda rows: np.array(rows, float).reshape(-1, 8) if len(rows) else np.zeros((1, 8))
    s.give(far=q.walls[0], top=q.walls[1], todo=t.todo, near11=near[0], near21=near[1], full=pad(t.full), side0=pad(t.side[0]), side1=pad(t.side[1]), rule=table(rule), avoid=table(q.avoid), blocks=table([rect(b) for b in t.blocks]))
    o, u, v = t.area.to_base([[0, 0], [1, 0], [0, 1]])
    box = [(np.nonzero(t.region.any(1 - k))[0][[0, -1]] + (0, 1)) * sim.CELL for k in (0, 1)]
    r, far = t.robot, 1e30
    s.fill(rules=len(rule), avoids=len(q.avoid), n_blocks=len(t.blocks), left=min(q.left, repair.LAST), tries=TRIES, looks=LOOKS, level=q.level, target=t.target, cells=q.score.n, edges=q.score.sides, most=q.most, over=repair.OVER, spill=repair.SPILL,
           had=float(np.mean(q.had)), cost=route.COST, miss=route.MISS, stop=planner.STOP, low=r.low, reach0=r.near, reach1=r.far, angle0=r.angles[0], angle1=r.angles[1], still_robot=int(not r.moves),
           room0=t.room[0] if t.room else -far, room1=t.room[1] if t.room else far, done0=t.done[0] if t.done else far, done1=t.done[1] if t.done else far,
           base=[o[0], u[0] - o[0], v[0] - o[0], o[1], u[1] - o[1], v[1] - o[1]], box=np.concatenate(box), height=q.level + p.dig, step=MOVE, hot=hot, cold=COLD, cases=[s.sand(b.p) for b in first])
    return s


# ---- 담금질
def chains(s, starts, seeds):
    """담금질들의 처음 상태. starts: 처음 경로들 (돌려 쓴다)."""
    out = (s.t["Chain"] * len(seeds))()
    for k, (c, seed) in enumerate(zip(out, seeds)):
        start = starts[k % len(starts)]
        c.now.n, c.seed = len(start), int(seed)
        for i, a in enumerate(start):
            c.now.raw[i][:] = [float(x) for x in a]
    return out


def cpu(s, starts, rng, seconds=0.0, steps=0, workers=1, lanes=0):
    """담금질 workers 개를 스레드마다 하나씩 돌린다. steps 를 주면 시간과 상관없이 그만큼 바꿔 본다."""
    lib, stop = library(s.sizes, s.t["real"] is ct.c_double, lanes), ct.c_int(0)
    group, size = chains(s, starts, rng.integers(2 ** 63, size=workers)), lib.sizes(2)

    def one(k):
        maps = np.empty(size, s.t["dtype"])
        lib.anneal(ct.byref(s.set), ct.byref(group[k]), maps.ctypes.data, steps, seconds, ct.byref(stop))
    with ThreadPoolExecutor(workers) as ex:
        jobs = [ex.submit(one, k) for k in range(workers)]
        try:
            for j in jobs:
                j.result()
        finally:                                                       # Ctrl+C 로 끊겨도 스레드를 남기지 않는다
            stop.value = 1
    return group


def ranked(group):
    """담금질마다의 가장 좋은 경로를 좋은 순서로 [(점수, 고른 쓸기들)]. 같은 경로는 하나만."""
    out = {}
    for c in sorted(group, key=lambda c: c.best.cost):
        r = [np.array(c.best.raw[i][:], float) for i in range(c.best.n)]
        out.setdefault(np.round(np.array(r), 1).tobytes(), (c.best.cost, r))
    return list(out.values())


def search(planner_, rule, starts, rng, seconds=30.0, steps=0, workers=1, device="auto", quick=None):
    """담금질 여러 개. 반환 ([(점수, 고른 쓸기들)] 좋은 순서, 통계). 점수는 32비트로 낸 것이므로 부르는 쪽이 앞의 몇 개를 다시 재서 고른다.

    starts: 처음 경로들, seconds: 담금질 시간, steps: 주면 시간 대신 담금질마다 바꿔 보는 횟수, workers: CPU 에서 한꺼번에 돌릴 담금질 수,
    device: auto (GPU 를 쓸 수 있으면 CPU 와 함께 쓰고, 없으면 CPU 만), gpu (GPU 만. 쓸 수 없으면 Unusable), cpu, quick: 조건 넷으로 찾는 비율 (비우면 QUICK).
    """
    from . import cuda, route
    quick = QUICK if quick is None else quick
    if device not in ("auto", "gpu", "cpu") or not 0 <= quick <= 1:
        raise ValueError(f"device 는 auto, gpu, cpu 이고 quick 은 0 ~ 1: {device!r}, {quick!r}")
    phases = [(quick, dict(pick=FEW)), (1 - quick, dict(hot=WARM if quick else HOT))] if len(route.CASES) > len(FEW) else [(1.0, {})]
    t0, stats = time.monotonic(), dict(device=[], tried=0, tried_gpu=0, taken=0, worse=0, screened=0)
    for share, how in phases:
        if share <= 0:
            continue
        n, seeds, group = max(1, round(steps * share)) if steps else 0, [np.random.default_rng(x) for x in rng.integers(2 ** 63, size=2)], []
        with ThreadPoolExecutor(1) as ex:
            job = ex.submit(cpu, problem(planner_, rule, **how), starts, seeds[0], seconds * share, n, workers) if device != "gpu" else None
            if device != "cpu" and "no_gpu" not in stats:
                try:
                    group, name, longest = cuda.anneal(planner_, rule, starts, seeds[1], seconds * share, n, **how)
                    stats.update(tried_gpu=stats["tried_gpu"] + sum(c.tried for c in group), launch_s=round(max(longest, stats.get("launch_s", 0)), 2))
                    stats["device"] += [name]
                except Unusable as e:
                    if device == "gpu":
                        raise
                    stats["no_gpu"] = str(e)
            group = list(group) + (list(job.result()) if job else [])
        found = ranked(group)
        starts = [r for _, r in found]
        for name, k in (("tried", "tried"), ("taken", "taken"), ("worse", "worse"), ("screened", "looked")):
            stats[name] += sum(getattr(c, k) for c in group)
    stats.update(device=" + ".join([*dict.fromkeys(stats["device"]), *(["cpu"] if device != "gpu" else [])]), chains=len(group), seconds=round(time.monotonic() - t0, 1))
    return found, stats


def alone(bed):
    """push 하나만 할 때의 크기."""
    return tuple(macros(bed.z.shape, bed.inside[0].start, 1, bed.p.blade).items())


def works(bed):
    """이 지도에 C 를 쓸 수 있는지."""
    try:
        return bool(library(alone(bed), True))
    except Unusable:
        return False


def push(bed, act):
    """bed.push(act) 와 같은 결과. 날이 0도나 90도가 아니거나 C 를 쓸 수 없으면 원래 계산을 한다."""
    a = np.array(act, float)
    if a[4] not in (region.LENGTH, region.WIDTH) or not works(bed):
        return bed.push(act)
    s = Problem(bed, bed.p, alone(bed), True)
    out = np.empty_like(s.arrays["first"])
    library(s.sizes, True).one_push(ct.byref(s.set), s.arrays["first"].ctypes.data, a.ctypes.data, -1, out.ctypes.data)
    new = copy.copy(bed)
    new.map = s.narrow(out)
    return new


def rules(planner_, z):
    """이 지형에서 옮길 양을 따르는 규칙 후보."""
    q = planner_
    rule = flow.strokes(flow.plan(z, q.task), q.task, q.p, q.most)
    return np.concatenate([repair.straight(rule[rule[:, 4] == way], way, q.shape, q.p) for way in (region.LENGTH, region.WIDTH)])
