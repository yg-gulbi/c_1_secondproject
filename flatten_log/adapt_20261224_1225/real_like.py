"""실제 쓸기 4번에 맞춘 '실제 자갈' 흉내. 저장소 코드는 바꾸지 않는다. 로봇 명령 없음.

shift: 자갈이 닿는 면이 날 중심보다 앞선 양(mm). moving: 이번 쓸기로 옮겨진 자갈의 비탈(도). repose: 멈춰 있던 자갈의 비탈(도).
sim.Params 를 그대로 쓰면(shift=0, moving=0) 저장소의 모델과 같다.
"""
import copy, os, sys
os.environ.update(OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten')
from dataclasses import dataclass, replace
import numpy as np
from paving_flatten import planner, sand_sim as sim

C = sim.CELL


@dataclass(frozen=True)
class Real(sim.Params):
    shift: float = 0.0
    moving: float = 0.0


def ahead(yaw, move):
    """날의 앞쪽(미는 쪽) 단위 벡터 (u, v). yaw 라디안."""
    n = np.stack([np.cos(yaw), -np.sin(yaw)], -1)
    return n * np.where((n * move).sum(-1) < 0, -1.0, 1.0)[..., None]


_sweep = sim.sweep


def sweep(z, acts, p=sim.Params()):
    """sim.sweep 에 닿는 면의 위치(shift)와 내려놓는 더미의 비탈(moving)을 더한 것. 날의 자리는 벽 간격을 먼저 지킨 뒤 옮긴다."""
    if not getattr(p, 'shift', 0) and not getattr(p, 'moving', 0):
        return _sweep(z, acts, p)
    a = sim.limit(acts, z.shape[-2:], p)
    off = p.shift * ahead(np.radians(a[:, 4]), a[:, 2:4] - a[:, :2])
    a[:, :2] += off
    a[:, 2:4] += off
    return _sweep(z, a, replace(p, clear=-20.0, repose=p.moving or p.repose, shift=0.0, moving=0.0))


sim.sweep = sweep                  # planner 의 빠른 계산도 같은 값을 쓰게 한다. sim.Params 면 원래 계산 그대로다


def relax2(z, z0, p, iters, floor=-np.inf, free=(1.0, 1.0)):
    """이번에 쌓인 양(z - z0)은 moving 까지, 나머지는 repose 까지 버틴다. 총량 유지."""
    z = z.copy()
    hi, lo = (np.tan(np.radians(x)) * C for x in (p.repose, min(p.moving or p.repose, p.repose)))
    for _ in range(iters):
        worst = 0.0
        for (a, b), ok in zip(sim.NEXT, free):
            d, left, got = z[b] - z[a], z - floor, np.maximum(z - z0, 0)
            up = d > 0
            s = np.abs(d)
            q = np.maximum(s - hi, 0) + np.minimum(np.maximum(np.minimum(s, hi) - lo, 0), np.where(up, got[b], got[a]))
            q = np.minimum(q, np.where(up, left[b], left[a])) / 4 * ok
            worst = max(worst, float(q.max()))
            q = np.copysign(q, d)
            z[a] += q
            z[b] -= q
        if worst < 0.01:
            break
    return z


class RealBed(sim.Bed):
    def push(self, act, seg=6.0, iters=40, see=None):
        p, r = self.p, self.inside[0].start
        a = sim.limit(act, self.z.shape, p)[0]
        yaw = np.radians(a[4])
        off = p.shift * ahead(yaw, a[2:4] - a[:2])
        a[:2] += off
        a[2:4] += off
        q = replace(p, clear=-20.0, repose=p.moving or p.repose, shift=0.0, moving=0.0)
        new = copy.copy(self)
        new.map = m = self.map.copy()
        z0 = self.map
        reach = p.blade / 2 * abs(np.sin(yaw)) + seg + 40
        cut = np.linspace(0, 1, max(1, int(np.ceil(np.hypot(*(a[2:4] - a[:2])) / seg))) + 1)
        for k in zip(cut[:-1], cut[1:]):
            b = a.copy()
            b[:2], b[2:4] = (a[:2] + x * (a[2:4] - a[:2]) for x in k)
            b[5:7] = a[5] + np.array(k) * (a[6] - a[5])
            m[self.inside] = _sweep(m[self.inside], b, q)[0][0]
            w = slice(max(0, int((b[2] - reach) / C) + r), int((b[2] + reach) / C) + r + 1)
            u, v = np.ogrid[:m.shape[0], :m.shape[1]]
            du, dv = (u[w] - r + 0.5) * C - b[2], (v - r + 0.5) * C - b[3]
            front = du * np.cos(yaw) > dv * np.sin(yaw)
            near = np.abs(du * np.sin(yaw) + dv * np.cos(yaw)) <= p.blade / 2 + 1
            free = [~((front[i] != front[j]) & (near[i] | near[j])) for i, j in sim.NEXT]
            m[w] = relax2(m[w], z0[w], p, iters, self.floor[w], free)
        new.map = relax2(m, z0, p, 300, self.floor)
        return new
