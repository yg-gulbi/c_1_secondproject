"""sand_sim 의 쓸기를 여러 지형에 한꺼번에 계산한다 (PyTorch, GPU 용). 결과는 sand_sim 과 같다 (시험 F12-2).

지형은 [B, u 칸, v 칸], 쓸기는 [B, 8]. 자갈 값은 지형마다 달라도 된다. 모양과 단위는 sand_sim 과 같다.
"""
import copy
import functools

import numpy as np
import torch

from . import sand_sim as sim
from .sand_sim import CELL, OUT, STEP

D = sim.Params()                 # 날 크기와 벽 폭은 모든 지형이 같다


class Gravel:
    """지형마다 다른 자갈 값. ps: sim.Params 하나 또는 B 개."""
    keys = "clear", "repose", "moving", "shift", "slip", "spread", "dig"

    def __init__(self, ps, B, device=None, dtype=torch.float32):
        ps = [ps] * B if isinstance(ps, sim.Params) else ps
        for k in self.keys:
            setattr(self, k, torch.tensor([getattr(p, k) for p in ps], device=device, dtype=dtype))

    def __getitem__(self, i):
        new = copy.copy(self)
        for k in self.keys:
            setattr(new, k, getattr(self, k)[i])
        return new

    def slope(self, moving):
        """버티는 높이 차이 (한 칸에 mm) [B, 1, 1]. moving: 쓸기로 옮겨진 자갈인지."""
        a = torch.minimum(self.moving, self.repose) if moving else self.repose
        return (torch.tan(torch.deg2rad(a)) * CELL)[:, None, None]


def relax(z, p, iters=300, floor=None, free=None, old=None):
    """sim.relax. 다 무너진 지형은 그대로 두고 나머지만 이어서 계산한다."""
    z = z.clone()
    hi, lo = p.slope(False), p.slope(True)
    going = torch.ones(len(z), dtype=torch.bool, device=z.device)
    free_u, free_v = free or (None, None)
    settle = _fused() if z.is_cuda else _settle
    done, at = z, None                                                 # at: 아직 계산하는 지형의 번호 (None 이면 모두)
    for k in range(0, iters, 4):
        z, going = settle(z, going, hi, lo, old, floor, free_u, free_v)
        if at is None:
            done = z
        n = int(going.sum())                                           # 매번 물으면 GPU 가 기다리게 되므로 네 번에 한 번 묻는다
        if not n:
            break
        if n <= 0.7 * len(z):                                          # 다 무너진 지형을 빼고 계산한다. 지형끼리는 영향을 주지 않아 결과가 같다
            i = going.nonzero()[:, 0]
            if at is not None:
                done[at] = z
            at = i if at is None else at[i]
            z, going, hi, lo, old, floor, free_u, free_v = (None if x is None else x[i] for x in (z, going, hi, lo, old, floor, free_u, free_v))
    if at is not None:
        done[at] = z
    return done


def _settle(z, going, hi, lo, old, floor, free_u, free_v):
    """relax 의 되풀이 네 번. 반환 (지형, 아직 무너지는 지형인지)."""
    z = z.clone()
    for _ in range(4):
        worst = z.new_zeros(len(z))
        for axis, free in ((1, free_u), (2, free_v)):
            n = z.shape[axis] - 1
            a, b = z.narrow(axis, 0, n), z.narrow(axis, 1, n)
            d = b - a
            up = d > 0
            s, top = d.abs(), torch.where(up, b, a)
            high = lambda x: torch.where(up, x.narrow(axis, 1, n), x.narrow(axis, 0, n))       # 두 칸 가운데 높은 쪽의 값
            q = (s - hi).clamp(min=0)
            if old is not None:
                q = q + torch.minimum((torch.minimum(s, hi) - lo).clamp(min=0), (top - high(old)).clamp(min=0))
            if floor is not None:
                q = torch.minimum(q, top - high(floor))
            q = q / 4
            if free is not None:
                q = q * free
            worst = torch.maximum(worst, q.amax((1, 2)))
            q = torch.where(up, q, -q) * going[:, None, None]
            a += q
            b -= q
        going = going & (worst >= 0.01)
    return z, going


@functools.cache
def _fused():
    """_settle 의 작은 계산들을 묶은 것 (GPU 전용). 처음 부를 때 잠깐 멈춘다."""
    return torch.compile(_settle, dynamic=True)


def limit(acts, p, shape=sim.SHAPE):
    a = acts.clone()
    c, s = torch.cos(torch.deg2rad(a[:, 4])).abs(), torch.sin(torch.deg2rad(a[:, 4])).abs()
    for i, n, half in ((0, shape[0], D.blade / 2 * s + D.half_thick * c), (1, shape[1], D.blade / 2 * c + D.half_thick * s)):
        half = (half + p.clear).clamp(max=n * CELL / 2)
        for k in (i, i + 2):
            a[:, k] = torch.minimum(torch.maximum(a[:, k], half), n * CELL - half)
    return a


def fits(acts, p, shape=sim.SHAPE):
    c, s = torch.cos(torch.deg2rad(acts[:, 4])).abs(), torch.sin(torch.deg2rad(acts[:, 4])).abs()
    return (D.blade * s / 2 + D.half_thick * c + p.clear <= shape[0] * CELL / 2) & (D.blade * c / 2 + D.half_thick * s + p.clear <= shape[1] * CELL / 2)


def ahead(a):
    yaw, move = torch.deg2rad(a[:, 4]), a[:, 2:4] - a[:, :2]
    n = torch.stack([torch.cos(yaw), -torch.sin(yaw)], 1)
    return n * ((n * move).sum(1) / move.norm(dim=1).clamp(min=1e-9))[:, None]


def sweep(z, acts, p):
    """지형 B 개에 쓸기를 하나씩. 반환 (지형 [B, u, v], 밀린 최대량 mL [B])."""
    a = limit(acts, p, z.shape[1:])
    a[:, :4] += (p.shift[:, None] * ahead(a)).repeat(1, 2)
    yaw = torch.deg2rad(a[:, 4])
    t = torch.stack([torch.sin(yaw), torch.cos(yaw)], 1)
    out, peak = torch.empty_like(z), z.new_empty(len(z))
    along_v = t[:, 1].abs() >= t[:, 0].abs()
    for pick, (r, c) in ((along_v, (0, 1)), (~along_v, (1, 0))):
        i = pick.nonzero()[:, 0]
        if len(i):
            g, b = z[i] if r == 0 else z[i].transpose(1, 2), a[i]
            q, w = _push(g, b[:, [r, c]], b[:, [r + 2, c + 2]], t[i][:, [r, c]], b[:, 5:7] - p.dig[i, None], torch.tan(torch.deg2rad(b[:, 7])), p[i])
            out[i], peak[i] = q if r == 0 else q.transpose(1, 2), w
    return out, peak


def _push(z, start, end, t, height, slope, p):
    dist = (end - start).norm(dim=1)
    order = torch.argsort(dist, descending=True, stable=True)          # 긴 것부터 두고 끝난 것은 계산에서 뺀다
    z, start, end, dist, t, height, slope, p = (x[order] for x in (z, start, end, dist, t, height, slope, p))
    move = end - start
    sign = torch.where(t[:, 1] < 0, -1.0, 1.0).to(z.dtype)
    slope, t = slope * sign, t * sign[:, None]
    B, R, W = z.shape
    d = move / dist.clamp(min=1e-9)[:, None]
    n = torch.stack([t[:, 1], -t[:, 0]], 1)
    push = (n * d).sum(1)
    n, push = n * torch.where(push < 0, -1, 1)[:, None], push.abs()
    side = (p.slip * push * n[:, 1] + (1 - p.slip) * d[:, 1]) * STEP / CELL
    var = 2 * p.spread * STEP * t[:, 1] ** 2 / CELL ** 2 + side ** 2
    right, left = ((var + x).clamp(min=0)[:, None] / 2 for x in (side, -side))
    steps = torch.ceil(dist / STEP).long()
    count = steps.cpu().numpy()
    j = torch.arange(W, device=z.device)
    pos = (j + 0.5) * CELL
    out, carry, peak, row = z.clone(memory_format=torch.contiguous_format), z.new_zeros(B, W), z.new_zeros(B), torch.zeros(B, W, dtype=torch.long, device=z.device)
    for k in range(int(count[0]) + 1):
        m = int(np.searchsorted(-count, -k, side="right"))             # 아직 움직이는 쓸기 수
        f = (k / steps[:m].clamp(min=1).to(z.dtype))[:, None]
        s = (pos - start[:m, 1:] - f * move[:m, 1:]) / t[:m, 1:]
        i = torch.floor((start[:m, :1] + f * move[:m, :1] + s * t[:m, :1]) / CELL).long().clamp(0, R - 1)
        h = height[:m, :1] + f * (height[:m, 1:] - height[:m, :1]) + s * slope[:m, None]
        old = out[:m].gather(1, i[:, None])[:, 0]
        total = old + carry[:m]
        f = ((D.blade / 2 - s.abs()) * t[:m, 1:] / CELL + 0.5).clamp(0, 1)
        rest = torch.where(f > 0, f * torch.minimum(total, h) + (1 - f) * old, total)
        out[:m].scatter_(1, i[:, None], rest[:, None])
        row[:m] = i
        q = total - rest
        peak[:m] = torch.maximum(peak[:m], q.sum(1))
        x, y = q * right[:m], q * left[:m]
        x[:, -1] = y[:, 0] = 0
        q = q - x - y
        q[:, 1:] += x[:, :-1]
        q[:, :-1] += y[:, 1:]
        carry[:m] = q

    tan = torch.tan(torch.deg2rad(torch.minimum(p.moving, p.repose)))[:, None]
    far = ((torch.arange(25, device=z.device) + 1) * CELL)[:, None, None]
    carry = carry.clamp(min=0)
    w = (torch.sqrt(2 * carry * CELL * t[:, 1:] * tan) - far * tan).clamp(min=0) + (far == CELL) * 1e-9
    w = w * (carry / w.sum(0))
    x, y = row + far * n[:, :1] / CELL, j + far * n[:, 1:] / CELL
    b, flat = torch.arange(B, device=z.device)[:, None], out.view(-1)
    for i, k in ((0, 0), (0, 1), (1, 0), (1, 1)):
        x0, y0 = torch.floor(x) + i, torch.floor(y) + k
        part = w * (1 - (x - x0).abs()) * (1 - (y - y0).abs())
        cell = (b * R + x0.long().clamp(0, R - 1)) * W + y0.long().clamp(0, W - 1)
        flat.index_add_(0, cell.reshape(-1), part.reshape(-1))
    back = torch.argsort(order)
    return out[back], peak[back] * CELL * CELL / 1000


class Beds:
    """sim.Bed 여러 개. walls: 벽 윗면 높이 [4] 또는 [B, 4]."""

    def __init__(self, z, walls, p):
        self.p = p if isinstance(p, Gravel) else Gravel(p, len(z), z.device, z.dtype)
        self.r = r = int(round(D.rim / CELL)) + 1
        B, U, V = z.shape
        w = torch.as_tensor(walls, device=z.device, dtype=z.dtype).expand(B, 4)[:, :, None, None]
        self.floor = f = z.new_full((B, U + 2 * r, V + 2 * r), -torch.inf)
        f[:, :, :r], f[:, :, -r:] = w[:, 2], w[:, 3]
        f[:, :r], f[:, -r:] = torch.maximum(f[:, :r], w[:, 0]), torch.maximum(f[:, -r:], w[:, 1])
        f[:, [0, -1]] = OUT
        f[:, :, [0, -1]] = OUT
        self.map = torch.where(torch.isfinite(f), f, 0.0)
        self.map[:, r:-r, r:-r] = z

    @property
    def z(self):
        return self.map[:, self.r:-self.r, self.r:-self.r]

    def __getitem__(self, i):
        new = copy.copy(self)
        new.p, new.floor, new.map = self.p[i], self.floor[i], self.map[i]
        return new

    def amount(self):
        """(벽 위에 얹힌 양, 밖으로 떨어진 양) mL [B]"""
        q = torch.where(torch.isfinite(self.floor), self.map - self.floor.clamp(min=OUT), 0.0)
        out = torch.where(self.floor == OUT, q, 0.0).sum((1, 2))
        return (q.sum((1, 2)) - out) * CELL ** 2 / 1000, out * CELL ** 2 / 1000

    def push(self, acts, seg=6.0, iters=40):
        """지형마다 쓸기 하나씩. sim.Bed.push 와 같은 순서로, 아직 쓸고 있는 지형만 모아 계산한다."""
        a, r = limit(acts, self.p, self.z.shape[1:]), self.r
        off, move = self.p.shift[:, None] * ahead(a), a[:, 2:4] - a[:, :2]
        H, V = self.map.shape[1:]
        new = copy.copy(self)
        new.map = m = self.map.clone()
        yaw = torch.deg2rad(a[:, 4])
        cos, sin = torch.cos(yaw)[:, None, None], torch.sin(yaw)[:, None, None]
        reach = D.blade / 2 * sin[:, 0, 0].abs() + seg + 40
        parts = torch.ceil(move.norm(dim=1) / seg).clamp(min=1)
        for k in range(int(parts.max())):
            i = (parts > k).nonzero()[:, 0]
            n = 1 / parts[i]
            x0, x1 = (k * n)[:, None], torch.where(parts[i] == k + 1, 1.0, (k + 1) * n)[:, None]
            b, p, sub = a[i], self.p[i], m[i]
            b = torch.cat([a[i, :2] + x0 * move[i], a[i, :2] + x1 * move[i], b[:, 4:5], a[i, 5:6] + torch.cat([x0, x1], 1) * (a[i, 6:7] - a[i, 5:6]), b[:, 7:]], 1)
            sub[:, r:-r, r:-r] = sweep(sub[:, r:-r, r:-r], b, p)[0]
            c = b[:, 2:4] + off[i]                                     # 자갈이 닿는 면
            lo, hi = (((c[:, 0] - reach[i]) / CELL).long() + r).clamp(min=0), (((c[:, 0] + reach[i]) / CELL).long() + r + 1).clamp(max=H)
            rows = torch.minimum(lo, H - (hi - lo).max())[:, None] + torch.arange(int((hi - lo).max()), device=m.device)
            use = ((rows >= lo[:, None]) & (rows < hi[:, None]))[:, :, None]
            take = rows[:, :, None].expand(-1, -1, V)
            du, dv = ((rows - r + 0.5) * CELL - c[:, :1])[:, :, None], ((torch.arange(V, device=m.device) - r + 0.5) * CELL - c[:, 1:])[:, None]
            front = du * cos[i] > dv * sin[i]                          # 자갈은 날을 통과하지 못한다
            near = (du * sin[i] + dv * cos[i]).abs() <= D.blade / 2 + 1
            free = (~((front[:, :-1] != front[:, 1:]) & (near[:, :-1] | near[:, 1:])) & use[:, :-1] & use[:, 1:],
                    ~((front[:, :, :-1] != front[:, :, 1:]) & (near[:, :, :-1] | near[:, :, 1:])) & use)
            sub.scatter_(1, take, relax(sub.gather(1, take), p, iters, self.floor[i].gather(1, take), free, self.map[i].gather(1, take)))
            m[i] = sub
        new.map = relax(m, self.p, floor=self.floor, old=self.map)
        return new


def score(z):
    """planner.score. 반환 (평균, 최대, 칸별 제곱평균 오차) [B]"""
    e = z[:, 1:-1, 1:-1]
    e = e - e.mean((1, 2), keepdim=True)
    b = torch.nn.functional.avg_pool2d(e[:, None], 12, 1)[:, 0].abs()
    return b.mean((1, 2)), b.amax((1, 2)), (e ** 2).mean((1, 2)).sqrt()
