"""쓸기 후보를 시뮬레이션해 가장 평평해지는 것을 고른다. 로봇 명령은 만들지 않는다.

목표 높이는 받지 않는다. 자갈 총량이 그대로라 평평하게 펴면 지금 자갈의 평균 높이가 된다.
"""
from dataclasses import replace

import numpy as np
from scipy.ndimage import uniform_filter1d

from . import sand_sim as sim

SIZE = np.array(sim.SHAPE) * sim.CELL
DIGS = np.arange(-1, 5.01, 0.1)                                        # 날이 파고든 깊이의 후보 (mm)
LIMIT = 1.5                                                            # 합격: 블록 폭으로 평균 낸 높이가 평균에서 벗어난 양 (mm)
STOP = LIMIT - 0.05                                                    # 쓸기를 멈추는 값. 지도 잡음 때문에 일찍 멈추지 않게 조금 작게 둔다


def candidates(rng, height, n=300, free=True):
    """날 높이가 height 근처인 무작위 쓸기 후보. free=False 면 날을 돌리지 않고 가운데를 따라 길이 방향으로만 민다."""
    a = np.zeros((n, 8))
    a[:, :2] = rng.uniform(-0.15, 1.15, (n, 2)) * SIZE                  # 벽 밖 값은 벽 앞으로 옮겨진다
    a[:, 2] = rng.uniform(-0.15, 1.15, n) * SIZE[0]
    a[:, 5:7] = height + rng.uniform(-1, 3, (n, 1))
    if free:
        # 날을 폭 방향, 길이 방향, 아무 방향으로 두고 날의 앞면이 향하는 쪽 ±30도로 민다
        a[:, 4] = np.choose(rng.integers(0, 3, n), [rng.normal(0, 10, n), rng.normal(90, 10, n), rng.uniform(-90, 90, n)])
        way = np.radians(-a[:, 4] + rng.uniform(-30, 30, n))
        far = rng.uniform(-1.1, 1.1, n) * np.abs(SIZE @ [np.cos(way), np.sin(way)])
        a[:, 2:4] = a[:, :2] + far[:, None] * np.column_stack([np.cos(way), np.sin(way)])
        a[:, 6] += rng.uniform(-1.5, 1.5, n) * (rng.random(n) < 0.5)
        a[:, 7] = rng.uniform(-1.5, 1.5, n) * (rng.random(n) < 0.5)
    else:
        a[:, [1, 3]] = SIZE[1] / 2
    return sim.limit(a)


def refine(rng, best, n=20, free=True):
    """좋은 후보 둘레를 조금씩 바꾼 후보."""
    sd = np.array([15, 8, 15, 8, 8, 0.4, 0.4, 0.3])
    if not free:
        sd = sd * [1, 0, 1, 0, 0, 1, 0, 0]
    e = rng.normal(size=(len(best), n, 8)) * sd
    if not free:
        e[..., 6] = e[..., 5]
    return sim.limit((best[:, None] + e).reshape(-1, 8))


def score(z):
    """벽 옆 한 칸을 빼고 블록 폭 24 mm 로 평균 낸 높이가 제 평균 높이에서 벗어난 양 (평균, 최대)과, 2 mm 칸 하나씩의 제곱평균 오차."""
    e = z[..., 1:-1, 1:-1]
    e = e - e.mean((-2, -1), keepdims=True)
    b = np.abs(uniform_filter1d(uniform_filter1d(e, 12, axis=-1), 12, axis=-2)[..., 6:-5, 6:-5])
    return b.mean((-2, -1)), b.max((-2, -1)), np.sqrt((e ** 2).mean((-2, -1)))


def rough(z, top):
    """높낮이를 키우거나 줄여 블록 폭으로 평균 낸 높이의 최대 차이를 top (mm) 에 맞춘 지형. 안식각을 넘는 곳은 무너져 조금 작을 수 있다."""
    mean = z.mean()
    for _ in range(5):
        z = sim.relax(mean + (z - mean) * top / score(z)[1])
    return z - z.mean() + mean


def flat(z, tol=LIMIT):
    """합격: 블록 폭으로 평균 낸 높이가 모두 제 평균 높이에서 tol 안이다. 그러면 평균도 저절로 tol 안이다. 높이 자체는 보지 않는다."""
    return bool(score(z)[1] <= tol)


def cost(z, wide=3.0):
    """칸 오차에, 둘레 평균으로 본 쏠림을 더한 값. 모래를 먼 끝에 쌓아 두는 계획을 막는다."""
    e = z - z.mean((-2, -1), keepdims=True)
    c = np.sqrt((e[..., 1:-1, 1:-1] ** 2).mean((-2, -1)))
    for size in (11, 21):                                              # 22, 42 mm
        b = uniform_filter1d(uniform_filter1d(e, size, axis=-1, mode="reflect"), size, axis=-2, mode="reflect")
        c = c + wide * np.sqrt((b ** 2).mean((-2, -1)))
    return c


def plan(bed, rng, free=True, max_strokes=15, push_max=15.0, wide=3.0, look=6, way=None, judge=None):
    """반환 (쓸기 목록, 단계별 Bed). 평평해지거나 횟수가 차면 멈춘다.

    빠른 계산(sweep)으로 후보를 추리고, 좋은 것 look 개는 벽까지 넣어(Bed.push) 다시 계산해 고른다.
    push_max: 한 번에 미는 양(mL)의 상한. 1차 로봇이 실제로 민 최대량이다.
    날과 벽 사이를 bed.p.clear 만큼 띄울 수 없는 각도는 고르지 않는다.
    way: 이동 방향의 범위 (길이 방향 0도, 폭 방향 90도). 주면 그 안에서만 고른다.
    judge: Bed 를 받아 앞으로 더 쓸 횟수를 돌려주는 함수 (learn.judge). 주면 마지막에 이 값으로 고르고, 점수가 나빠져도 멈추지 않는다.
    """
    def rate(acts):
        out, peak = sim.sweep(beds[-1].z, acts, bed.p)
        ok = (peak <= push_max) & sim.fits(acts, p=bed.p)
        if way:
            d = sim.limit(acts, p=bed.p)
            d = np.degrees(np.arctan2(np.abs(d[:, 3] - d[:, 1]), np.abs(d[:, 2] - d[:, 0])))
            ok &= (d >= way[0]) & (d <= way[1])
        return np.where(ok, cost(out, wide), np.inf)

    def worth(b):
        rim, lost = b.amount()
        if judge:
            return judge(b) + 10 * lost
        return float(cost(b.z, wide)) + rim + 10 * lost        # 벽 위 1 mL 를 오차 1 mm, 밖 1 mL 를 10 mm 로 본다

    acts, beds = [], [bed]
    while not flat(beds[-1].z, STOP) and len(acts) < max_strokes:
        a = candidates(rng, beds[-1].z.mean() + bed.p.dig, 1500 if way else 300, free)
        c = rate(a)
        b = refine(rng, a[np.argsort(c)[:10]], free=free)
        a, c = np.concatenate([a, b]), np.concatenate([c, rate(b)])
        pick = []
        for i in np.argsort(c):                                        # 서로 다른 쓸기만 남긴다
            if not np.isfinite(c[i]) or len(pick) == look:
                break
            if all(np.abs(a[i] - a[k])[:5].max() > 15 for k in pick):
                pick.append(i)
        if not pick:
            break
        new = [beds[-1].push(a[i]) for i in pick]
        k = min(range(len(new)), key=lambda k: worth(new[k]))
        acts.append(sim.limit(a[pick[k]], p=bed.p)[0])
        beds.append(new[k])
    n = len(acts) if judge else max(range(len(beds)), key=lambda i: (flat(beds[i].z, STOP), -worth(beds[i])))
    return acts[:n], beds[:n + 1]


def dig_error(before, after, act, p):
    """파고드는 깊이가 DIGS 일 때의 계산 결과와 실제로 찍은 결과의 차이 (칸 평균 mm)."""
    a = np.repeat([act], len(DIGS), axis=0)
    a[:, 5:7] += p.dig - DIGS[:, None]
    return np.abs(sim.sweep(before, a, p)[0] - after).mean((1, 2))


def fit_dig(before, after, act, walls, p):
    """쓸기 한 번의 전후 지도에서 날이 파고든 깊이를 구한다. 벽과 비탈까지 계산해 dig_error 보다 정확하지만 약 3초 걸린다."""
    def miss(dig):
        return np.abs(sim.Bed(before, walls, replace(p, dig=dig)).push(act).z - after).mean()

    best = min(np.arange(-1, 5.01, 0.5), key=miss)
    return float(min(np.arange(best - 0.4, best + 0.41, 0.1), key=miss))


def run(world, see, walls, rng, max_strokes=15, pick=None, **how):
    """한 번 쓸 때마다 다시 찍어 다음 쓸기를 정한다. 반환 (쓸기 목록, 끝난 world, 맞춘 파고드는 깊이).

    world.push(쓸기) 는 쓸고 난 뒤의 world, see(world) 는 찍은 높이 지도다. 자갈 성질은 모르는 채 시작한다.
    pick(Bed, 지금까지 쓴 횟수) → 쓸기 하나 (ppo.picker). 주지 않으면 plan 이 고르고, how 는 plan 에 넘긴다.
    """
    p, z, acts, err = sim.Params(), see(world), [], 0.0
    while not flat(z, STOP) and len(acts) < max_strokes:
        bed = sim.Bed(z, walls, p)
        new = [pick(bed, len(acts))] if pick else plan(bed, rng, max_strokes=1, **how)[0]
        if not new:
            break
        world = world.push(new[0])
        before, z = z, see(world)
        err = err + dig_error(before, z, new[0], p)
        p = replace(p, dig=float(DIGS[np.argmin(err)]))
        acts += new
    return acts, world, p.dig
