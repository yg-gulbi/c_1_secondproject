"""쓸기 도중 날 앞 모래가 벽을 넘는지 본다. 벽 위로 올라온 벽 옆 모래는 밖으로 떨어진다고 본다. 패키지 코드는 바꾸지 않는다."""
import csv, json, os, sys, time
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from paving_flatten import planner, sand_sim as sim

P, C = sim.Params(), sim.CELL
LIM = np.tan(np.radians(P.repose)) * C
U, W = np.meshgrid(*((np.arange(n) + .5) * C for n in sim.SHAPE), indexing='ij')


def settle(z, a, top=None, iters=400):
    """날을 막힌 벽으로 두고 안식각까지 무너뜨린다. top 을 주면 벽 옆 칸에서 그 위로 올라온 모래는 밖으로 나간다."""
    z = z.copy(); y = np.radians(a[4]); t = np.array([np.sin(y), np.cos(y)]); n = np.array([t[1], -t[0]])
    side = (U - a[2]) * n[0] + (W - a[3]) * n[1] > 0
    span = np.abs((U - a[2]) * t[0] + (W - a[3]) * t[1]) <= P.blade / 2 + 1
    free = [~((np.diff(side, axis=k)) & (span.take(range(1, span.shape[k]), k) | span.take(range(span.shape[k] - 1), k))) for k in (0, 1)]
    lost = 0.0
    for _ in range(iters):
        worst = 0.0
        for k in (0, 1):
            d = np.diff(z, axis=k)
            o = np.sign(d) * np.maximum(np.abs(d) - LIM, 0) / 4 * free[k]
            worst = max(worst, np.abs(o).max())
            if k == 0: z[:-1] += o; z[1:] -= o
            else: z[:, :-1] += o; z[:, 1:] -= o
        if top is not None:
            for e in (np.s_[0, :], np.s_[-1, :], np.s_[:, 0], np.s_[:, -1]):
                x = np.maximum(z[e] - top, 0); lost += x.sum(); z[e] -= x
        if worst < .01: break
    return z, lost * C * C / 1000


def one(seed):
    z = sim.terrain(np.random.default_rng(seed), 14.0)
    acts, maps = planner.plan(z, 14.0, np.random.default_rng(seed + 10000), True)
    rows = []
    for i, (a, before) in enumerate(zip(acts, maps)):
        a = sim.limit(a)[0]; f = np.arange(1, 13) / 12; b = np.repeat(a[None], 12, 0)
        b[:, 2:4] = a[:2] + f[:, None] * (a[2:4] - a[:2]); b[:, 6] = a[5] + f * (a[6] - a[5])
        out, peak = sim.sweep(before, b)
        r = dict(seed=seed, stroke=i + 1, push_mL=float(peak[-1]))
        edge = max(max(q[0].max(), q[-1].max(), q[:, 0].max(), q[:, -1].max()) for q in (settle(o, x)[0] for o, x in zip(out, b)))
        r['edge_above_target'] = float(edge - 14)
        for w in (7, 8, 9): r[f'spill_wall{w}_mL'] = float(max(settle(o, x, 14.0 + w)[1] for o, x in zip(out, b)))
        rows.append(r)
    return rows


if __name__ == '__main__':
    t = time.time(); out = os.environ['V']
    with ProcessPoolExecutor(13) as ex: R = [r for q in ex.map(one, range(1000, 1100)) for r in q]
    with open(out + '/wall_check.csv', 'w', newline='') as f: w = csv.DictWriter(f, R[0]); w.writeheader(); w.writerows(R)
    g = lambda k: np.array([r[k] for r in R]); seeds = np.array([r['seed'] for r in R])
    print('쓸기', len(R), '지형', len(set(seeds)), '벽 옆 모래 최고 높이(목표 위 mm) 중앙/90%/최대', np.percentile(g('edge_above_target'), [50, 90, 100]).round(1))
    print('한 번에 민 양 mL 중앙/90%/최대', np.percentile(g('push_mL'), [50, 90, 100]).round(1))
    for h in (7, 8, 9):
        s = g(f'spill_wall{h}_mL'); tot = np.array([s[seeds == k].sum() for k in sorted(set(seeds))])
        print(f'벽 {h} mm: 넘치는 쓸기 {(s > .1).sum()}/{len(s)}, 지형 {(tot > .1).sum()}/100, 지형당 넘친 양 mL 중앙/90%/최대', np.percentile(tot, [50, 90, 100]).round(1))
    print('초', round(time.time() - t))
