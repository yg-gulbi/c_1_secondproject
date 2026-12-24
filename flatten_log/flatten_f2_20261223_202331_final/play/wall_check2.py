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
            for e, h in zip((np.s_[0, :], np.s_[-1, :], np.s_[:, 0], np.s_[:, -1]), top):
                x = np.maximum(z[e] - h, 0); lost += x.sum(); z[e] -= x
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
        r = dict(seed=seed, stroke=i + 1, push_mL=float(peak[-1]), act=a.round(3).tolist())
        r['spill_mL'] = float(max(settle(o, x, TOP)[1] for o, x in zip(out, b)))
        rows.append(r)
    return rows


# 오늘 깊이 영상(새 보정값): 모래 24.9, 벽 윗면 로봇 쪽 31.5 / 먼 쪽 33.2 / 도로 쪽 32.3 / 바깥 49.5
TOP = [14.0 + h - 24.9 for h in (31.5, 33.2, 32.3, 49.5)]

if __name__ == '__main__':
    t = time.time(); out = os.environ['V']
    with ProcessPoolExecutor(13) as ex: R = [r for q in ex.map(one, range(1000, 1100)) for r in q]
    json.dump(R, open(out + '/wall_check2.json', 'w'))
    s = np.array([r['spill_mL'] for r in R]); k = np.array([r['seed'] for r in R]); tot = np.array([s[k == q].sum() for q in range(1000, 1100)])
    print('벽 높이(목표 위 mm)', np.round(np.array(TOP) - 14, 1), '| 넘치는 쓸기', int((s > .1).sum()), '/', len(s), '| 지형', int((tot > .1).sum()), '/100 | 지형당 mL 중앙/90%/최대', np.percentile(tot, [50, 90, 100]).round(2))
    print('초', round(time.time() - t))
