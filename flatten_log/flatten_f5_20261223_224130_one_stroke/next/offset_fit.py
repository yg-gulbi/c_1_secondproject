"""실제로 한 번 쓴 전후 지도만으로 카메라와 로봇의 옆 방향 어긋남까지 구할 수 있는가. 시뮬레이션. 어긋남 ±3 mm, 파고드는 깊이와 안식각은 모르는 값."""
import sys, time
from dataclasses import replace
from concurrent.futures import ProcessPoolExecutor
import numpy as np
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten')
from paving_flatten import planner, sand_sim as sim
from paving_flatten.evaluate import WALLS
def shift(a, u, v): a = a.copy(); a[[0, 2]] += u; a[[1, 3]] += v; return a
def one(seed):
    rng = np.random.default_rng(seed); p = sim.Params(clear=5.0); q = replace(p, clear=0.0); real = replace(q, dig=rng.uniform(0.5, 2.5), repose=rng.uniform(26, 38)); z = sim.terrain(np.random.default_rng(seed), rng.uniform(19, 27))
    acts, _ = planner.plan(sim.Bed(z, WALLS, p), rng, max_strokes=1)
    if not acts: return None
    act, off = acts[0], rng.uniform(-3, 3, 2); before, after = (m + rng.normal(0, .3, z.shape) for m in (z, sim.Bed(z, WALLS, real).push(shift(act, *off)).z)); seen = {}
    def miss(x):
        k = tuple(np.round(x, 3))
        if k not in seen: seen[k] = float(np.abs(sim.Bed(before, WALLS, replace(q, dig=x[2])).push(shift(act, x[0], x[1])).z - after).mean())
        return seen[k]
    x = np.array([0.0, 0.0, 1.5])
    for step in (1.5, 0.75, 0.4, 0.2):
        while True:
            new = min((x + step * s * np.eye(3)[i] for i in range(3) for s in (-1, 1)), key=miss)
            if miss(new) >= miss(x): break
            x = new
    return (*off, real.dig, *x, len(seen), np.hypot(*(act[2:4] - act[:2])))
if __name__ == '__main__':
    print(time.strftime('%F %T'), flush=True)
    with ProcessPoolExecutor(6) as ex: a = np.array([r for r in ex.map(one, range(6000, 6024)) if r])
    for i, n in enumerate(('길이 방향 어긋남', '폭 방향 어긋남', '파고든 깊이')): e = np.abs(a[:, 3 + i] - a[:, i]); print(f'{n}: 오차 중앙 {np.median(e):.2f}, 95% {np.percentile(e, 95):.2f}, 최대 {e.max():.2f} mm')
    print(f'지형 {len(a)}개, 계산 횟수 중앙 {np.median(a[:, 6]):.0f}', time.strftime('%T'))
