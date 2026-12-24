"""쓸기 한 번의 전후 지도로 파고든 깊이를 얼마나 맞게 구하는가. 로봇 코드 없이 시뮬레이션만. 빠른 계산(sweep)과 벽·비탈까지 넣은 계산(push)을 비교한다."""
import sys, time
from dataclasses import replace
from concurrent.futures import ProcessPoolExecutor
import numpy as np
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten')
from paving_flatten import planner, sand_sim as sim
from paving_flatten.evaluate import WALLS

def full(before, after, act, p, lo=-1.0, hi=5.0):
    best = None
    for step in (0.5, 0.1):
        ds = np.arange(lo, hi + 1e-9, step) if best is None else np.arange(best - 0.4, best + 0.41, step)
        err = [np.abs(sim.Bed(before, WALLS, replace(p, dig=float(d))).push(act).z - after).mean() for d in ds]
        best = float(ds[np.argmin(err)])
    return best

def one(seed):
    rng = np.random.default_rng(seed); p = sim.Params(clear=5.0); real = replace(p, dig=rng.uniform(0.5, 2.5), repose=rng.uniform(26, 38))
    z = sim.terrain(np.random.default_rng(seed), rng.uniform(19, 27)); bed = sim.Bed(z, WALLS, real)
    acts, _ = planner.plan(sim.Bed(z, WALLS, p), rng, max_strokes=1)
    if not acts: return None
    a = acts[0]; before, after = (b.z + rng.normal(0, 0.3, z.shape) for b in (bed, bed.push(a)))
    t = time.perf_counter(); q = float(planner.DIGS[np.argmin(planner.dig_error(before, after, a, p))]); tq = time.perf_counter() - t
    t = time.perf_counter(); f = full(before, after, a, p); tf = time.perf_counter() - t
    return real.dig, q, f, tq, tf

if __name__ == '__main__':
    print(time.strftime('%F %T'))
    act = np.array([60.0, 40.0, 200.0, 42.0, 40.0, 23.0, 23.5, 0.5]); z = sim.terrain(np.random.default_rng(3), 22.5); p = sim.Params(clear=5.0); r = np.random.default_rng(0)
    after = sim.Bed(z, WALLS, sim.Params(dig=2.2)).push(act).z
    print('시험에 쓴 쓸기, 숨긴 값 2.2: 잡음 없이 빠른 계산', round(float(planner.DIGS[np.argmin(planner.dig_error(z, after, act, p))]), 1), ' 벽·비탈 계산', round(full(z, after, act, p), 1),
          ' 잡음 0.3: 빠른 계산', round(float(planner.DIGS[np.argmin(planner.dig_error(z + r.normal(0, .3, z.shape), after + r.normal(0, .3, z.shape), act, p))]), 1), ' 벽·비탈 계산', round(full(z + r.normal(0, .3, z.shape), after + r.normal(0, .3, z.shape), act, p), 1), flush=True)
    with ProcessPoolExecutor(12) as ex: a = np.array([x for x in ex.map(one, range(5000, 5072)) if x])
    for k, name in ((1, '빠른 계산'), (2, '벽·비탈까지')):
        e = a[:, k] - a[:, 0]; print(f'{name}: 지형 {len(a)}개, 차이 중앙 {np.median(e):+.2f}, |차이| 중앙 {np.median(abs(e)):.2f} 95% {np.percentile(abs(e), 95):.2f} 최대 {abs(e).max():.2f} mm, 걸린 시간 {a[:, k+2].mean():.1f}초')
