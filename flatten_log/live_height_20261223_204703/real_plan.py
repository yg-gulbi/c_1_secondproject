"""오늘 찍은 실제 자갈 지형을 시뮬레이션에서 평평하게 편다. 자갈 양은 그대로이므로 목표는 평균 높이. 로봇 명령 없음."""
import json, os, sys, time
from concurrent.futures import ProcessPoolExecutor
D, V = os.environ['D'], os.environ['V']; sys.path[:0] = [V, 'ws_cobot2/src/paving_flatten']
import numpy as np
from paving_flatten import planner, sand_sim as sim
from wall_check2 import settle
Z = np.load(D + '/bed_map.npz')['z']; TARGET = float(Z[1:-1, 1:-1].mean())
WALL = [29.9, 31.7, 30.4, 30.1]                     # 오늘 잰 벽 윗면: 로봇 쪽, 먼 쪽, v 작은 쪽(-Y 바깥), v 큰 쪽(+Y 도로) 순서로 아래에서 바꾼다
WALL = [29.9, 31.7, 30.1, 30.4]
def spill(z, a):
    a = sim.limit(a)[0]; f = np.arange(1, 13) / 12; b = np.repeat(a[None], 12, 0); b[:, 2:4] = a[:2] + f[:, None] * (a[2:4] - a[:2]); b[:, 6] = a[5] + f * (a[6] - a[5])
    out, _ = sim.sweep(z, b); base = settle(z, a, WALL)[1]                                                      # 처음부터 벽보다 높던 몫은 뺀다
    return max(0.0, float(max(settle(o, x, WALL)[1] for o, x in zip(out, b)) - base))
def one(job):
    mode, seed = job; t = time.time(); acts, maps = planner.plan(Z, TARGET, np.random.default_rng(seed), mode == 'full')
    s = [planner.score(m, TARGET) for m in maps]
    return dict(mode=mode, seed=seed, acts=[sim.limit(a)[0].round(3).tolist() for a in acts], ok=[float(x[0]) for x in s], rmse=[float(x[1]) for x in s],
                push=[float(sim.sweep(m, a)[1][0]) for m, a in zip(maps, acts)], spill=[spill(m, a) for m, a in zip(maps, acts)], sec=time.time() - t, last=maps[-1].round(3).tolist())
if __name__ == '__main__':
    t = time.time(); print(time.strftime('%F %T'), '목표', round(TARGET, 2), '벽', WALL, flush=True)
    with ProcessPoolExecutor(12) as ex: R = list(ex.map(one, [('full', s) for s in range(24)] + [('straight', s) for s in range(4)]))
    json.dump({'target': TARGET, 'wall': WALL, 'runs': R}, open(D + '/real_plan.json', 'w'))
    for r in R: print(f"{r['mode']:8s} {r['seed']:2d} 쓸기 {len(r['acts']):2d}  합격 {r['ok'][0]:.0%} → {r['ok'][-1]:.1%}  오차 {r['rmse'][0]:.2f} → {r['rmse'][-1]:.2f} mm  최대 {max(r['push']):.0f} mL  넘침 {sum(r['spill']):.2f} mL  {r['sec']:.0f}초")
    print('전체', round(time.time() - t), '초')
