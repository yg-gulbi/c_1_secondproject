"""지금 방식(한 번 앞만 봄)보다 쓸기 횟수를 줄일 여지가 있는가. 여러 갈래를 끝까지 이어 보는 탐색(갈래 5개)과 같은 지형에서 비교. 학습 아님."""
import csv, os, sys, time
from concurrent.futures import ProcessPoolExecutor
import numpy as np
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten')
from paving_flatten import planner, sand_sim as sim
from paving_flatten.evaluate import WALLS
def worth(b): rim, lost = b.amount(); return float(planner.cost(b.z)) + rim + 10 * lost
def beam(seed, width=5, each=4):
    t = time.time(); mean = np.random.default_rng(seed + 20000).uniform(19, 27); beds = [sim.Bed(sim.terrain(np.random.default_rng(seed), mean), WALLS)]; rng = np.random.default_rng(seed + 10000)
    if planner.flat(beds[0].z): return seed, 0, time.time() - t
    for n in range(1, 13):
        new = []
        for b in beds:
            a = planner.candidates(rng, b.z.mean() + b.p.dig); rate = lambda x: (lambda o, k: np.where((k <= 15) & sim.fits(x, p=b.p), planner.cost(o), np.inf))(*sim.sweep(b.z, x, b.p)); c = rate(a); r = planner.refine(rng, a[np.argsort(c)[:10]]); a, c = np.concatenate([a, r]), np.concatenate([c, rate(r)]); pick = []
            for i in np.argsort(c):
                if not np.isfinite(c[i]) or len(pick) == each: break
                if all(np.abs(a[i] - a[k])[:5].max() > 15 for k in pick): pick.append(i)
            new += [b.push(a[i]) for i in pick]
        if any(planner.flat(b.z) for b in new): return seed, n, time.time() - t
        beds = sorted(new, key=worth)[:width]
    return seed, 99, time.time() - t
if __name__ == '__main__':
    print(time.strftime('%F %T'), flush=True); old = {int(r['seed']): r for r in csv.DictReader(open(os.path.expanduser('~/cobot2_ws/log/flatten_f4_20261223_213818_gripper/f4_2/result.csv')))}
    with ProcessPoolExecutor(7) as ex: res = list(ex.map(beam, range(1000, 1014)))
    a = np.array([float(old[s]['strokes']) for s, *_ in res]); b = np.array([n for _, n, _ in res]); print('지금 방식', a.astype(int).tolist(), '중앙', np.median(a), '평균', a.mean().round(2)); print('갈래 탐색', b.tolist(), '중앙', np.median(b), '평균', b.mean().round(2), '지형마다 걸린 시간', np.mean([t for *_, t in res]).round(0), '초', time.strftime('%T'))
