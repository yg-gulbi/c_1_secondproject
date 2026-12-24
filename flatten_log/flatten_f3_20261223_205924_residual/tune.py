"""계획 방식을 고르는 용도의 지형(0번대)과 실제 자갈로 새 계획기를 본다. 본시험 지형(1000번대)은 쓰지 않는다."""
import json, os, sys, time
from concurrent.futures import ProcessPoolExecutor
sys.path.insert(0, 'ws_cobot2/src/paving_flatten')
import numpy as np
from paving_flatten import planner, sand_sim as sim
D = os.environ['D']; Z = np.load(D + '/bed_map.npz')['z']; TR = float(Z[1:-1, 1:-1].mean()); UP = np.array([6.6, 8.3, 7.4, 7.9])
def one(j):
    kind, seed, kw = j; t = time.time()
    if kind == 'real': bed, T, r = sim.Bed(Z, [29.9, 31.7, 30.1, 30.4]), TR, seed
    else: bed, T, r = sim.Bed(sim.terrain(np.random.default_rng(seed), 14.0), 14.0 + UP), 14.0, seed + 10000
    acts, beds = planner.plan(bed, T, np.random.default_rng(r), **kw); ok, e, w = planner.score(beds[-1].z, T); return kind, seed, kw, len(acts), float(ok), float(e), *beds[-1].amount(), time.time() - t, float(w), planner.flat(beds[-1].z, T)
if __name__ == '__main__':
    t = time.time(); kws = json.loads(sys.argv[1]); jobs = [('real', s, k) for k in kws for s in range(int(sys.argv[3]))] + [('rand', s, k) for k in kws for s in range(int(sys.argv[2]))]
    with ProcessPoolExecutor(10) as ex: R = list(ex.map(one, jobs))
    for k in kws:
        for kind in ('rand', 'real'):
            q = [r for r in R if r[0] == kind and r[2] == k]
            if q: print(k, kind, '합격', sum(r[10] for r in q), '/', len(q), '쓸기', [r[3] for r in q], '칸', [round(r[4], 3) for r in q], '블록 폭 오차', [round(r[9], 2) for r in q], '벽 위', [round(float(r[6]), 2) for r in q], '밖', [round(float(r[7]), 2) for r in q], '초/개', round(np.mean([r[8] for r in q]), 1))
    print('초', round(time.time() - t))
