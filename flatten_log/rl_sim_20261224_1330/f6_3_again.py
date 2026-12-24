"""F6-3 다시: 2026-12-23 에 찍은 실제 자갈 지형, 새 시작값. 그때와 같은 자갈 15번, 오늘 잰 값의 자갈 15번. 로봇 명령 없음."""
import os, sys, time
os.environ['OMP_NUM_THREADS'] = os.environ['OPENBLAS_NUM_THREADS'] = '1'
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten')
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from paving_flatten import planner, sand_sim as sim
from paving_flatten.evaluate import NOISE
Z, W = np.load('/home/yg-gulbi/cobot2_ws/log/live_height_20261223_204703/bed_map.npz')['z'], [29.9, 31.7, 30.1, 30.4]
KIND = {'그때와 같은 자갈': [dict(dig=d, moving=90, shift=0) for d in (.5, 1.5, 2.5)], '오늘 잰 값의 자갈': [dict(dig=2.6, moving=12, shift=2), dict(dig=2.9, moving=14, shift=2.5), dict(dig=3.2, moving=16, shift=3)]}
def job(a):
    kind, g, seed = a; rng = np.random.default_rng(seed + 500)
    acts, bed, fit = planner.run(sim.Bed(Z, W, sim.Params(**g)), lambda b: b.z + rng.normal(0, NOISE, Z.shape), W, np.random.default_rng(seed))
    m = planner.score(bed.z)
    return dict(kind=kind, **g, seed=seed, strokes=len(acts), passed=bool(planner.flat(bed.z) and bed.amount()[1] <= .1), worst=round(float(m[1]), 2), fitted=round(fit, 1), lost=round(float(bed.amount()[1]), 2))
if __name__ == '__main__':
    print('시작', time.strftime('%F %T'), sim.Params(), '쓸기 전 최대 차이 %.1f mm' % planner.score(Z)[1], flush=True)
    with ProcessPoolExecutor(14) as ex:
        R = list(ex.map(job, [(k, g, s) for k, v in KIND.items() for g in v for s in range(5)]))
    for r in R: print(r)
    for k in KIND:
        r = [q for q in R if q['kind'] == k]
        print('%s: 합격 %d/%d, 쓸기 중앙 %g 최대 %d, 최대 차이 중앙 %.2f 가장 큰 것 %.2f, 밖 최대 %.2f mL' % (k, sum(q['passed'] for q in r), len(r), np.median([q['strokes'] for q in r]), max(q['strokes'] for q in r), np.median([q['worst'] for q in r]), max(q['worst'] for q in r), max(q['lost'] for q in r)))
    print('끝', time.strftime('%F %T'))
