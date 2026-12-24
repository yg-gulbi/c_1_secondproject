"""계획이 고른 쓸기의 길이. 실제 로봇으로는 의미가 없는 짧은 쓸기를 고르는가."""
import sys, time; sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten')
import os; os.environ.update(OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
import numpy as np
from concurrent.futures import ProcessPoolExecutor
from paving_flatten import evaluate, planner, sand_sim as sim
def job(s):
    row, acts, z0, z1 = evaluate.one(('full', s, (19, 27), (2.6, 3.2), (26, 38), (12, 16), (2, 3), None, True)); return row, acts
if __name__ == '__main__':
    print('시작', time.strftime('%F %T'))
    with ProcessPoolExecutor(14) as ex: R = list(ex.map(job, range(1000, 1028)))
    a = np.concatenate([r[1] for r in R]); L = np.hypot(a[:, 2] - a[:, 0], a[:, 3] - a[:, 1])
    print('지형 28개 합격 %d, 쓸기 %d번, 중앙 %g번' % (sum(r[0]['flat'] and r[0]['lost_mL'] <= .1 for r in R), len(a), np.median([r[0]['strokes'] for r in R])))
    print('길이 mm: 10%% %.0f, 중앙 %.0f, 90%% %.0f' % tuple(np.percentile(L, [10, 50, 90])), '| 1 mm 미만 %d번, 10 mm 미만 %d번, 25 mm 미만 %d번' % tuple((L < x).sum() for x in (1, 10, 25))); print('끝', time.strftime('%F %T'))
