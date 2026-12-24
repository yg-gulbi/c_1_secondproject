"""저장소 모델이 2026-12-24 실제 쓸기 4번을 얼마나 맞히는가. 채점 칸과 자료는 sim_fit_20261224_1110/fit2.py 와 같다. 로봇 명령 없음."""
import itertools, sys, time
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten'); sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/log/sim_fit_20261224_1110')
import numpy as np
from concurrent.futures import ProcessPoolExecutor
from paving_flatten import sand_sim as sim
import fit2
DIGS = (2.4, 2.6, 2.8, 2.9, 3.0, 3.2, 3.4)
def err(j):
    (shift, moving), k = j; b, a, act, m, _ = fit2.DATA[k]
    return [float(np.sqrt(((sim.Bed(b, fit2.W, sim.Params(clear=0, shift=shift, moving=moving, dig=g)).push(act).z - a)[m] ** 2).mean())) for g in DIGS]
if __name__ == '__main__':
    print('시작', time.strftime('%F %T'), sim.Params())
    print('시작값 그대로', [round(err(((2.5, 14.0), k))[DIGS.index(2.9)], 2) for k in range(4)])
    G = list(itertools.product((0, 2, 2.5, 3, 4), (8, 12, 14, 16, 20, 32)))
    with ProcessPoolExecutor(14) as ex: E = np.array(list(ex.map(err, [(g, k) for g in G for k in range(4)], chunksize=2))).reshape(len(G), 4, len(DIGS))
    f = E.mean(1)
    for x in np.argsort(f.ravel())[:3]: i, j = np.unravel_index(x, f.shape); print('가장 잘 맞음 닿는 면 %g 비탈 %g 깊이 %g 평균 %.3f' % (*G[i], DIGS[j], f[i, j]))
    t = []
    for k in range(4): q = np.delete(E, k, 1).mean(1); i, j = np.unravel_index(q.argmin(), q.shape); t.append(E[i, k, j]); print('뺀 쓸기', fit2.N[k], '고른 값', G[i], DIGS[j], '오차 %.2f' % E[i, k, j])
    print('한 번씩 빼고 채점한 평균 %.2f mm' % np.mean(t)); print('끝', time.strftime('%F %T'))
