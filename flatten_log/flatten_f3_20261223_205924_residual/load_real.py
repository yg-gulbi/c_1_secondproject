"""1차 실기 쓸기에서 날이 실제로 민 양(계산)과 더미 높이. 새 모델로 다시 돌려 구한다."""
import os, sys
from concurrent.futures import ProcessPoolExecutor
H = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [H, 'ws_cobot2/src/paving_flatten']
import numpy as np
from paving_flatten import sand_sim as sim
from data import load
X0 = 354.6; U = (np.arange(152) + .5) * 2 + X0; D = [d for d in load() if len(d['x']) >= 11]
def one(k):
    d = D[k]; b = sim.Bed(np.repeat(np.interp(U, d['x'], d['before'])[:, None], 40, 1), [31.2] * 4); out = []
    for x0, x1, h in d['strokes']:
        hi = []; a = [x0 - X0, 40, x1 - X0, 40, 0, h, h, 0]; peak = sim.sweep(b.z, a)[1][0]
        b = b.push(a, see=lambda n, p: hi.append(n.z[max(0, int(p[2] // 2) - 4):int(p[2] // 2) + 5].max() - p[6])); out.append((peak, max(hi)))
    return d['name'], np.array(out)
if __name__ == '__main__':
    with ProcessPoolExecutor(6) as ex:
        for n, q in ex.map(one, range(len(D))): print(f'{n:12s} 민 양 중앙 {np.median(q[:,0]):.1f} 최대 {q[:,0].max():.1f} mL | 날끝 위 더미 최대 {q[:,1].max():.1f} mm')
