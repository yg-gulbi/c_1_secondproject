"""실기 7번의 쓸기를 시뮬레이션에 그대로 넣어 쓸고 난 30점 높이를 예측한다. 모델 값을 바꿔 가며 실측과 비교."""
import itertools, os, sys, time
from concurrent.futures import ProcessPoolExecutor
sys.path[:0] = [os.path.dirname(os.path.abspath(__file__)), 'ws_cobot2/src/paving_flatten']
import numpy as np
from paving_flatten import sand_sim as sim
from data import load
X0 = 354.6; U = (np.arange(sim.SHAPE[0]) + .5) * sim.CELL + X0
D = [d for d in load() if len(d['x']) >= 11]
def run(d, p, delta=0.0, eta=1.0):
    z = np.repeat(np.interp(U, d['x'], d['before'])[:, None], sim.SHAPE[1], 1)
    for a, b, h in d['strokes']:
        old = z; z = sim.sweep(z, np.array([[a - X0, 40, b - X0, 40, 0, h - delta, h - delta, 0]]), p)[0][0]
        if eta < 1: z = np.where((z > old) & (old < h - delta), old + eta * (z - old), z)              # 낮은 곳이 덜 채워짐 (모자란 만큼은 잃은 것으로 본다)
        z = sim.relax(z, p)
    k = np.clip(((d['x'] - X0) // sim.CELL).astype(int), 0, sim.SHAPE[0] - 1); return z[k][:, 3:-3].mean(1)
def job(c):
    rep, delta, eta = c; p = sim.Params(repose=rep); return c, [run(d, p, delta, eta) - d['after'] for d in D]
if __name__ == '__main__':
    t = time.time(); grid = list(itertools.product((20, 26, 32, 38), (0, .5, 1, 1.5), (1.0,))) + [(32, 0, .7), (32, 0, .4), (32, .5, .7), (32, .5, .4)]
    with ProcessPoolExecutor(12) as ex: R = list(ex.map(job, grid))
    rm = lambda e: float(np.sqrt(np.mean(np.square(e))))
    print('실기', [(d['name'], len(d['x'])) for d in D]); base = [rm(d['after'] - d['after'].mean()) for d in D]; print('참고: 쓸고 난 높이의 흩어짐', np.round(base, 2))
    for c, e in sorted(R, key=lambda r: rm(np.concatenate(r[1]))):
        q = np.concatenate(e); print(f'안식각 {c[0]} 파고듦 {c[1]} 채움 {c[2]}: 오차 {rm(q):.2f}  치우침 {q.mean():+.2f}  실기별', np.round([rm(x) for x in e], 2))
    e = dict((c, e) for c, e in R)[(32, 0, 1.0)]
    for d, x in zip(D, e): print(d['name'], '예측-실측', dict(zip(d['x'].astype(int).tolist(), x.round(1).tolist())))
    np.save(os.path.dirname(os.path.abspath(__file__)) + '/base_err.npy', np.concatenate(e)); print('초', round(time.time() - t))
