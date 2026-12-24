"""push 의 어느 부분이 느린지: 구간마다 무너뜨리기 반복 횟수와 시간."""
import sys, time; sys.path.insert(0, 'ws_cobot2/src/paving_flatten')
import numpy as np
from paving_flatten import sand_sim as sim
rng = np.random.default_rng(1); W = [21.] * 4; Z = sim.terrain(rng)
a = np.array([[20, 40, 280, 40, 10, 14, 14, 0.], [150, 10, 150, 70, 90, 14, 14.5, .5], [40, 20, 200, 60, 30, 13.5, 14, 0]])
T = dict(sweep=0., settle=0., n=0)
s0, t0 = sim.sweep, sim.settle
def sw(*x, **k): t = time.perf_counter(); r = s0(*x, **k); T['sweep'] += time.perf_counter() - t; return r
def se(*x, **k): t = time.perf_counter(); r = t0(*x, **k); T['settle'] += time.perf_counter() - t; T['n'] += 1; return r
sim.sweep, sim.settle = sw, se
t = time.perf_counter(); sim.push(Z, a, W); print('push 3개', round(time.perf_counter() - t, 2), {k: round(v, 2) for k, v in T.items()})
