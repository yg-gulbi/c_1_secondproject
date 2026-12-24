"""새 Bed 계산의 속도와 정확도. 기준: seg 2 mm, 반복 600."""
import sys, time; sys.path.insert(0, 'ws_cobot2/src/paving_flatten')
import numpy as np
from paving_flatten import sand_sim as sim
rng = np.random.default_rng(1); Z = sim.terrain(rng); W = [20.6, 22.3, 21.4, 21.4]
u, v = np.meshgrid(*((np.arange(n) + .5) * 2 for n in sim.SHAPE), indexing='ij')
hill = np.maximum(26 - .5 * np.hypot((u - 152) * .6, v - 40), 14.); b = sim.Bed(hill, W); c = sim.relax(b.map, floor=b.floor); print('가운데 더미 변화', np.abs(c - b.map).max(), b.amount())
for h in (23, 26, 32, 45):
    b = sim.Bed(np.where((v < 14) & (np.abs(u - 152) < 40), h, 14.), [21.] * 4); t0 = b.map.sum(); b.map = sim.relax(b.map, iters=3000, floor=b.floor); print('벽 옆 더미', h, '벽 위, 밖 mL', np.round(b.amount(), 2), '총량 오차', round(b.map.sum() - t0, 9))
A = [[20, 40, 280, 40, 10, 14, 14, 0.], [150, 10, 150, 70, 90, 14, 14.5, .5], [40, 20, 200, 60, 30, 13.5, 14, 0], [280, 40, 30, 40, 0, 13, 13, 0]]
B = sim.Bed(Z, W); ref = [B.push(a, 2.0, 600) for a in A]; f = [sim.step(Z, a)[0] for a in A]; print('기준 벽 위/밖', [np.round(r.amount(), 2).tolist() for r in ref], '| 빠른 계산과의 rms', [round(float(np.sqrt(((r.z - x) ** 2).mean())), 2) for r, x in zip(ref, f)])
for seg in (4., 6., 8., 12.):
    for it in (10, 20, 40, 80):
        t = time.perf_counter(); q = [B.push(a, seg, it) for a in A]; t = (time.perf_counter() - t) / len(A)
        print(f'seg {seg:4.0f} 반복 {it:3d}: {t*1000:5.0f} ms/쓸기  기준과 rms', [round(float(np.sqrt(((x.z - r.z) ** 2).mean())), 3) for x, r in zip(q, ref)], ' 벽 위/밖', [np.round(x.amount(), 2).tolist() for x in q])
