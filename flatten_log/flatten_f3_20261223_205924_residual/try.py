import sys, time; sys.path.insert(0, 'ws_cobot2/src/paving_flatten')
import numpy as np
from paving_flatten import sand_sim as sim
rng = np.random.default_rng(1); u, v = np.meshgrid(*((np.arange(n) + .5) * 2 for n in sim.SHAPE), indexing='ij'); W = [21.] * 4
hill = np.maximum(26 - .5 * np.hypot((u - 152) * .6, v - 40), 14.)[None]; t = time.time(); z, r, o = sim.settle(hill, W); print('가운데 더미', hill.max(), '변화', np.abs(z - hill).max().round(4), '벽 위', r.sum(), '밖', o, round(time.time() - t, 3), '초')
for h in (23, 26, 32, 45):
    x = np.where(v < 14, h, 14.)[None] * (np.abs(u - 152) < 40) + 14. * (np.abs(u - 152) >= 40); z, r, o = sim.settle(x, W, iters=3000); print('벽 옆 더미', h, '→ 벽 옆 최고', z[0, :, 0].max().round(2), '벽 위 mL', (r.sum() * 4 / 1000).round(2), '밖 mL', o.round(2), '총량 오차', (z.sum() + r.sum() + o[0] * 250 - x.sum()).round(6))
Z = sim.terrain(rng); a = np.array([[20, 40, 280, 40, 10, 14, 14, 0.], [150, 10, 150, 70, 90, 14, 14.5, .5], [40, 20, 200, 60, 30, 13.5, 14, 0]]); t = time.time(); z, r, o = sim.push(Z, a, W); print('push 3개', round(time.time() - t, 2), '초', '벽 위', r.round(3), '밖', o.round(3), '총량 오차 %', ((z.sum((1, 2)) * 4 / 1000 + r + o) / (Z.sum() * 4 / 1000) * 100 - 100).round(6)); f = np.stack([sim.relax(q) for q in sim.sweep(Z, a)[0]]); print('빠른 계산과 차이 rms', np.sqrt(((z - f) ** 2).mean((1, 2))).round(2))
