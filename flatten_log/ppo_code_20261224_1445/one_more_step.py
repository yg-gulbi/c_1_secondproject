# 길이를 아주 조금(1e-9 mm) 바꿔 계산 걸음이 하나 늘 때 결과가 얼마나, 어디에서 달라지는지
import numpy as np
from datetime import datetime
from paving_flatten import sand_sim as sim
print('시작', datetime.now())
z = sim.terrain(np.random.default_rng(6), 24.0)
a = np.array([[52.0, 68.0, 172.0, 44.0, 2.198, 25.649, 24.577, 0.171]])
def go(L, a=a, z=z):
    b = sim.limit(a); b[0, 2] = b[0, 0] + L
    return sim.sweep(z, b)[0][0], b
for base in (120.0, 119.0, 100.0, 60.0):
    r = {}
    for d in (-1e-6, 1e-6, 0.3, 0.6, 1.0):
        r[d] = go(base + d)[0]
    ref = r[-1e-6]
    print('길이', base, '±1e-6 의 걸음 수', [int(np.ceil((base + d) / sim.STEP)) for d in (-1e-6, 1e-6)], '차이 최대 %.3f, 0.01 넘는 칸 %d, 평균 %.4f' % (np.abs(r[1e-6] - ref).max(), (np.abs(r[1e-6] - ref) > 0.01).sum(), np.abs(r[1e-6] - ref).mean()),
          '| 0.3 mm 더 길 때 최대 %.3f 평균 %.4f | 1 mm 더 길 때 최대 %.3f 평균 %.4f' % (np.abs(r[0.3] - ref).max(), np.abs(r[0.3] - ref).mean(), np.abs(r[1.0] - ref).max(), np.abs(r[1.0] - ref).mean()))
x, y = go(120 - 1e-6)[0], go(120 + 1e-6)[0]
d = y - x
np.set_printoptions(precision=2, suppress=True, linewidth=250)
rows = np.flatnonzero(np.abs(d).max(1) > 0.01)
print('달라진 줄 (u 칸)', rows.min(), rows.max()); 
for j in (5, 20, 35): print('v 칸', j, '96걸음', x[80:100, j], '\n        97걸음', y[80:100, j])
print('블록 폭 평균의 차이 최대 %.3f' % np.abs(sim.np.asarray([[d[i:i+12, j:j+12].mean() for j in range(0, 28, 4)] for i in range(0, 140, 4)])).max())
print('끝', datetime.now())
