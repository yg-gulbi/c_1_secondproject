"""mirror.py 의 차이가 칸 가운데에 정확히 놓인 경우에만 나는지. 로봇 명령 없음."""
import sys, time
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten')
import numpy as np
from paving_flatten import sand_sim as sim
print('시작', time.strftime('%F %T'))
p, rng = sim.Params(), np.random.default_rng(0)
def d(z, s, e, yaw=0, v=40, w=40):
    h = z.mean() - 1 + p.dig
    a = sim.Bed(z, [40.] * 4, p).push((s, v, e, w, yaw, h, h, 0)).z
    b = sim.Bed(z[::-1], [40.] * 4, p).push((304 - s, v, 304 - e, w, -yaw, h, h, 0)).z[::-1]
    return np.abs(a - b).max()
flat = np.full(sim.SHAPE, 14.0)
for x in (0, 1e-6, -1e-6, 1e-3):
    print('시작점과 끝점을 %g mm 옮김: 차이 %.2g mm' % (x, d(flat, 20.5 + x, 120.5 + x)))
r = [d(sim.terrain(rng), *rng.uniform(10, 294, 2), rng.uniform(-40, 40), *rng.uniform(30, 50, 2)) for _ in range(40)]
print('무작위 지형과 무작위 쓸기 40번: 차이 최대 %.2g mm' % max(r)); print('끝', time.strftime('%F %T'))
