"""반대로 민 쓸기가 좌우만 바뀐 결과인지. 고치기 전 코드와 비교. 로봇 명령 없음."""
import sys, time
sys.path[:0] = ['/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten', '/tmp/claude-1000/s/590390508319/scratchpad/old']
import numpy as np
from paving_flatten import sand_sim as new
from paving_flatten_old import sand_sim as old
print('시작', time.strftime('%F %T'))
U, V = np.meshgrid(*((np.arange(n) + 0.5) * 2 for n in new.SHAPE), indexing='ij')
hill = np.maximum(24 - 0.55 * np.abs(U - 252), 14.0); flat = np.full(new.SHAPE, 14.0)
def go(sim, z, p, s, e, fast=False, **k):
    f = (lambda z, a: sim.sweep(z, a, p)[0][0]) if fast else (lambda z, a: sim.Bed(z, [40.] * 4, p).push(a, **k).z)
    h = 12 + p.dig
    a, b = f(z, (s, 40, e, 40, 0, h, h, 0)), f(z[::-1], (304 - s, 40, 304 - e, 40, 0, h, h, 0))[::-1]
    return a, b, np.abs(a - b)
for name, sim, p in (('고치기 전', old, old.Params()), ('지금', new, new.Params()), ('지금, 닿는 면 0', new, new.Params(shift=0)), ('지금, 비탈 32', new, new.Params(moving=32)), ('지금, 둘 다 끔', new, new.Params(moving=32, shift=0))):
    for s, e in ((20.5, 120.5), (21.3, 120.7), (33.1, 133.9)):
        r = {}
        for t, z in (('비탈', hill), ('평평', flat)):
            r[t] = go(sim, z, p, s, e)[2].max(); r[t + ' 빠른 계산'] = go(sim, z, p, s, e, True)[2].max()
        print(name, (s, e), {k: float('%.2g' % v) for k, v in r.items()})
a, b, d = go(new, hill, new.Params(), 20.5, 120.5)
i = np.unravel_index(d.argmax(), d.shape); print('가장 큰 차이', i, a[i], b[i]); print('폭 방향 칸 평균', np.round(d.mean(0), 2)); print('길이 방향 칸 평균(40~75)', np.round(d.mean(1)[40:75], 2))
print('v 대칭: 앞으로 %.2g, 반대로 %.2g' % (np.abs(a - a[:, ::-1]).max(), np.abs(b - b[:, ::-1]).max()))
print('가운데 단면 앞으로 ', np.round(a[44:72, 20], 2)); print('가운데 단면 반대로', np.round(b[44:72, 20], 2))
print('끝', time.strftime('%F %T'))
