"""쓸지 않은 곳(채점 칸 밖)에서 모델이 크게 바뀐 칸이 어디인지, 전체 지도 오차는 얼마인지."""
import sys, time
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/log/adapt_20261224_1225')
from real_like import *
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/log/sim_fit_20261224_1110')
import fit2
print('시작', time.strftime('%F %T'))
rms = lambda e: float(np.sqrt((e ** 2).mean()))
for k in range(4):
    b, a, act, m, _ = fit2.DATA[k]
    print(fit2.N[k], 'act', np.round(act, 1).tolist())
    y = np.radians(act[4]); n = ahead(y, act[2:4] - act[:2]); s3 = act.copy(); s3[:2] += 3 * n; s3[2:4] += 3 * n
    out = {'그대로': b, '저장소': sim.Bed(b, fit2.W, sim.Params(clear=0)).push(act).z,
           '각도 하나 16': sim.Bed(b, fit2.W, sim.Params(clear=0, repose=16, dig=3)).push(s3).z,
           '각도 둘 32/14': RealBed(b, fit2.W, Real(clear=0, shift=2.5, moving=14, dig=2.9)).push(act).z}
    for name, z in out.items():
        e = np.abs(z - b) * ~m
        i = np.unravel_index(e.argmax(), e.shape)
        print('  %-12s 전체 오차 %.2f  쓸린 곳 %.2f  밖에서 가장 많이 바뀐 칸 u %3d v %2d: 모델 %+.1f 실제 %+.1f mm, 1 mm 넘게 바뀐 칸 %d' %
              (name, rms(z - a), rms((z - a)[m]), i[0] * 2 + 1, i[1] * 2 + 1, (z - b)[i], (a - b)[i], (e > 1).sum()))
print('끝', time.strftime('%F %T'))
