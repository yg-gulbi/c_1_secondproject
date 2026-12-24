"""실제 쓸기 4번을 그대로 넣었을 때 흉내 모델이 넘친다고 하는 양. 실제 사진에서는 새로 흘린 자갈이 보이지 않았다."""
import sys, time
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/log/adapt_20261224_1225')
from real_like import *
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/log/sim_fit_20261224_1110')
import fit2
print('시작', time.strftime('%F %T'))
for k in range(4):
    b, a, act, m, _ = fit2.DATA[k]
    for name, p in (('저장소', Real(clear=0)), ('오늘 잰 값', Real(clear=0, shift=2.5, moving=14, dig=2.9))):
        rim, lost = RealBed(b, fit2.W, p).push(act).amount()
        print(fit2.N[k], name, '벽 위 %.2f mL, 밖 %.2f mL, 민 양 %.1f mL' % (rim, lost, sweep(b, act, p)[1][0]))
print('끝', time.strftime('%F %T'))
